// detection: the people the robot sees, on the graph. Moves messages and parameters only; the
// work is the app's library, ../../libs/detection (detection_core: decoding the inputs, the
// tracking pipeline, the network, the JPEG decoder).
//
// Runs only while /detection/people has a reader: the cloud, the poses and (with an engine) the
// cameras are subscribed then, and released a few seconds after the last reader leaves; the engine
// stays loaded. Two callback groups on two threads: the cloud's (the half-rate cloud, the
// estimator's odometry, the SLAM status, /tf_static and the 0.5 s watch that activates and sends the
// heartbeat) and the inference's (a 25 ms timer, the cameras in turn, at most about ten inferences
// a second inside a GPU budget). People are published at every cloud step and at every processed
// frame (its evidence applied at once to the tracks the last cloud left). `inputs_` guards what an
// activation creates and destroys (the cameras, the subscriptions) for the whole of an inference;
// `mutex_` guards the pipeline. Taken in that order.
//
// Without an engine keyed to this machine (`make engine`), or a build without the
// network, the tracker runs and nobody is named: the health says NO_ENGINE. A fault of the GPU or
// TensorRT stops the process: a sticky CUDA error is not recovered in place.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iterator>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include <detection/boxes.hpp>
#include <detection/budget.hpp>
#include <detection/inputs.hpp>
#include <detection/jpeg_decode.hpp>
#include <detection/pipeline.hpp>
#ifdef DETECTION_NETWORK
#include <detection/network/detector.hpp>
#include <detection/network/engine.hpp>
#endif
#include <ayg_msgs/msg/people.hpp>
#include <ayg_msgs/msg/person_boxes.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2/exceptions.h>
#include <tf2_msgs/msg/tf_message.hpp>
#include <tf2_ros/buffer.h>

#include "latest_sample.hpp"

namespace det = detection;
using Cloud = sensor_msgs::msg::PointCloud2;
using Image = sensor_msgs::msg::CompressedImage;
using People = ayg_msgs::msg::People;
using PersonBoxes = ayg_msgs::msg::PersonBoxes;

namespace {

double seconds(const builtin_interfaces::msg::Time& t) { return t.sec + t.nanosec * 1e-9; }

builtin_interfaces::msg::Time stamp_of(double s)
{
    builtin_interfaces::msg::Time t;
    const double whole = std::floor(s);
    t.sec = static_cast<int32_t>(whole);
    t.nanosec = std::min<uint32_t>(static_cast<uint32_t>((s - whole) * 1e9), 999999999u);
    return t;
}

det::Pose pose_of(const geometry_msgs::msg::Pose& p)
{
    return {
        {p.position.x, p.position.y, p.position.z},
        {p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z}
    };
}

geometry_msgs::msg::Pose pose_msg(const det::Pose& p)
{
    geometry_msgs::msg::Pose m;
    m.position.x = p.t.x;
    m.position.y = p.t.y;
    m.position.z = p.t.z;
    m.orientation.w = p.q.w;
    m.orientation.x = p.q.x;
    m.orientation.y = p.q.y;
    m.orientation.z = p.q.z;
    return m;
}

det::CloudLayout layout_of(const Cloud& c)
{
    using F = sensor_msgs::msg::PointField;
    det::CloudLayout l;
    l.width = c.width;
    l.height = c.height;
    l.point_step = c.point_step;
    l.row_step = c.row_step;
    l.big_endian = c.is_bigendian;
    for (const auto& f : c.fields) {
        const int offset = static_cast<int>(f.offset);
        if (f.count != 1)
            continue;
        if (f.datatype == F::FLOAT32 && f.name == "x")
            l.x = offset;
        else if (f.datatype == F::FLOAT32 && f.name == "y")
            l.y = offset;
        else if (f.datatype == F::FLOAT32 && f.name == "z")
            l.z = offset;
        else if (f.datatype == F::FLOAT64 && f.name == "timestamp")
            l.timestamp = offset;
    }
    return l;
}

uint32_t session_seed()
{
    return static_cast<uint32_t>(
        std::chrono::system_clock::now().time_since_epoch().count() & 0x7fffffff
    );
}

} // namespace

class DetectionNode: public rclcpp::Node {
public:
    DetectionNode(): Node("detection")
    {
        const auto models = declare_parameter<std::string>("models", "");
        const auto onnx = declare_parameter<std::string>("onnx", "");
        const auto engine = declare_parameter<std::string>("engine", "");
        const auto ids = declare_parameter<std::vector<int64_t>>("cameras", {1, 2});
        min_score_ = static_cast<float>(declare_parameter<double>("min_score", 0.5));
        scale_ = static_cast<unsigned>(declare_parameter<int64_t>("decode_scale", 2));
        iou_ = declare_parameter<double>("suppress_iou", 0.6);
        idle_s_ = declare_parameter<double>("idle_release_s", 3.0);
        cloud_topic_ = declare_parameter<std::string>("cloud_topic", "/lidar/points_raw_half");
        // The frames sights were made on, for the viewer's camera window: at most this often a
        // camera, Hz (0: none).
        frames_hz_ = declare_parameter<double>("frames_hz", 2.0);
        const double named_within = declare_parameter<double>("named_within", 0.0);
        if (named_within > 0.0)
            params_.named_within = named_within;
        // A column the LiDAR follows walking, no camera naming it, published as an UNSEEN person
        // when it travels this far within 3 s, m (0: off).
        const double unseen_m = declare_parameter<double>("unseen_m", 0.0);
        if (unseen_m > 0.0)
            params_.unseen_m = unseen_m;
        constexpr double deg = M_PI / 180.0;
        for (const auto id : ids) {
            const std::string k = "camera" + std::to_string(id) + ".";
            const auto xyz = declare_parameter<std::vector<double>>(k + "xyz", {0.0, 0.0, 0.0});
            if (xyz.size() != 3)
                throw std::runtime_error(k + "xyz needs three values");
            const auto model = det::CameraModel::from_angles(
                static_cast<uint32_t>(id),
                static_cast<int>(declare_parameter<int64_t>(k + "width", 768)),
                static_cast<int>(declare_parameter<int64_t>(k + "height", 1024)),
                declare_parameter<double>(k + "f", 0.0), declare_parameter<double>(k + "cx", 384.0),
                declare_parameter<double>(k + "cy", 512.0),
                declare_parameter<double>(k + "yaw", 0.0) * deg,
                declare_parameter<double>(k + "pitch", 0.0) * deg,
                declare_parameter<double>(k + "roll", 0.0) * deg, {xyz[0], xyz[1], xyz[2]}
            );
            if (model.f <= 0.0)
                throw std::runtime_error(k + "f is not set: this camera has no calibration");
            cameras_.push_back(model);
            frames_.emplace_back();
            newest_.push_back(0.0);
            used_.push_back(0.0);
            sent_.push_back(-1e9);
            pending_.emplace_back();
        }
        load_engine(models, onnx, engine);

        people_pub_ = create_publisher<People>("/detection/people", rclcpp::QoS(1).reliable());
        boxes_pub_ =
            create_publisher<PersonBoxes>("/detection/people/boxes", rclcpp::QoS(10).reliable());
        frames_pub_ =
            create_publisher<Image>("/detection/people/frames", rclcpp::QoS(2).reliable());
        frames_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        frames_timer_ = create_wall_timer(
            std::chrono::milliseconds(50), [this] { send_frames(); }, frames_group_
        );
        cloud_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        infer_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        watch_ =
            create_wall_timer(std::chrono::milliseconds(500), [this] { watch(); }, cloud_group_);
        infer_timer_ =
            create_wall_timer(std::chrono::milliseconds(25), [this] { infer(); }, infer_group_);
    }

private:
    void load_engine(const std::string& models, const std::string& onnx, const std::string& engine)
    {
#ifdef DETECTION_NETWORK
        std::ifstream in(models);
        const std::string list(
            (std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>()
        );
        const std::string sha = det::network::sha256_in(list, onnx);
        if (sha.empty()) {
            RCLCPP_ERROR(
                get_logger(), "no hash of %s in %s: NO_ENGINE", onnx.c_str(), models.c_str()
            );
            return;
        }
        try {
            const std::string problem =
                det::network::engine_problem(engine, det::network::current_key(sha));
            if (!problem.empty()) {
                RCLCPP_ERROR(get_logger(), "%s: NO_ENGINE", problem.c_str());
                return;
            }
            detector_ = std::make_unique<det::network::Detector>(engine);
            // Warm the engine once, so the first reader does not pay its start.
            std::vector<uint8_t> grey(384 * 512 * 3, 128);
            detector_->detect(grey.data(), 384, 512, min_score_, found_);
            RCLCPP_INFO(
                get_logger(), "engine %s loaded (warm-up %.1f ms GPU); %zu cameras", engine.c_str(),
                detector_->last_gpu_ms(), cameras_.size()
            );
        } catch (const std::exception& e) {
            detector_.reset();
            RCLCPP_ERROR(get_logger(), "the engine does not load: %s: NO_ENGINE", e.what());
        }
#else
        (void)models;
        (void)onnx;
        (void)engine;
        RCLCPP_ERROR(get_logger(), "built without the network (no CUDA or TensorRT): NO_ENGINE");
#endif
    }

    bool engine_loaded() const
    {
#ifdef DETECTION_NETWORK
        return detector_ != nullptr;
#else
        return false;
#endif
    }

    // Every 0.5 s: activation by the reader, and the heartbeat while steps are stopped.
    void watch()
    {
        const double now = this->now().seconds();
        if (people_pub_->get_subscription_count() > 0) {
            last_reader_ = now;
            activate(true);
        } else if (now - last_reader_ > idle_s_) {
            activate(false); // nothing when already idle
        }
        std::lock_guard<std::mutex> lock(mutex_);
        if (!pipeline_)
            return;
        const det::Health h = pipeline_->health(now);
        if (h.state == det::Health::State::Suspended)
            publish_people(now, nullptr, h);
    }

    void activate(bool on)
    {
        std::lock_guard<std::mutex> inputs(inputs_);
        if (on == active_)
            return;
        active_ = on;
        if (!on) {
            std::lock_guard<std::mutex> lock(mutex_);
            pipeline_.reset();
            last_.reset();
            cloud_sub_.reset();
            odom_sub_.reset();
            slam_sub_.reset();
            tf_sub_.reset();
            for (auto& f : frames_)
                f.reset();
            RCLCPP_INFO(get_logger(), "no reader: idle, inputs released");
            return;
        }
        {
            // A pipeline, and with it a people session, each activation: ids never cross one.
            std::lock_guard<std::mutex> lock(mutex_);
            pipeline_ = std::make_unique<det::Pipeline>(params_, session_seed());
            pipeline_->engine(engine_loaded());
            if (mount_)
                pipeline_->mount(*mount_);
        }
        rclcpp::SubscriptionOptions opts;
        opts.callback_group = cloud_group_;
        cloud_sub_ = create_subscription<Cloud>(
            cloud_topic_, rclcpp::QoS(1).reliable(),
            [this](Cloud::ConstSharedPtr m) { on_cloud(*m); }, opts
        );
        odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
            "/state_estimator/odom", rclcpp::QoS(50).best_effort(),
            [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
                std::lock_guard<std::mutex> lock(mutex_);
                if (pipeline_)
                    pipeline_->odom(seconds(m->header.stamp), pose_of(m->pose.pose));
            },
            opts
        );
        slam_sub_ = create_subscription<std_msgs::msg::String>(
            "/ayg_slam/status", rclcpp::QoS(10).reliable(),
            [this](std_msgs::msg::String::ConstSharedPtr m) {
                // The pose and its session from this one message, never joined across two.
                const auto s = det::parse_slam_status(m->data);
                if (!s) {
                    RCLCPP_WARN_THROTTLE(
                        get_logger(), *get_clock(), 5000, "an /ayg_slam/status not read"
                    );
                    return;
                }
                std::lock_guard<std::mutex> lock(mutex_);
                if (pipeline_)
                    pipeline_->slam(s->pose_stamp, s->session, s->state, s->pose);
            },
            opts
        );
        tf_sub_ = create_subscription<tf2_msgs::msg::TFMessage>(
            "/tf_static", rclcpp::QoS(100).reliable().transient_local(),
            [this](tf2_msgs::msg::TFMessage::ConstSharedPtr m) {
                for (const auto& t : m->transforms)
                    static_tf_.setTransform(t, "tf_static", true);
            },
            opts
        );
        // The cameras only where something can be inferred on them.
        if (engine_loaded())
            for (std::size_t i = 0; i < cameras_.size(); ++i)
                frames_[i] = std::make_unique<LatestSample<Image>>(
                    *this,
                    "/camera" + std::to_string(cameras_[i].id) + "/color/image_raw/compressed",
                    rclcpp::SensorDataQoS()
                );
        RCLCPP_INFO(get_logger(), "a reader: detecting");
    }

    // The cloud's frame in Base, from the robot model's static transforms: looked up once a frame
    // (lidar_link for the half-rate cloud the robot reads; Base itself is the identity).
    bool mount_known(const std::string& frame)
    {
        if (mount_ && mount_frame_ == frame)
            return true;
        try {
            const auto t = static_tf_.lookupTransform("Base", frame, tf2::TimePointZero).transform;
            mount_ = det::Pose{
                {t.translation.x, t.translation.y, t.translation.z},
                {t.rotation.w, t.rotation.x, t.rotation.y, t.rotation.z}
            };
            mount_frame_ = frame;
            std::lock_guard<std::mutex> lock(mutex_);
            if (pipeline_)
                pipeline_->mount(*mount_);
            return true;
        } catch (const tf2::TransformException& e) {
            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 5000, "no Base <- %s yet: %s", frame.c_str(), e.what()
            );
            return false;
        }
    }

    void on_cloud(const Cloud& cloud)
    {
        if (!mount_known(cloud.header.frame_id))
            return;
        const double stamp = seconds(cloud.header.stamp);
        const std::string problem = det::decode_cloud(layout_of(cloud), cloud.data, stamp, points_);
        if (!problem.empty()) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "%s: skipped", problem.c_str());
            return;
        }
        const double now = this->now().seconds();
        std::lock_guard<std::mutex> lock(mutex_);
        if (!pipeline_)
            return;
        // A cloud that makes no step publishes nothing: the watch's heartbeat speaks once steps
        // have stopped for 0.5 s.
        const det::Result& r = pipeline_->step(stamp, points_, now);
        if (r.stepped)
            publish_people(stamp, &r, pipeline_->health(now));
    }

    // People v2: a step's persons at its cloud's stamp; without one (the SUSPENDED heartbeat) the
    // health alone, no people and no pose (NO_POSE: the base the identity), the last step's
    // session and frame kept.
    void publish_people(double stamp, const det::Result* r, const det::Health& h)
    {
        People msg;
        msg.header.stamp = stamp_of(stamp);
        msg.schema_version = 2;
        msg.health = static_cast<uint8_t>(h.state);
        msg.faults = h.faults;
        if (r != nullptr)
            last_ = Placed{r->session, r->pose_session};
        msg.session = last_ ? last_->session : 0;
        msg.pose_session = last_ ? last_->pose_session : 0;
        msg.header.frame_id = msg.pose_session != 0 ? "glim_odom" : "odom";
        if (r == nullptr) {
            msg.base.orientation.w = 1.0;
            msg.faults |= People::FAULT_NO_POSE;
            people_pub_->publish(msg);
            return;
        }
        msg.base = pose_msg(r->base);
        for (const auto& p : r->people) {
            ayg_msgs::msg::Person o;
            o.id = p.id;
            o.position.x = p.position.x;
            o.position.y = p.position.y;
            o.position.z = p.position.z;
            o.velocity.x = p.velocity.x;
            o.velocity.y = p.velocity.y;
            o.velocity_valid = p.velocity_valid;
            o.posture = ayg_msgs::msg::Person::POSTURE_UNKNOWN;
            o.kind =
                p.unseen ? ayg_msgs::msg::Person::KIND_UNSEEN : ayg_msgs::msg::Person::KIND_NAMED;
            if (p.sight) {
                ayg_msgs::msg::PersonSight s;
                s.camera_id = p.sight->camera_id;
                s.stamp = stamp_of(p.sight->stamp);
                s.image_w = p.sight->image_w;
                s.image_h = p.sight->image_h;
                s.box = p.sight->box;
                o.sight.push_back(s);
            }
            msg.people.push_back(o);
        }
        people_pub_->publish(msg);
    }

    // One inference if a camera has a new frame and the budget allows it.
    void infer()
    {
#ifdef DETECTION_NETWORK
        // Held for the whole inference: an activation never changes the cameras under it.
        std::lock_guard<std::mutex> inputs(inputs_);
        if (!active_ || !detector_)
            return;
        for (std::size_t i = 0; i < frames_.size(); ++i)
            if (frames_[i] && frames_[i]->take())
                newest_[i] = seconds(frames_[i]->msg().header.stamp);
        const auto chosen = det::next_camera(newest_, used_, next_);
        const double now = this->now().seconds();
        if (!chosen || !budget_.admit(now))
            return;
        const std::size_t i = *chosen;
        next_ = (i + 1) % cameras_.size();
        used_[i] = newest_[i];
        const Image& frame = frames_[i]->msg();
        const det::CameraModel& cam = cameras_[i];
        det::JpegDecoder::Image img;
        try {
            img = decoder_.decode(frame.data.data(), frame.data.size(), scale_);
        } catch (const std::exception& e) {
            budget_.settle(0.0); // nothing reached the GPU
            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 5000, "camera %u frame refused: %s", cam.id, e.what()
            );
            return;
        }
        // The calibration holds for one upright frame size: anything else is not this mode.
        if (std::abs(img.width * double(scale_) - cam.width) > scale_ ||
            std::abs(img.height * double(scale_) - cam.height) > scale_) {
            budget_.settle(0.0);
            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 5000,
                "camera %u sends %ux%u at 1/%u; its calibration is for %dx%d: not used", cam.id,
                img.width, img.height, scale_, cam.width, cam.height
            );
            return;
        }
        try {
            detector_->detect(
                img.rgb, static_cast<int>(img.width), static_cast<int>(img.height), min_score_,
                found_
            );
            budget_.settle(detector_->last_gpu_ms());
        } catch (const std::exception& e) {
            budget_.settle(budget_.expected_ms());
            RCLCPP_FATAL(get_logger(), "the detector failed, stopping: %s", e.what());
            rclcpp::shutdown();
            return;
        }
        det::suppress(found_, iou_);
        const det::Frame f = det::frame_of(cam, newest_[i], found_, scale_);
        PersonBoxes out;
        out.header.stamp = frame.header.stamp;
        out.header.frame_id = "Base";
        out.camera_id = f.camera_id;
        out.image_w = f.image_w;
        out.image_h = f.image_h;
        out.origin.x = f.origin_x;
        out.origin.y = f.origin_y;
        out.bearing_left = f.bearing_left;
        out.bearing_right = f.bearing_right;
        for (std::size_t k = 0; k < f.box_count; ++k) {
            ayg_msgs::msg::PersonBox b;
            b.box = f.boxes[k].box;
            b.score = f.boxes[k].score;
            b.bearing_left = f.boxes[k].bearing_left;
            b.bearing_right = f.boxes[k].bearing_right;
            out.boxes.push_back(b);
        }
        boxes_pub_->publish(out);
        std::lock_guard<std::mutex> lock(mutex_);
        if (!pipeline_)
            return;
        // The time the evidence is ready, not the time the inference began.
        const double ready = this->now().seconds();
        pipeline_->frame(f, ready);
        // The box reaches /detection/people now, not at the next cloud.
        const det::Result& r = pipeline_->apply_frames(ready);
        if (r.stepped)
            publish_people(r.stamp, &r, pipeline_->health(ready));
        // The frame, if it is now a published person's sight, for the camera window: a copy of
        // the JPEG as it came (never re-encoded), stamped exactly as the sight is, handed to
        // send_frames; at most frames_hz a camera, and only while someone reads the topic.
        const bool sight =
            r.stepped && std::any_of(r.people.begin(), r.people.end(), [&](const det::Person& p) {
                return p.sight && p.sight->camera_id == cam.id && p.sight->stamp == newest_[i];
            });
        if (sight && frames_hz_ > 0.0 && frames_pub_->get_subscription_count() > 0 &&
            ready - sent_[i] >= 1.0 / frames_hz_) {
            sent_[i] = ready;
            auto copy = std::make_unique<Image>(frame);
            copy->header.stamp = stamp_of(newest_[i]);
            std::lock_guard<std::mutex> out(frames_mutex_);
            pending_[i] = std::move(copy);
        }
#endif
    }

    // The frames waiting for the camera window, a camera each (the newest replaces any unsent).
    void send_frames()
    {
        std::vector<std::unique_ptr<Image>> out;
        {
            std::lock_guard<std::mutex> lock(frames_mutex_);
            for (auto& p : pending_)
                if (p)
                    out.push_back(std::move(p));
        }
        for (auto& f : out)
            frames_pub_->publish(std::move(f));
    }

    // The calibrated cameras and, while active, their newest frames.
    std::vector<det::CameraModel> cameras_;
    std::vector<std::unique_ptr<LatestSample<Image>>> frames_;
    std::vector<double> newest_, used_; // each camera's newest frame, and the last inferred on
    std::size_t next_ = 0;
    float min_score_ = 0.5f;
    unsigned scale_ = 2;
    double iou_ = 0.6, idle_s_ = 3.0;
    std::string cloud_topic_;
    det::Params params_;
    std::optional<det::Pose> mount_;
    std::string mount_frame_; // the frame mount_ is of
#ifdef DETECTION_NETWORK
    std::unique_ptr<det::network::Detector> detector_;
#endif
    std::vector<det::Detection> found_;
    det::GpuBudget budget_;
    det::JpegDecoder decoder_;

    std::mutex inputs_; // the activation and what it creates, for the whole of an inference
    bool active_ = false;
    double last_reader_ = 0.0;
    std::mutex mutex_; // the pipeline and the last step's session
    std::unique_ptr<det::Pipeline> pipeline_;
    struct Placed {
        uint32_t session, pose_session;
    };
    std::optional<Placed> last_;
    std::vector<det::Point> points_;

    tf2_ros::Buffer static_tf_{std::make_shared<rclcpp::Clock>()};
    rclcpp::CallbackGroup::SharedPtr cloud_group_, infer_group_;
    rclcpp::Publisher<People>::SharedPtr people_pub_;
    rclcpp::Publisher<PersonBoxes>::SharedPtr boxes_pub_;
    rclcpp::Publisher<Image>::SharedPtr frames_pub_;
    rclcpp::CallbackGroup::SharedPtr frames_group_;
    rclcpp::TimerBase::SharedPtr frames_timer_;
    double frames_hz_ = 2.0;
    std::vector<double> sent_; // each camera's last frame handed out, by receive time
    std::mutex frames_mutex_;
    std::vector<std::unique_ptr<Image>> pending_;
    rclcpp::Subscription<Cloud>::SharedPtr cloud_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr slam_sub_;
    rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_sub_;
    rclcpp::TimerBase::SharedPtr watch_, infer_timer_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<DetectionNode>();
    // The clouds, the inference and the camera window's frames, each on its own thread.
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 3);
    executor.add_node(node);
    executor.spin();
    rclcpp::shutdown();
    return 0;
}
