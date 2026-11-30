#pragma once

#include <string>
#include <utility>

#include <rclcpp/rclcpp.hpp>

/* ============================== LatestSample ============================== */

// One input read when it is used, not when it arrives.
//
// A subscription in an executor wakes the process for every message, and a camera sends thirty
// frames a second where the detector uses a handful. Here the subscription sits in a callback
// group no executor is given, so nothing wakes per frame; the reader keeps only the newest (depth
// 1 asked, whatever depth the QoS said) and take() hands it over when the reader's own timer
// runs: the newest sample at the moment of use.
//
// What stays: the middleware's own receive thread still takes each arrival into the reader's
// history; the message is deserialised once per take, not once per arrival. What goes with the
// executor: rclcpp's default QoS event warnings (an incompatible QoS, a type mismatch) are
// callbacks of the same unspun group, so they are no longer printed for this subscription.
template <typename MessageT> class LatestSample {
public:
    LatestSample(rclcpp::Node& node, const std::string& topic, rclcpp::QoS qos)
    // Kept here: the node holds its callback groups weakly.
    : group_(node.create_callback_group(
          rclcpp::CallbackGroupType::MutuallyExclusive,
          /*automatically_add_to_executor_with_node=*/false
      )),
      logger_(node.get_logger()),
      clock_(node.get_clock()),
      topic_(topic)
    {
        qos.keep_last(1);
        rclcpp::SubscriptionOptions options;
        options.callback_group = group_;
        // Never called: no executor spins this group.
        subscription_ = node.create_subscription<MessageT>(
            topic, qos, [](typename MessageT::ConstSharedPtr) {}, options
        );
    }

    // Takes the newest sample the reader holds into msg(); true when one arrived since the last
    // take, and taken_at() is then the time after it on the node's clock: never before the
    // sample's own stamp when its publisher stamps from the same clock. The reader is drained,
    // so a deeper history than asked (a middleware profile can raise it) still yields its
    // newest. On false msg() and taken_at() keep the sample taken before. A failing take is
    // logged and counts as no sample, as the executor's own take did.
    bool take()
    {
        bool taken = false;
        try {
            rclcpp::MessageInfo info;
            while (subscription_->take(scratch_, info)) {
                std::swap(msg_, scratch_);
                taken = true;
            }
        } catch (const rclcpp::exceptions::RCLError& e) {
            RCLCPP_ERROR_THROTTLE(
                logger_, *clock_, 1000, "taking from %s failed: %s", topic_.c_str(), e.what()
            );
        }
        if (taken)
            taken_at_ = clock_->now();
        return taken;
    }

    [[nodiscard]] const MessageT& msg() const { return msg_; }
    [[nodiscard]] const rclcpp::Time& taken_at() const { return taken_at_; }
    // The reader's QoS as the middleware set it: the depth one, whatever was asked.
    [[nodiscard]] rclcpp::QoS actual_qos() const { return subscription_->get_actual_qos(); }

private:
    rclcpp::CallbackGroup::SharedPtr group_;
    rclcpp::Logger logger_;
    rclcpp::Clock::SharedPtr clock_;
    std::string topic_;
    typename rclcpp::Subscription<MessageT>::SharedPtr subscription_;
    MessageT msg_;
    MessageT scratch_;
    rclcpp::Time taken_at_;
};
