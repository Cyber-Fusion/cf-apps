#include "detection/persons.hpp"

#include <algorithm>
#include <cmath>

namespace detection {

namespace {

double planar(const Vec3 &a, double x, double y) {
  return std::hypot(a.x - x, a.y - y);
}

/// A track's velocity is believed once it has been matched a few times and
/// lately.
bool velocity_known(const Track &t, double now) {
  return t.hits >= 5 && now - t.last_match < 0.3;
}

} // namespace

Persons::Persons(const Params &params) : params_(params) {
  persons_.reserve(64);
}

void Persons::clear() {
  persons_.clear();
  started_ = false;
}

void Persons::step(double t, std::vector<Track> &tracks,
                   const std::vector<Dropped> &dropped,
                   const std::function<bool(const Vec3 &)> &empty) {
  const double dt = started_ ? std::clamp(t - last_t_, 0.0, 0.5) : 0.1;
  started_ = true;
  last_t_ = t;
  const std::size_t before = persons_.size();
  gone_.assign(before, 0);
  const auto track_of = [&](std::uint32_t id) {
    return std::find_if(tracks.begin(), tracks.end(),
                        [&](const Track &tr) { return tr.id == id; });
  };
  // A person whose track was lost while a person is held (an orphan, keeping
  // that track's last separations); one whose track is there but no longer
  // known, or was removed after its name lapsed, goes now.
  for (std::size_t i = 0; i < before; ++i) {
    PersonState &p = persons_[i];
    if (!p.track)
      continue;
    const auto it = track_of(*p.track);
    if (it != tracks.end()) {
      // Bound either way; shown while known, or while walking unseen.
      const bool known = it->known(params_, t);
      p.shown = known || it->unseen(params_, t);
      p.unseen = p.shown && !known;
      continue;
    } else {
      const auto d =
          std::find_if(dropped.begin(), dropped.end(),
                       [&](const Dropped &x) { return x.id == *p.track; });
      if (d != dropped.end()) {
        p.boxed.merge(d->boxed);
        gone_[i] = !d->known;
        // Shown as an orphan only if it was shown then (a person hidden behind
        // another stays hidden while held).
        p.shown = p.shown && d->shown;
        p.unseen = p.shown && p.unseen;
        // Merged into a survivor (a twin on one thing): the person goes on with
        // it, never held as an orphan; into the survivor's own person when it
        // has one (which takes this one's separations), else bound to the
        // survivor's track.
        if (d->into) {
          const auto survivor =
              std::find_if(persons_.begin(), persons_.begin() + before,
                           [&](const PersonState &q) {
                             return &q != &p && q.track == d->into;
                           });
          if (survivor != persons_.begin() + before) {
            survivor->boxed.merge(p.boxed);
            gone_[i] = 1;
          } else if (const auto s = track_of(*d->into); s != tracks.end()) {
            p.track = d->into;
            gone_[i] = 0;
            const bool known = s->known(params_, t);
            p.shown = known || s->unseen(params_, t);
            p.unseen = p.shown && !known;
            continue;
          }
        }
      }
    }
    p.track.reset();
    p.velocity_valid = false;
  }
  const auto follow = [&](PersonState &person, Track &tr) {
    person.track = tr.id;
    person.at = {tr.x[0], tr.x[1], tr.z};
    person.velocity = {tr.x[2], tr.x[3], 0.0};
    person.velocity_valid = velocity_known(tr, t);
    person.last = t;
    person.boxed.merge(tr.boxed);
    tr.boxed.merge(person.boxed);
    if (tr.sight && (!person.sight || tr.sight->stamp >= person.sight->stamp))
      person.sight = tr.sight;
  };
  // The bound persons first, with this cloud's evidence, before any identity is
  // decided.
  for (PersonState &p : persons_)
    if (p.track)
      follow(p, *track_of(*p.track));
  for (Track &tr : tracks) {
    const bool known = tr.known(params_, t);
    if (!(known || tr.unseen(params_, t)) ||
        std::any_of(persons_.begin(), persons_.end(),
                    [&](const auto &p) { return p.track == tr.id; }))
      continue;
    // Continue the nearest orphan still held, within reach of where it could
    // have walked since, unless a camera boxed the two apart.
    std::size_t index = persons_.size();
    double best = 0.0;
    for (std::size_t i = 0; i < before; ++i) {
      const PersonState &p = persons_[i];
      const double d = planar(p.at, tr.x[0], tr.x[1]);
      if (!p.track && !gone_[i] && t - p.last < params_.hold &&
          !p.boxed.apart(tr.boxed) &&
          d < params_.reach + params_.reach_speed * (t - p.last) &&
          (index == persons_.size() || d < best)) {
        index = i;
        best = d;
      }
    }
    if (index == persons_.size()) {
      // A twin beside a bound person draws nothing, unless a camera boxed the
      // two apart; the person takes its separations.
      const auto twin = std::find_if(
          persons_.begin(), persons_.end(), [&](const PersonState &p) {
            return p.track && p.shown &&
                   planar(p.at, tr.x[0], tr.x[1]) < params_.twin_person_m &&
                   !p.boxed.apart(tr.boxed);
          });
      // A camera naming the column beside an unseen person names that person:
      // it follows the named track, under its id (the unseen track then a
      // twin of it).
      if (twin != persons_.end() && twin->unseen && known) {
        twin->unseen = false;
        follow(*twin, tr);
        continue;
      }
      if (twin != persons_.end()) {
        twin->boxed.merge(tr.boxed);
        tr.boxed.merge(twin->boxed);
        continue;
      }
      PersonState fresh;
      fresh.id = next_++;
      fresh.born = t;
      persons_.push_back(fresh);
      gone_.push_back(0);
    }
    persons_[index].shown = true;
    persons_[index].unseen = !known;
    follow(persons_[index], tr);
  }
  const std::size_t n = persons_.size();
  // An orphan past its hold, or whose floor the cloud sees empty, goes: no
  // merge partner either.
  for (std::size_t i = 0; i < n; ++i) {
    const PersonState &p = persons_[i];
    const double unseen = t - p.last;
    if (!p.track && (unseen >= params_.hold ||
                     (unseen > params_.release_after && empty(p.at))))
      gone_[i] = 1;
  }
  // Two persons together: the younger goes after `merge_after` s beside the
  // same older one, unless a camera boxed them apart.
  for (std::size_t y = 0; y < n; ++y) {
    PersonState &young = persons_[y];
    std::size_t partner = n;
    for (std::size_t o = 0; o < n && !gone_[y] && young.shown; ++o) {
      const PersonState &old = persons_[o];
      // The named survive the unseen, else the older the younger.
      const bool first = old.unseen == young.unseen
                             ? old.born < young.born ||
                                   (old.born == young.born && old.id < young.id)
                             : young.unseen;
      if (o != y && !gone_[o] && old.shown && first &&
          !old.boxed.apart(young.boxed) &&
          planar(old.at, young.at.x, young.at.y) < params_.merge_m) {
        partner = o;
        break;
      }
    }
    if (partner == n) {
      young.together_id = 0;
      young.together = 0.0;
      continue;
    }
    young.together =
        young.together_id == persons_[partner].id ? young.together + dt : dt;
    young.together_id = persons_[partner].id;
    // The survivor takes the merged one's separations, so no third person boxed
    // apart from it merges in after; its track takes them at the next cloud.
    if (young.together > params_.merge_after) {
      gone_[y] = 1;
      persons_[partner].boxed.merge(young.boxed);
    }
  }
  // Whatever a person took in this step (a suppressed twin's, a merged person's
  // separations), its track takes now, before the tracker's next merge.
  for (std::size_t i = 0; i < n; ++i)
    if (!gone_[i] && persons_[i].track)
      track_of(*persons_[i].track)->boxed.merge(persons_[i].boxed);
  std::size_t w = 0;
  for (std::size_t i = 0; i < n; ++i)
    if (!gone_[i])
      persons_[w++] = persons_[i];
  persons_.resize(w);
}

} // namespace detection
