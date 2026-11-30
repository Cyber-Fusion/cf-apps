//! Is the body level, tilted or over? The rule, and nothing of ROS.
//!
//! This is the half of a program that decides. It takes plain numbers (a time and an
//! orientation), keeps its own state and answers with plain numbers, so it is tested here
//! with `cargo test`, with no robot and no ROS, and any program can use it: the C++ node in
//! `src/tilt_watch` through the C API in [`capi`], another Rust crate directly.
//!
//! The rule: the tilt is the angle between the body's up axis and the world's. It is
//! `Tilted` from `tilted_rad` and `Over` from `over_rad`. To come back down a step the tilt
//! must fall `back_rad` under that step's angle (hysteresis: a body that rocks at the
//! threshold does not flicker), and a new state counts only once it held for `hold_s`.
//!
//! What "held" means here: the samples the rule could use kept asking for the new state
//! from one to another at least `hold_s` later. The rule does not count samples, so two of
//! them with a silence between are enough: a caller that must know the samples kept coming
//! watches for that itself. The first usable sample is taken at once, since there is no
//! earlier state to hold against.

// In the C API every use of a raw pointer says so, in a block of its own.
#![deny(unsafe_op_in_unsafe_fn)]

pub mod capi;

/// The angles and the time the rule is judged by.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Limits {
    /// Tilted from this angle, in radians.
    pub tilted_rad: f64,
    /// Over (on its side, or further) from this angle, in radians.
    pub over_rad: f64,
    /// How far under a step's angle the tilt must fall to leave that step, in radians.
    pub back_rad: f64,
    /// How long a new state must hold before it counts, in seconds.
    pub hold_s: f64,
}

impl Default for Limits {
    fn default() -> Self {
        Limits {
            tilted_rad: 0.35,
            over_rad: 1.05,
            back_rad: 0.05,
            hold_s: 0.3,
        }
    }
}

impl Limits {
    /// Whether the rule can be judged by these: finite, ordered, and a way back down.
    pub fn valid(&self) -> bool {
        let all = [self.tilted_rad, self.over_rad, self.back_rad, self.hold_s];
        all.iter().all(|v| v.is_finite())
            && self.back_rad >= 0.0
            && self.hold_s >= 0.0
            && self.tilted_rad > self.back_rad
            && self.over_rad > self.tilted_rad
            && self.over_rad <= std::f64::consts::PI
    }
}

/// What the body is, by the rule.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    /// No usable sample yet.
    Unknown,
    Level,
    Tilted,
    Over,
}

impl State {
    pub fn name(self) -> &'static str {
        match self {
            State::Unknown => "unknown",
            State::Level => "level",
            State::Tilted => "tilted",
            State::Over => "over",
        }
    }
}

/// The answer to one sample.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Reading {
    /// The state after this sample.
    pub state: State,
    /// The tilt this sample showed, in radians; `None` for a sample that was not used.
    pub tilt_rad: Option<f64>,
    /// Whether this sample changed the state.
    pub changed: bool,
}

/// The tilt of an orientation, in radians: the angle between the body's up axis and the
/// world's. The quaternion need not be of unit length. `None` for one that is no
/// orientation: a component not finite, or every component under one millionth.
pub fn tilt_of(w: f64, x: f64, y: f64, z: f64) -> Option<f64> {
    // Each component is checked by itself: `f64::max` below passes over a NaN that stands
    // beside a number, and the angle would come out NaN.
    if ![w, x, y, z].iter().all(|c| c.is_finite()) {
        return None;
    }
    // Scaled by its largest component before anything is squared: a very large or a very
    // small quaternion must not overflow or vanish on the way.
    let largest = w.abs().max(x.abs()).max(y.abs()).max(z.abs());
    if largest < 1e-6 {
        return None;
    }
    let (w, x, y, z) = (w / largest, x / largest, y / largest, z / largest);
    let norm2 = w * w + x * x + y * y + z * z;
    // The world's up component of the body's up axis, for the unit quaternion.
    let up = 1.0 - 2.0 * (x * x + y * y) / norm2;
    Some(up.clamp(-1.0, 1.0).acos())
}

/// The rule's state between samples.
#[derive(Clone, Debug)]
pub struct Tilt {
    limits: Limits,
    state: State,
    /// A state the samples ask for and that has not held long enough yet, with the time
    /// it was first asked for.
    pending: Option<(State, f64)>,
    last_stamp: Option<f64>,
}

impl Tilt {
    /// `None` when the limits cannot be judged by (see [`Limits::valid`]).
    pub fn new(limits: Limits) -> Option<Tilt> {
        limits.valid().then_some(Tilt {
            limits,
            state: State::Unknown,
            pending: None,
            last_stamp: None,
        })
    }

    pub fn state(&self) -> State {
        self.state
    }

    /// The state this tilt asks for, seen from the state the rule is in.
    fn asked(&self, tilt: f64) -> State {
        let l = &self.limits;
        // Leaving a step takes `back_rad` more than entering it.
        let (over_at, tilted_at) = match self.state {
            State::Over => (l.over_rad - l.back_rad, l.tilted_rad - l.back_rad),
            State::Tilted => (l.over_rad, l.tilted_rad - l.back_rad),
            State::Level | State::Unknown => (l.over_rad, l.tilted_rad),
        };
        if tilt >= over_at {
            State::Over
        } else if tilt >= tilted_at {
            State::Tilted
        } else {
            State::Level
        }
    }

    /// One sample: its time in seconds (any clock that only goes forward) and the
    /// orientation as a quaternion. A sample that cannot be used (a time that is not
    /// finite or goes back, a quaternion that is not one) changes nothing.
    pub fn feed(&mut self, stamp_s: f64, w: f64, x: f64, y: f64, z: f64) -> Reading {
        let unused = Reading {
            state: self.state,
            tilt_rad: None,
            changed: false,
        };
        if !stamp_s.is_finite() || self.last_stamp.is_some_and(|last| stamp_s < last) {
            return unused;
        }
        let Some(tilt) = tilt_of(w, x, y, z) else {
            return unused;
        };
        self.last_stamp = Some(stamp_s);

        let asked = self.asked(tilt);
        let mut changed = false;
        if self.state == State::Unknown {
            // The first usable sample says what the body is: there is nothing to hold against.
            self.state = asked;
            self.pending = None;
            changed = true;
        } else if asked == self.state {
            self.pending = None;
        } else {
            let since = match self.pending {
                Some((state, since)) if state == asked => since,
                _ => stamp_s,
            };
            if stamp_s - since >= self.limits.hold_s {
                self.state = asked;
                self.pending = None;
                changed = true;
            } else {
                self.pending = Some((asked, since));
            }
        }
        Reading {
            state: self.state,
            tilt_rad: Some(tilt),
            changed,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The quaternion of a roll by `angle` radians.
    fn rolled(angle: f64) -> (f64, f64, f64, f64) {
        ((angle / 2.0).cos(), (angle / 2.0).sin(), 0.0, 0.0)
    }

    fn feed(t: &mut Tilt, stamp: f64, angle: f64) -> Reading {
        let (w, x, y, z) = rolled(angle);
        t.feed(stamp, w, x, y, z)
    }

    #[test]
    fn the_tilt_of_an_orientation() {
        assert!(tilt_of(1.0, 0.0, 0.0, 0.0).unwrap().abs() < 1e-9);
        let (w, x, y, z) = rolled(0.5);
        assert!((tilt_of(w, x, y, z).unwrap() - 0.5).abs() < 1e-9);
        // A pitch counts as a roll does, a yaw not at all.
        let pitch = tilt_of((0.4f64 / 2.0).cos(), 0.0, (0.4f64 / 2.0).sin(), 0.0).unwrap();
        assert!((pitch - 0.4).abs() < 1e-9);
        let yaw = tilt_of((1.2f64 / 2.0).cos(), 0.0, 0.0, (1.2f64 / 2.0).sin()).unwrap();
        assert!(yaw.abs() < 1e-9);
        // On its back.
        let (w, x, y, z) = rolled(std::f64::consts::PI);
        assert!((tilt_of(w, x, y, z).unwrap() - std::f64::consts::PI).abs() < 1e-6);
        // Not of unit length is still an orientation, at any size: without the division by
        // its length a roll of 0.5 rad scaled by 3 would read as another angle.
        let (w, x, y, z) = rolled(0.5);
        assert!((tilt_of(3.0 * w, 3.0 * x, 3.0 * y, 3.0 * z).unwrap() - 0.5).abs() < 1e-9);
        // Too large to square: w = 5e153 and x = 1e154 is a roll of 2 atan(2).
        let big = tilt_of(5e153, 1e154, 0.0, 0.0).unwrap();
        assert!((big - 2.0 * 2.0f64.atan()).abs() < 1e-9);
        // Nothing, next to nothing and not-a-number are no orientation.
        assert_eq!(tilt_of(0.0, 0.0, 0.0, 0.0), None);
        assert_eq!(tilt_of(1e-7, 0.0, 0.0, 0.0), None);
        assert_eq!(tilt_of(f64::NAN, 0.0, 0.0, 0.0), None);
        assert_eq!(tilt_of(f64::INFINITY, 0.0, 0.0, 0.0), None);
        // One bad component beside good ones is no orientation either.
        assert_eq!(tilt_of(1.0, f64::NAN, 0.0, 0.0), None);
        assert_eq!(tilt_of(1.0, 0.0, 0.0, f64::NEG_INFINITY), None);
    }

    #[test]
    fn limits_that_cannot_be_judged_by_are_refused() {
        assert!(Limits::default().valid());
        let bad = [
            Limits {
                tilted_rad: f64::NAN,
                ..Limits::default()
            },
            Limits {
                over_rad: 0.2,
                ..Limits::default()
            },
            Limits {
                back_rad: 0.5,
                ..Limits::default()
            },
            Limits {
                back_rad: -0.1,
                ..Limits::default()
            },
            Limits {
                hold_s: -1.0,
                ..Limits::default()
            },
            Limits {
                over_rad: 4.0,
                ..Limits::default()
            },
        ];
        for limits in bad {
            assert!(!limits.valid(), "{limits:?}");
            assert!(Tilt::new(limits).is_none(), "{limits:?}");
        }
    }

    #[test]
    fn the_first_sample_says_what_the_body_is() {
        let mut t = Tilt::new(Limits::default()).unwrap();
        assert_eq!(t.state(), State::Unknown);
        let r = feed(&mut t, 10.0, 1.3);
        assert_eq!((r.state, r.changed), (State::Over, true));
    }

    #[test]
    fn a_new_state_counts_once_it_held() {
        let mut t = Tilt::new(Limits::default()).unwrap();
        feed(&mut t, 0.0, 0.0);
        // Tilted for 0.2 s: not yet.
        assert_eq!(feed(&mut t, 1.0, 0.5).state, State::Level);
        assert_eq!(feed(&mut t, 1.2, 0.5).state, State::Level);
        // Back level in between: the count starts again.
        assert_eq!(feed(&mut t, 1.25, 0.1).state, State::Level);
        assert_eq!(feed(&mut t, 1.3, 0.5).state, State::Level);
        let r = feed(&mut t, 1.65, 0.5);
        assert_eq!((r.state, r.changed), (State::Tilted, true));
        assert!(!feed(&mut t, 1.7, 0.5).changed);
    }

    #[test]
    fn coming_back_takes_the_margin() {
        let limits = Limits {
            hold_s: 0.0,
            ..Limits::default()
        };
        let mut t = Tilt::new(limits).unwrap();
        feed(&mut t, 0.0, 0.0);
        assert_eq!(feed(&mut t, 1.0, 0.36).state, State::Tilted);
        // Just under the angle it entered at: still tilted.
        assert_eq!(feed(&mut t, 2.0, 0.32).state, State::Tilted);
        // Under the angle less the margin: level again.
        assert_eq!(feed(&mut t, 3.0, 0.29).state, State::Level);
        // The same going over and coming back.
        assert_eq!(feed(&mut t, 4.0, 1.1).state, State::Over);
        assert_eq!(feed(&mut t, 5.0, 1.02).state, State::Over);
        assert_eq!(feed(&mut t, 6.0, 0.9).state, State::Tilted);
    }

    #[test]
    fn a_sample_that_cannot_be_used_changes_nothing() {
        let limits = Limits {
            hold_s: 0.0,
            ..Limits::default()
        };
        let mut t = Tilt::new(limits).unwrap();
        feed(&mut t, 5.0, 0.0);
        // A time that goes back, a time that is no number, an orientation that is none.
        for r in [
            feed(&mut t, 4.0, 1.3),
            feed(&mut t, f64::NAN, 1.3),
            t.feed(6.0, 0.0, 0.0, 0.0, 0.0),
            t.feed(6.0, f64::INFINITY, 0.0, 0.0, 0.0),
            t.feed(6.0, 1.0, f64::NAN, 0.0, 0.0),
        ] {
            assert_eq!(
                (r.state, r.tilt_rad, r.changed),
                (State::Level, None, false)
            );
        }
        // And the next good one is judged as if they had not come.
        assert_eq!(feed(&mut t, 6.0, 1.3).state, State::Over);
    }
}
