//! The C API: how a C++ node (or anything that speaks C) uses the rule.
//!
//! The seam between two languages is where mistakes hide, so it is kept dull:
//!
//! - **Plain data across it.** Numbers and `#[repr(C)]` structs of numbers go in and come
//!   out by value. No Rust type, no string to free, no callback.
//! - **One owner.** `tilt_new` gives a handle, `tilt_free` takes it back, and every other
//!   call only borrows it. C++ never looks inside.
//! - **Nothing trusted from the other side.** A null handle is answered, not followed. An
//!   enum that comes IN is taken as a number and checked: C++ can hand over any integer.
//! - **No panic crosses it.** These functions hold nothing that can panic, and the release
//!   build aborts on one (`Cargo.toml`) rather than unwind into C++.
//!
//! The header, `tilt.h`, is written by `cbindgen` from this file when the ROS package
//! builds.

use std::ffi::c_char;

use crate::{Limits, State, Tilt};

/// The limits, as C sees them. The fields are [`Limits`]'s.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct TiltLimits {
    pub tilted_rad: f64,
    pub over_rad: f64,
    pub back_rad: f64,
    pub hold_s: f64,
}

/// What the body is. The numbers are part of the API: they never change.
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TiltState {
    Unknown = 0,
    Level = 1,
    Tilted = 2,
    Over = 3,
}

impl From<State> for TiltState {
    fn from(state: State) -> Self {
        match state {
            State::Unknown => TiltState::Unknown,
            State::Level => TiltState::Level,
            State::Tilted => TiltState::Tilted,
            State::Over => TiltState::Over,
        }
    }
}

/// The answer to one sample.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct TiltReading {
    /// The state after this sample.
    pub state: TiltState,
    /// The tilt this sample showed, in radians. Meaningful only when `used` is true.
    pub tilt_rad: f64,
    /// Whether the sample was used: false for a time that goes back or a quaternion that
    /// is not one, and for a null handle.
    pub used: bool,
    /// Whether this sample changed the state.
    pub changed: bool,
}

/// The limits the rule starts from. Change what you need, then call `tilt_new`.
#[no_mangle]
pub extern "C" fn tilt_default_limits() -> TiltLimits {
    let l = Limits::default();
    TiltLimits {
        tilted_rad: l.tilted_rad,
        over_rad: l.over_rad,
        back_rad: l.back_rad,
        hold_s: l.hold_s,
    }
}

/// A new rule. Null when the limits cannot be judged by: check before you use it.
/// Give the handle back with `tilt_free`.
#[no_mangle]
pub extern "C" fn tilt_new(limits: TiltLimits) -> *mut Tilt {
    let limits = Limits {
        tilted_rad: limits.tilted_rad,
        over_rad: limits.over_rad,
        back_rad: limits.back_rad,
        hold_s: limits.hold_s,
    };
    match Tilt::new(limits) {
        Some(tilt) => Box::into_raw(Box::new(tilt)),
        None => std::ptr::null_mut(),
    }
}

/// One sample: its time in seconds and the orientation as a quaternion.
///
/// # Safety
/// `tilt` is null or a handle from `tilt_new` that was not freed, used from one thread at a
/// time.
#[no_mangle]
pub unsafe extern "C" fn tilt_feed(
    tilt: *mut Tilt,
    stamp_s: f64,
    w: f64,
    x: f64,
    y: f64,
    z: f64,
) -> TiltReading {
    // SAFETY: the caller's promise above; null is answered here.
    let Some(tilt) = (unsafe { tilt.as_mut() }) else {
        return TiltReading {
            state: TiltState::Unknown,
            tilt_rad: 0.0,
            used: false,
            changed: false,
        };
    };
    let reading = tilt.feed(stamp_s, w, x, y, z);
    TiltReading {
        state: reading.state.into(),
        tilt_rad: reading.tilt_rad.unwrap_or(0.0),
        used: reading.tilt_rad.is_some(),
        changed: reading.changed,
    }
}

/// The state's name, for a log line or a message: text that lives as long as the program,
/// never freed. The state comes in as a number: one that names no state is "invalid".
#[no_mangle]
pub extern "C" fn tilt_state_name(state: i32) -> *const c_char {
    let name: &'static [u8] = match state {
        0 => b"unknown\0",
        1 => b"level\0",
        2 => b"tilted\0",
        3 => b"over\0",
        _ => b"invalid\0",
    };
    name.as_ptr().cast()
}

/// Give a handle back. Null is fine; a handle is freed once.
///
/// # Safety
/// `tilt` is null or a handle from `tilt_new` that was not freed yet.
#[no_mangle]
pub unsafe extern "C" fn tilt_free(tilt: *mut Tilt) {
    if !tilt.is_null() {
        // SAFETY: the caller's promise above.
        drop(unsafe { Box::from_raw(tilt) });
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::ffi::CStr;

    #[test]
    fn the_whole_life_of_a_handle() {
        let tilt = tilt_new(tilt_default_limits());
        assert!(!tilt.is_null());
        // SAFETY: a live handle from tilt_new, this thread only.
        let first = unsafe { tilt_feed(tilt, 1.0, 1.0, 0.0, 0.0, 0.0) };
        assert!(first.used && first.changed);
        assert_eq!(first.state, TiltState::Level);
        // SAFETY: as above.
        let bad = unsafe { tilt_feed(tilt, 2.0, 0.0, 0.0, 0.0, 0.0) };
        assert!(!bad.used && !bad.changed);
        assert_eq!(bad.state, TiltState::Level);
        // SAFETY: freed once.
        unsafe { tilt_free(tilt) };
    }

    #[test]
    fn what_c_can_get_wrong_is_answered() {
        let mut limits = tilt_default_limits();
        limits.over_rad = 0.1;
        assert!(tilt_new(limits).is_null());
        // SAFETY: null is one of the two things the functions take.
        let r = unsafe { tilt_feed(std::ptr::null_mut(), 1.0, 1.0, 0.0, 0.0, 0.0) };
        assert!(!r.used && !r.changed);
        assert_eq!(r.state, TiltState::Unknown);
        // SAFETY: as above.
        unsafe { tilt_free(std::ptr::null_mut()) };
    }

    #[test]
    fn the_names_and_the_numbers_agree() {
        for (state, name) in [
            (State::Unknown, "unknown"),
            (State::Level, "level"),
            (State::Tilted, "tilted"),
            (State::Over, "over"),
        ] {
            let number = TiltState::from(state) as i32;
            // SAFETY: tilt_state_name returns text that ends in a NUL and is never freed.
            let said = unsafe { CStr::from_ptr(tilt_state_name(number)) };
            assert_eq!(said.to_str().unwrap(), name);
            assert_eq!(state.name(), name);
        }
        // SAFETY: as above.
        let said = unsafe { CStr::from_ptr(tilt_state_name(99)) };
        assert_eq!(said.to_str().unwrap(), "invalid");
    }
}
