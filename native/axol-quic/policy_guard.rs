//! Single-use admission of an observation-bound candidate on the Jetson clock.
//! The caller supplies monotonic microseconds from the same robot clock for offer and adoption.
use std::sync::Mutex;

#[derive(Default)]
struct Gate {
    offer: Option<([u8; 32], u64, u64)>,
}

impl Gate {
    fn offer(&mut self, key: [u8; 32], now: u64, deadline: u64) -> bool {
        self.offer = None;
        if deadline <= now {
            return false;
        }
        self.offer = Some((key, now, deadline));
        true
    }

    fn consume(&mut self, key: [u8; 32], now: u64) -> bool {
        match self.offer {
            Some((expected, began, deadline))
                if key == expected && began <= now && now < deadline =>
            {
                self.offer = None;
                true
            }
            Some((_, began, deadline)) if now >= deadline || now < began => {
                self.offer = None;
                false
            }
            _ => false,
        }
    }
}

pub struct PolicyGate(Mutex<Gate>);

#[no_mangle]
pub extern "C" fn axol_gate_new() -> *mut PolicyGate {
    Box::into_raw(Box::new(PolicyGate(Mutex::new(Gate::default()))))
}

/// The SDK adapter owns this handle and destroys it once after its last call.
#[no_mangle]
pub unsafe extern "C" fn axol_gate_free(handle: *mut PolicyGate) {
    if !handle.is_null() {
        drop(Box::from_raw(handle));
    }
}

/// Digest points to exactly 32 readable bytes during this synchronous call.
#[no_mangle]
pub unsafe extern "C" fn axol_gate_offer(
    handle: *mut PolicyGate,
    digest: *const [u8; 32],
    now: u64,
    deadline: u64,
) -> bool {
    let (Some(handle), Some(key)) = (handle.as_ref(), digest.as_ref()) else {
        return false;
    };
    handle
        .0
        .lock()
        .is_ok_and(|mut state| state.offer(*key, now, deadline))
}

#[no_mangle]
pub unsafe extern "C" fn axol_gate_consume(
    handle: *mut PolicyGate,
    digest: *const [u8; 32],
    now: u64,
) -> bool {
    let (Some(handle), Some(key)) = (handle.as_ref(), digest.as_ref()) else {
        return false;
    };
    handle
        .0
        .lock()
        .is_ok_and(|mut state| state.consume(*key, now))
}

#[no_mangle]
pub unsafe extern "C" fn axol_gate_clear(handle: *mut PolicyGate) {
    if let Some(handle) = handle.as_ref() {
        if let Ok(mut state) = handle.0.lock() {
            state.offer = None;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn supersession_and_single_use() {
        let mut gate = Gate::default();
        assert!(gate.offer([1; 32], 11, 20));
        assert!(gate.offer([2; 32], 12, 20));
        assert!(!gate.consume([1; 32], 14));
        assert!(gate.consume([2; 32], 19));
        assert!(!gate.consume([2; 32], 19));
    }

    #[test]
    fn expired_or_backward_clock_invalidates() {
        let mut gate = Gate::default();
        for bad in [0, 20, 21] {
            assert!(gate.offer([3; 32], 10, 20));
            assert!(!gate.consume([3; 32], bad));
            assert!(!gate.consume([3; 32], 13));
        }
        assert!(!gate.offer([3; 32], 10, 10));
    }
}
