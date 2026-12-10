use fsik::{
    geometry::{Chain, Pose, Vec3},
    solver::{Options, Worker},
};
use nalgebra::{Quaternion, UnitQuaternion};
use std::{
    cell::RefCell,
    collections::HashMap,
    ffi::{CStr, c_char},
};
thread_local! {static MODELS:RefCell<HashMap<(String,String), Chain>>=RefCell::default();}
/// Offline ABI. The caller pins the two strings, seven angles, seven pose values and output.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn primary(
    path: *const c_char,
    tip: *const c_char,
    seed: *const [f64; 7],
    pose: *const [f64; 7],
    output: *mut [f64; 7],
) -> i32 {
    if path.is_null() || tip.is_null() || seed.is_null() || pose.is_null() || output.is_null() {
        return -1;
    }
    let (Ok(path), Ok(tip)) = (
        unsafe { CStr::from_ptr(path) }.to_str(),
        unsafe { CStr::from_ptr(tip) }.to_str(),
    ) else {
        return -1;
    };
    MODELS.with_borrow_mut(|models| {
        let key = (path.to_owned(), tip.to_owned());
        if !models.contains_key(&key) {
            let Ok(chain) = Chain::load(path, "root", tip) else {
                return -1;
            };
            models.insert(key.clone(), chain);
        }
        let p = unsafe { *pose };
        let target = Pose {
            position: Vec3::new(p[0], p[1], p[2]),
            orientation: UnitQuaternion::new_normalize(Quaternion::new(p[3], p[4], p[5], p[6])),
        };
        let options = Options {
            iterations: 100,
            position_tolerance: 0.0002,
            orientation_tolerance: std::f64::consts::PI / 1800.,
            max_step: 0.2,
            orientation_weight: 0.1,
        };
        match Worker::new(&models[&key]).solve_primary(options, target, unsafe { &*seed }) {
            Ok(s) => {
                unsafe { &mut *output }.copy_from_slice(&s.angles);
                0
            }
            Err(_) => 1,
        }
    })
}
