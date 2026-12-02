use fsik::geometry::{Chain, Pose, Vec3};
use fsik::solver::{Failure, Options, Worker};
use nalgebra::{Quaternion, UnitQuaternion};
use std::{
    ffi::{CStr, c_char},
    ptr, slice,
};

/// All strings are borrowed for this call. The managed owner releases the immutable chain.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn axol_ik_chain(
    xml: *const c_char,
    base: *const c_char,
    tip: *const c_char,
    names: *const c_char,
) -> *mut Chain {
    if [xml, base, tip, names].iter().any(|p| p.is_null()) {
        return ptr::null_mut();
    }
    let build = || {
        let text = |p| unsafe { CStr::from_ptr(p) }.to_str().ok();
        let chain = Chain::from_urdf(text(xml)?, text(base)?, text(tip)?).ok()?;
        if chain.names().join("\n") != text(names)? {
            return None;
        }
        Some(Box::into_raw(Box::new(chain)))
    };
    build().unwrap_or(ptr::null_mut())
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn axol_ik_release(chain: *mut Chain) {
    if !chain.is_null() {
        drop(unsafe { Box::from_raw(chain) });
    }
}

/// Returns success, no convergence (with best configuration), or invalid input.
/// Buffers are pinned by the synchronous managed caller. Chain ownership is shared read-only.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn axol_ik_solve(
    chain: *const Chain,
    seed: *const f64,
    n: usize,
    pose: *const f64,
    options: *const f64,
    iterations: i32,
    local: i32,
    radius: f64,
    output: *mut f64,
) -> i32 {
    if chain.is_null()
        || seed.is_null()
        || pose.is_null()
        || options.is_null()
        || output.is_null()
        || iterations <= 0
    {
        return -1;
    }
    let chain = unsafe { &*chain };
    if chain.names().len() != n {
        return -1;
    }
    let seed = unsafe { slice::from_raw_parts(seed, n) };
    let p = unsafe { slice::from_raw_parts(pose, 7) };
    let o = unsafe { slice::from_raw_parts(options, 4) };
    let q = Quaternion::new(p[3], p[4], p[5], p[6]);
    if !q.norm().is_finite() || (q.norm() - 1.).abs() > 1e-6 {
        return -1;
    }
    let target = Pose {
        position: Vec3::new(p[0], p[1], p[2]),
        orientation: UnitQuaternion::new_unchecked(q),
    };
    let o = Options {
        iterations: iterations as usize,
        position_tolerance: o[0],
        orientation_tolerance: o[1],
        max_step: o[2],
        orientation_weight: o[3],
    };
    let mut worker = Worker::new(chain);
    let result = if local != 0 {
        worker.solve_near(o, radius, target, seed)
    } else {
        worker.solve(o, target, seed)
    };
    let (code, solution) = match result {
        Ok(s) => (0, s),
        Err(Failure::NoConvergence(s)) => (1, s),
        Err(Failure::InvalidInput) => return -1,
    };
    let out = unsafe { slice::from_raw_parts_mut(output, n + 3) };
    out[..n].copy_from_slice(&solution.angles);
    out[n..].copy_from_slice(&[
        solution.position_error,
        solution.orientation_error,
        solution.iterations as f64,
    ]);
    code
}
