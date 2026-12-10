use fsik::geometry::{Chain, Pose, Vec3};
use fsik::solver::{Failure, Options, Worker};
use nalgebra::{Quaternion, UnitQuaternion};
use std::{
    ffi::{CStr, c_char},
    ptr, slice,
};

#[cfg(feature = "benchmark-cuda")]
#[repr(C)]
struct RegisteredChain {
    chain: Chain,
    id: u64,
}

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
        #[cfg(feature = "benchmark-cuda")]
        {
            static ID: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(1);
            Some(
                Box::into_raw(Box::new(RegisteredChain {
                    chain,
                    id: ID.fetch_add(1, std::sync::atomic::Ordering::Relaxed),
                }))
                .cast::<Chain>(),
            )
        }
        #[cfg(not(feature = "benchmark-cuda"))]
        Some(Box::into_raw(Box::new(chain)))
    };
    build().unwrap_or(ptr::null_mut())
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn axol_ik_release(chain: *mut Chain) {
    if !chain.is_null() {
        #[cfg(feature = "benchmark-cuda")]
        drop(unsafe { Box::from_raw(chain.cast::<RegisteredChain>()) });
        #[cfg(not(feature = "benchmark-cuda"))]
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
    #[cfg(feature = "benchmark-cuda")]
    let chain_id = unsafe { (*chain.cast::<RegisteredChain>()).id };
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
    static POOL: std::sync::OnceLock<Option<rayon::ThreadPool>> = std::sync::OnceLock::new();
    let pool = POOL.get_or_init(|| {
        let n = std::thread::available_parallelism()
            .map_or(1, usize::from)
            .saturating_sub(2)
            .clamp(1, 8);
        if n < 2 {
            None
        } else {
            rayon::ThreadPoolBuilder::new()
                .num_threads(n)
                .thread_name(|i| format!("axol-ik-{i}"))
                .build()
                .ok()
        }
    });
    let mut worker = match pool {
        Some(pool) => Worker::with_pool(chain, pool),
        None => Worker::new(chain),
    };
    #[cfg(feature = "benchmark-cuda")]
    if local == 0 {
        // The offline runner owns this process and supplies one robot profile.
        // A generation key prevents reuse if the caller releases and reloads a chain.
        thread_local! {
            static DEVICES: std::cell::RefCell<std::collections::HashMap<u64, fsik::cuda::Device>> = Default::default();
        }
        let result = DEVICES.with_borrow_mut(|devices| -> Result<_, String> {
            let wide = std::env::var_os("AXOL_REPLAY_SPECULATIVE").is_some();
            if wide {
                match worker.solve_primary(o, target, seed) {
                    Ok(s) => return Ok((true, s)),
                    Err(Failure::InvalidInput) => return Err("invalid seed".into()),
                    Err(Failure::NoConvergence(_)) => (),
                }
            }
            if !devices.contains_key(&chain_id) {
                if devices.len() >= 2 {
                    devices.clear();
                }
                devices.insert(chain_id, fsik::cuda::Device::new(chain)?);
            }
            let device = devices.get_mut(&chain_id).unwrap();
            if wide {
                let (ok, s, _) = device.solve_speculative((target, seed.to_vec()), o)?;
                return Ok((ok, s));
            }
            let (mut rows, _) = devices
                .get_mut(&chain_id)
                .unwrap()
                .solve_batch_with_options(&[(target, seed.to_vec())], o)?;
            Ok(rows.pop().unwrap())
        });
        let Ok((accepted, s)) = result else { return -1 };
        let out = unsafe { slice::from_raw_parts_mut(output, n + 3) };
        out[..n].copy_from_slice(&s.angles);
        out[n..].copy_from_slice(&[s.position_error, s.orientation_error, s.iterations as f64]);
        return if accepted { 0 } else { 1 };
    }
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

/// Resume an ordered vertical correction search on one arm. Each level yields
/// its first valid seed. The caller can lazily join left/right candidates.
pub(crate) unsafe fn next_lift(
    chain: *const Chain,
    seed: *const [f64; 7],
    target: *const [f64; 7],
    options: *const [f64; 4],
    iterations: i32,
    lower: f64,
    upper: f64,
    dz: f64,
    levels: i32,
    cursor: *mut i32,
    remaining: f64,
    verify: impl Fn(*const f64) -> i32,
    cancelled: extern "C" fn() -> i32,
    output: *mut [f64; 9],
) -> i32 {
    if chain.is_null()
        || seed.is_null()
        || target.is_null()
        || options.is_null()
        || cursor.is_null()
        || output.is_null()
        || ![lower, upper, dz, remaining].iter().all(|x| x.is_finite())
        || lower > upper
        || dz <= 0.
        || levels < 1
    {
        return -1;
    }
    let seed = unsafe { &*seed };
    let original = unsafe { *target };
    let started = std::time::Instant::now();
    let cursor = unsafe { &mut *cursor };
    if *cursor < 0 || *cursor > levels {
        return -1;
    }
    while *cursor < levels {
        let mut goal = original;
        goal[2] += f64::from(*cursor) * dz;
        *cursor += 1;
        for delta in [0., -0.35, 0.35, -0.7, 0.7] {
            if cancelled() != 0 {
                return 2;
            }
            if started.elapsed().as_secs_f64() >= remaining {
                return 1;
            }
            let mut hint = *seed;
            hint[2] = (hint[2] + delta).clamp(lower, upper);
            let mut result = [0.; 10];
            let status = unsafe {
                axol_ik_solve(
                    chain,
                    hint.as_ptr(),
                    7,
                    goal.as_ptr(),
                    options.cast(),
                    iterations,
                    0,
                    0.,
                    result.as_mut_ptr(),
                )
            };
            if status != 0 {
                continue;
            }
            let Ok(pose) = unsafe { &*chain }.forward(&result[..7]) else {
                return -1;
            };
            let residual = (pose.position - Vec3::from_row_slice(&goal[..3])).norm() * 1000.;
            let rotation =
                UnitQuaternion::new_unchecked(Quaternion::new(goal[3], goal[4], goal[5], goal[6]));
            let degrees = (2.
                * (pose.orientation.inverse() * rotation)
                    .w
                    .abs()
                    .min(1.)
                    .acos())
            .to_degrees();
            if !residual.is_finite() || !degrees.is_finite() || residual > 1. || degrees > 5. {
                continue;
            }
            match verify(result.as_ptr()) {
                0 => continue,
                1 => {
                    let out = unsafe { &mut *output };
                    out[..7].copy_from_slice(&result[..7]);
                    out[7] = (pose.position - Vec3::from_row_slice(&original[..3])).norm() * 1000.;
                    out[8] = degrees;
                    return 0;
                }
                _ => return -1,
            }
        }
    }
    1
}

/// Search the calibrated posture order. Try changing the right arm, then the
/// left, then both. Cache only IK solutions that pass Cartesian FK tolerances.
pub(crate) unsafe fn posture_pair(
    left: *const Chain,
    right: *const Chain,
    seed: *const [f64; 14],
    goals: *const [f64; 14],
    original: *const [[f64; 9]; 2],
    lower: *const [f64; 14],
    upper: *const [f64; 14],
    options: *const [f64; 4],
    iterations: i32,
    check: impl Fn(*const f64) -> i32,
    cancel: extern "C" fn() -> i32,
    out: *mut [[f64; 9]; 2],
) -> i32 {
    if left.is_null()
        || right.is_null()
        || seed.is_null()
        || goals.is_null()
        || original.is_null()
        || lower.is_null()
        || upper.is_null()
        || options.is_null()
        || out.is_null()
    {
        return -1;
    }
    let (seed, goals, original, lower, upper) =
        unsafe { (&*seed, &*goals, &*original, &*lower, &*upper) };
    if lower
        .iter()
        .zip(upper)
        .any(|(a, b)| !a.is_finite() || !b.is_finite() || a > b)
    {
        return -1;
    }
    let accept = |pair: [[f64; 9]; 2]| -> Result<bool, i32> {
        if cancel() != 0 {
            return Err(2);
        }
        match check(pair.as_ptr().cast()) {
            0 => Ok(false),
            1 => {
                unsafe { *out = pair };
                Ok(true)
            }
            _ => Err(-1),
        }
    };
    let search = || -> Result<i32, i32> {
        let mut saved: [Vec<[f64; 9]>; 2] = Default::default();
        for side in [1, 0] {
            let chain = if side == 0 { left } else { right };
            let offset = side * 7;
            let goal = &goals[offset..offset + 7];
            for joint in [2, 0, 1, 3] {
                for displacement in [-0.15, 0.15, -0.35, 0.35] {
                    if cancel() != 0 {
                        return Err(2);
                    }
                    let mut hint: [f64; 7] = seed[offset..offset + 7].try_into().map_err(|_| -1)?;
                    hint[joint] = (hint[joint] + displacement)
                        .clamp(lower[offset + joint], upper[offset + joint]);
                    let mut result = [0.; 10];
                    if unsafe {
                        axol_ik_solve(
                            chain,
                            hint.as_ptr(),
                            7,
                            goal.as_ptr(),
                            options.cast(),
                            iterations,
                            0,
                            0.,
                            result.as_mut_ptr(),
                        )
                    } != 0
                    {
                        continue;
                    }
                    let pose = unsafe { &*chain }.forward(&result[..7]).map_err(|_| -1)?;
                    let mm = (pose.position - Vec3::from_row_slice(&goal[..3])).norm() * 1000.;
                    let rot = UnitQuaternion::new_unchecked(Quaternion::new(
                        goal[3], goal[4], goal[5], goal[6],
                    ));
                    let angle = (2. * (pose.orientation.inverse() * rot).w.abs().min(1.).acos())
                        .to_degrees();
                    if !mm.is_finite() || !angle.is_finite() || mm > 1. || angle > 5. {
                        continue;
                    }
                    let mut candidate = [0.; 9];
                    candidate[..7].copy_from_slice(&result[..7]);
                    candidate[7] = mm;
                    candidate[8] = angle;
                    let mut pair = *original;
                    pair[side] = candidate;
                    if accept(pair)? {
                        return Ok(0);
                    }
                    saved[side].push(candidate);
                }
            }
        }
        for l in &saved[0] {
            for r in &saved[1] {
                if accept([*l, *r])? {
                    return Ok(0);
                }
            }
        }
        Ok(1)
    };
    search().unwrap_or_else(|err| err)
}

/// Forward verification on the very same immutable chain as the IK solve.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn axol_ik_forward(
    chain: *const Chain,
    joints: *const f64,
    n: usize,
    out: *mut [f64; 7],
) -> i32 {
    if chain.is_null() || joints.is_null() || out.is_null() {
        return -1;
    }
    let chain = unsafe { &*chain };
    if chain.names().len() != n {
        return -1;
    }
    let q = unsafe { slice::from_raw_parts(joints, n) };
    if !q.iter().all(|a| a.is_finite()) {
        return -1;
    }
    let Ok(pose) = chain.forward(q) else {
        return -1;
    };
    let p = pose.position;
    let r = pose.orientation.quaternion();
    unsafe { *out = [p.x, p.y, p.z, r.w, r.i, r.j, r.k] };
    0
}
