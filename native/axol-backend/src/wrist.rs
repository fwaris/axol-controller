use crate::ik::axol_ik_solve;
use fsik::geometry::Chain;
use nalgebra::{Quaternion, SMatrix, SVector, UnitQuaternion, Vector3};

type Joints = SVector<f64, 7>;
type Residual = SVector<f64, 8>;

/// Bounded finite-difference wrist fitting with the full robot's clearance
/// and optional repair pair supplied by the observation's immutable scene.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn axol_fit_wrist(
    chain: *const Chain,
    initial: *const [f64; 7],
    goal: *const [f64; 7],
    lower: *const [f64; 7],
    upper: *const [f64; 7],
    options: *const [f64; 4],
    iterations: i32,
    max_lift: f64,
    measure: extern "C" fn(*const f64, *mut f64) -> i32,
    output: *mut [f64; 7],
) -> i32 {
    unsafe {
        fit(
            chain,
            initial,
            goal,
            lower,
            upper,
            options,
            iterations,
            max_lift,
            |q, out| measure(q, out),
            output,
        )
    }
}

pub(crate) unsafe fn fit(
    chain: *const Chain,
    initial: *const [f64; 7],
    goal: *const [f64; 7],
    lower: *const [f64; 7],
    upper: *const [f64; 7],
    options: *const [f64; 4],
    iterations: i32,
    max_lift: f64,
    mut measure: impl FnMut(*const f64, *mut f64) -> i32,
    output: *mut [f64; 7],
) -> i32 {
    if chain.is_null()
        || initial.is_null()
        || goal.is_null()
        || lower.is_null()
        || upper.is_null()
        || options.is_null()
        || output.is_null()
        || !max_lift.is_finite()
    {
        return -1;
    }
    let (model, goal, lower, upper) = unsafe { (&*chain, &*goal, &*lower, &*upper) };
    if lower
        .iter()
        .zip(upper)
        .any(|(a, b)| !a.is_finite() || !b.is_finite() || a > b)
    {
        return -1;
    }
    let position = Vector3::from_row_slice(&goal[..3]);
    let target = UnitQuaternion::new_unchecked(Quaternion::new(goal[3], goal[4], goal[5], goal[6]));
    let mut evaluate = |q: &Joints| {
        let mut clearances = [0.; 2];
        let status = measure(q.as_ptr(), clearances.as_mut_ptr());
        if status != 0 {
            return Err(status);
        }
        let pose = model.forward(q.as_slice()).map_err(|_| -1)?;
        let dp = pose.position - position;
        let rot = (target * pose.orientation.inverse()).into_inner();
        let rot = if rot.w < 0. { -rot } else { rot };
        let axis = rot.vector();
        let length = axis.norm();
        let dr = axis
            * (if length < 1e-12 {
                2.
            } else {
                2. * length.atan2(rot.w) / length
            });
        let angle = dr.norm();
        let weight = 0.25 * (1. - 0.080 / angle.max(1e-10)).max(0.005);
        let [surface, gap] = clearances;
        let residual = Residual::from_row_slice(&[
            dp.x,
            dp.y,
            if dp.z > 0. { 0.01 * dp.z } else { dp.z },
            weight * dr.x,
            weight * dr.y,
            weight * dr.z,
            3. * (surface - 0.002).min(0.),
            3. * (gap - 0.002).min(0.),
        ]);
        if !residual
            .iter()
            .chain(clearances.iter())
            .all(|v| v.is_finite())
        {
            return Err(-1);
        }
        Ok((residual, pose, dp, angle, surface.min(gap)))
    };
    let mut run = || -> Result<i32, i32> {
        let mut q = Joints::from_row_slice(unsafe { &*initial });
        for iter in 0..=80 {
            let (residual, pose, dp, angle, gap) = evaluate(&q)?;
            if dp.x.hypot(dp.y) <= 0.0008
                && dp.z >= -0.0002
                && dp.z <= max_lift - 0.0002
                && angle <= 0.084
                && gap >= 0.0002
            {
                let p = pose.position;
                let r = pose.orientation.quaternion();
                let local = [p.x, p.y, p.z, r.w, r.i, r.j, r.k];
                let mut result = [0.; 10];
                let code = unsafe {
                    axol_ik_solve(
                        chain,
                        q.as_ptr(),
                        7,
                        local.as_ptr(),
                        options.cast(),
                        iterations,
                        1,
                        0.15,
                        result.as_mut_ptr(),
                    )
                };
                if code == 0 {
                    unsafe { (*output).copy_from_slice(&result[..7]) };
                }
                return Ok(if code == 0 { 0 } else { 1 });
            }
            if iter == 80 {
                break;
            }
            let mut jac = SMatrix::<f64, 8, 7>::zeros();
            for i in 0..7 {
                let mut probe = q;
                probe[i] += 0.00001;
                jac.set_column(i, &((evaluate(&probe)?.0 - residual) / 0.00001));
            }
            let normal = jac.transpose() * jac + SMatrix::<f64, 7, 7>::identity() * 0.00001;
            let delta = normal
                .cholesky()
                .ok_or(-1)?
                .solve(&(-jac.transpose() * residual));
            let scale = (0.15 / delta.amax().max(1e-12)).min(1.);
            let mut improved = false;
            for k in [1., 0.5, 0.25, 0.125, 0.0625] {
                let proposed =
                    Joints::from_fn(|i, _| (q[i] + k * scale * delta[i]).clamp(lower[i], upper[i]));
                if evaluate(&proposed)?.0.norm() < residual.norm() - 1e-10 {
                    q = proposed;
                    improved = true;
                    break;
                }
            }
            if !improved {
                break;
            }
        }
        Ok(1)
    };
    run().unwrap_or_else(|code| code)
}
