use std::slice;

/// Evaluate a stationary-start, shared-clock policy prefix and its analytic brake.
/// Managed callers supply validated rows, positive durations and the output buffer size.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn axol_sample_prefix(
    rows: *const f64,
    spans: *const f64,
    edges: usize,
    rate: f64,
    duration: f64,
    brake: f64,
    ticks: usize,
    output: *mut f64,
    cancelled: extern "C" fn() -> i32,
) -> i32 {
    if rows.is_null()
        || spans.is_null()
        || output.is_null()
        || edges == 0
        || !duration.is_finite()
        || !rate.is_finite()
        || !brake.is_finite()
        || rate <= 0.
        || brake <= 0.
        || brake > duration
        || ticks != ((duration * rate).round_ties_even() as usize).saturating_add(1)
    {
        return -1;
    }
    let spans = unsafe { slice::from_raw_parts(spans, edges) };
    let rows = unsafe { slice::from_raw_parts(rows, (edges + 1) * 16) };
    let out = unsafe { slice::from_raw_parts_mut(output, ticks * 48) };
    if spans.iter().any(|s| !s.is_finite() || *s <= 0.) || rows.iter().any(|x| !x.is_finite()) {
        return -1;
    }
    let mut velocities = vec![0.; rows.len()];
    let mut times = vec![0.; edges + 1];
    for (i, &span) in spans.iter().enumerate() {
        times[i + 1] = times[i] + span;
    }
    for i in 1..edges {
        for j in 0..16 {
            let k = i * 16 + j;
            let a = (rows[k] - rows[k - 16]) / spans[i - 1];
            let b = (rows[k + 16] - rows[k]) / spans[i];
            if a * b > 0. {
                velocities[k] = 2. * a * b / (a + b);
            }
        }
    }
    let stop = duration - brake;
    let mut edge = 0;
    for (tick, result) in out.chunks_exact_mut(48).enumerate() {
        if tick % 128 == 0 && cancelled() != 0 {
            return 1;
        }
        let t = tick as f64 / rate;
        let (clock, speed, accel) = if t <= stop {
            (t, 1., 0.)
        } else {
            let u = ((t - stop) / brake).min(1.);
            (
                stop + brake * (u - u * u * u + 0.5 * u * u * u * u),
                1. - 3. * u * u + 2. * u * u * u,
                (-6. * u + 6. * u * u) / brake,
            )
        };
        let clock = clock.clamp(0., times[edges]);
        while edge + 1 < edges && times[edge + 1] < clock {
            edge += 1;
        }
        let span = spans[edge];
        let x = ((clock - times[edge]) / span).clamp(0., 1.);
        for j in 0..16 {
            let k = edge * 16 + j;
            let c0 = rows[k];
            let c1 = velocities[k] * span;
            let delta = rows[k + 16] - c0 - c1;
            let v = velocities[k + 16] * span - c1;
            let c3 = 10. * delta - 4. * v;
            let c4 = -15. * delta + 7. * v;
            let c5 = 6. * delta - 3. * v;
            result[j] = c0 + x * (c1 + x * x * (c3 + x * (c4 + x * c5)));
            let velocity = (c1 + x * x * (3. * c3 + x * (4. * c4 + x * 5. * c5))) / span;
            let acceleration = x * (6. * c3 + x * (12. * c4 + x * 20. * c5)) / (span * span);
            result[16 + j] = velocity * speed;
            result[32 + j] = acceleration * speed * speed + velocity * accel;
        }
    }
    0
}

/// Check submitted positions and analytic derivatives, including independent sampled differences.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn axol_check_dynamics(
    data: *const f64,
    count: usize,
    rate: f64,
    arm_v: f64,
    arm_a: f64,
    grip_v: f64,
    grip_a: f64,
) -> i32 {
    if data.is_null()
        || count == 0
        || count > isize::MAX as usize / 384
        || [rate, arm_v, arm_a, grip_v, grip_a]
            .iter()
            .any(|x| !x.is_finite() || *x <= 0.)
    {
        return -1;
    }
    let rows = unsafe { slice::from_raw_parts(data, count * 48) };
    let mut last_speed = [0.; 16];
    for (i, row) in rows.chunks_exact(48).enumerate() {
        for j in 0..16 {
            let (v, a) = if j == 7 || j == 15 {
                (grip_v, grip_a)
            } else {
                (arm_v, arm_a)
            };
            if !row[j].is_finite()
                || !row[16 + j].is_finite()
                || !row[32 + j].is_finite()
                || row[16 + j].abs() > v + 1e-6
                || row[32 + j].abs() > a + 1e-6
            {
                return 1;
            }
            if i > 0 {
                let speed = (row[j] - rows[(i - 1) * 48 + j]) * rate;
                if speed.abs() > v + 1e-5
                    || (i > 1 && (speed - last_speed[j]).abs() * rate > a + 1e-4)
                {
                    return 2;
                }
                last_speed[j] = speed;
            }
        }
    }
    0
}

#[cfg(test)]
mod dynamics_tests {
    use super::axol_check_dynamics;

    #[test]
    fn validates_reported_and_observed_motion() {
        let mut data = [0.; 144];
        let check = |rows: &[f64]| unsafe {
            axol_check_dynamics(rows.as_ptr(), 3, 120., 0.05, 0.1, 0.1, 0.2)
        };
        assert_eq!(check(&data), 0);
        data[48 + 16] = 0.051;
        assert_eq!(check(&data), 1);
        data[48 + 16] = 0.;
        data[96] = 0.04 / 120.;
        assert_eq!(check(&data), 2);
        data[96] = 0.;
        data[32 + 7] = f64::NAN;
        assert_eq!(check(&data), 1);
    }
}
