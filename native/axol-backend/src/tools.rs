use nalgebra::{Matrix3, Quaternion, Rotation3, UnitQuaternion, Vector3};

fn pose(values: &[f64]) -> Option<(Vector3<f64>, UnitQuaternion<f64>)> {
    let q = Quaternion::new(values[3], values[4], values[5], values[6]);
    if !values.iter().all(|v| v.is_finite()) || (q.norm() - 1.).abs() > 1e-6 {
        return None;
    }
    Some((
        Vector3::from_row_slice(&values[..3]),
        UnitQuaternion::new_unchecked(q),
    ))
}
fn write(out: &mut [f64], p: Vector3<f64>, r: UnitQuaternion<f64>, jaw: f64) {
    let q = r.quaternion();
    out.copy_from_slice(&[p.x, p.y, p.z, q.w, q.i, q.j, q.k, jaw]);
}

/// Policy action order per arm is translation, the first two rotation columns, then jaw.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn axol_decode_tools(row: *const [f64; 20], out: *mut [f64; 16]) -> i32 {
    if row.is_null() || out.is_null() {
        return -1;
    }
    let row = unsafe { &*row };
    if !row.iter().all(|v| v.is_finite()) {
        return -1;
    }
    let out = unsafe { &mut *out };
    for (v, o) in row.chunks_exact(10).zip(out.chunks_exact_mut(8)) {
        let unit = |v: Vector3<f64>| {
            let n = v.norm();
            if n < 1e-8 || !n.is_finite() {
                None
            } else {
                Some(v * (1. / n))
            }
        };
        let Some(x) = unit(Vector3::from_row_slice(&v[3..6])) else {
            return 1;
        };
        let raw = Vector3::from_row_slice(&v[6..9]);
        let Some(y) = unit(raw - x * x.dot(&raw)) else {
            return 1;
        };
        let m = Matrix3::from_columns(&[x, y, x.cross(&y)]);
        let q = UnitQuaternion::from_rotation_matrix(&Rotation3::from_matrix_unchecked(m));
        write(o, Vector3::from_row_slice(&v[..3]), q, v[9]);
    }
    0
}
#[unsafe(no_mangle)]
pub unsafe extern "C" fn axol_encode_tools(row: *const [f64; 16], out: *mut [f64; 20]) -> i32 {
    if row.is_null() || out.is_null() {
        return -1;
    }
    let (row, out) = unsafe { (&*row, &mut *out) };
    for (v, o) in row.chunks_exact(8).zip(out.chunks_exact_mut(10)) {
        let Some((p, r)) = pose(v) else {
            return -1;
        };
        let x = r * Vector3::x();
        let y = r * Vector3::y();
        o.copy_from_slice(&[p.x, p.y, p.z, x.x, x.y, x.z, y.x, y.y, y.z, v[7]]);
    }
    0
}
#[unsafe(no_mangle)]
pub unsafe extern "C" fn axol_compose_tools(
    anchor: *const [f64; 16],
    target: *const [f64; 16],
    relative: i32,
    out: *mut [f64; 16],
) -> i32 {
    if anchor.is_null() || target.is_null() || out.is_null() {
        return -1;
    }
    let (anchor, target, out) = unsafe { (&*anchor, &*target, &mut *out) };
    for ((a, t), o) in anchor
        .chunks_exact(8)
        .zip(target.chunks_exact(8))
        .zip(out.chunks_exact_mut(8))
    {
        let Some((origin, r)) = pose(a) else {
            return -1;
        };
        let Some((p, q)) = pose(t) else {
            return -1;
        };
        let (v, rot) = if relative != 0 {
            let inv = r.inverse();
            (inv * (-origin) + inv * p, inv * q)
        } else {
            (origin + r * p, r * q)
        };
        write(o, v, UnitQuaternion::new_normalize(rot.into_inner()), t[7]);
    }
    0
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn decode_rejects_collinear_and_nonfinite_columns() {
        let mut row = [0.; 20];
        row[3] = 1.;
        row[6] = 2.;
        let mut out = [0.; 16];
        assert_eq!(unsafe { axol_decode_tools(&row, &mut out) }, 1);
        row[3] = f64::NAN;
        assert_eq!(unsafe { axol_decode_tools(&row, &mut out) }, -1);
    }
}

/// Decode policy rotations and express each row in the same observation frame.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn axol_task_targets(
    anchor: *const [f64; 16],
    rows: *const [[f64; 20]; 32],
    out: *mut [[f64; 16]; 32],
    failed: *mut i32,
) -> i32 {
    if anchor.is_null() || rows.is_null() || out.is_null() || failed.is_null() {
        return -1;
    }
    for (i, (row, target)) in unsafe { (&*rows).iter().zip((&mut *out).iter_mut()) }.enumerate() {
        unsafe {
            *failed = i as i32;
        }
        let mut relative = [0.; 16];
        let status = unsafe { axol_decode_tools(row, &mut relative) };
        if status != 0 {
            return status;
        }
        relative[7] = relative[7].clamp(0., 1.);
        relative[15] = relative[15].clamp(0., 1.);
        if unsafe { axol_compose_tools(anchor, &relative, 0, target) } != 0 {
            return -1;
        }
    }
    0
}
