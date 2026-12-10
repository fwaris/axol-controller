use crate::collision::{Point, axol_box_distance, axol_capsule_distance};
use crate::frames::{Frame, Joint, axol_frames};
use nalgebra::{Quaternion, UnitQuaternion, Vector3};
use std::slice;

#[repr(C)]
pub struct Shape {
    link: i32,
    a: [f64; 3],
    b: [f64; 3],
    radius: f64,
}
#[repr(C)]
pub struct BoxShape {
    link: i32,
    offset: [f64; 3],
    orientation: [f64; 4],
    half: [f64; 3],
}
#[repr(C)]
pub struct Rule {
    first: i32,
    second: i32,
    floor: f64,
}
fn point(v: Vector3<f64>) -> Point {
    Point {
        x: v.x,
        y: v.y,
        z: v.z,
    }
}
#[repr(C)]
pub struct Violation {
    sample: i32,
    rule: i32,
    distance: f64,
    required: f64,
}

/// Bound each sampled pose by the larger displacement on its two adjacent edges.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn axol_sweep_margins(
    path: *const f64,
    count: usize,
    radius: f64,
    extra: f64,
    output: *mut f64,
) -> i32 {
    if path.is_null()
        || output.is_null()
        || !(2..=18000).contains(&count)
        || !radius.is_finite()
        || radius < 0.5
        || !extra.is_finite()
        || extra < 0.
    {
        return -1;
    }
    let path = unsafe { slice::from_raw_parts(path, count * 14) };
    let margins = unsafe { slice::from_raw_parts_mut(output, count) };
    let mut previous = 0.0_f64;
    for (i, edge) in path.windows(28).step_by(14).enumerate() {
        let motion = edge[..14]
            .iter()
            .zip(&edge[14..])
            .map(|(a, b)| (a - b).abs())
            .sum::<f64>()
            * radius;
        if !motion.is_finite() {
            return -1;
        }
        margins[i] = previous.max(motion) + extra;
        previous = motion;
    }
    margins[count - 1] = previous + extra;
    0
}

/// Inputs are validated, parent-first model descriptors owned by the managed caller.
/// Rule indices enumerate capsule pairs before box pairs, matching the SDK profile.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn axol_check_swept_path(
    tree: *const Joint,
    n: usize,
    shapes: *const Shape,
    ns: usize,
    boxes: *const BoxShape,
    nb: usize,
    rules: *const Rule,
    nc: usize,
    nrules: usize,
    path: *const f64,
    count: usize,
    reserves: *const f64,
    result: *mut Violation,
    cancelled: extern "C" fn() -> i32,
) -> i32 {
    if tree.is_null()
        || path.is_null()
        || reserves.is_null()
        || result.is_null()
        || count == 0
        || count > 18000
        || n == 0
        || n > 4096
        || nrules > 100000
        || nc > nrules
        || ns > 4096
        || nb > 4096
    {
        return -1;
    }
    macro_rules! array {
        ($ptr:expr,$len:expr) => {
            if $len == 0 {
                &[]
            } else if $ptr.is_null() {
                return -1;
            } else {
                unsafe { slice::from_raw_parts($ptr, $len) }
            }
        };
    }
    let shapes = array!(shapes, ns);
    let boxes = array!(boxes, nb);
    let rules = array!(rules, nrules);
    let path = array!(path, count * 14);
    let margins = array!(reserves, count);
    if shapes.iter().any(|s| s.link < 0 || s.link as usize > n)
        || boxes.iter().any(|s| s.link < 0 || s.link as usize > n)
        || rules.iter().enumerate().any(|(i, r)| {
            r.first < 0
                || r.first as usize >= ns
                || r.second < 0
                || r.second as usize >= if i < nc { ns } else { nb }
                || !r.floor.is_finite()
        })
    {
        return -1;
    }
    let mut frames = vec![Frame::default(); n + 1];
    let mut caps = Vec::with_capacity(ns);
    let mut obbs = Vec::with_capacity(nb);
    for (i, q) in path.chunks_exact(14).enumerate() {
        if cancelled() != 0 {
            return 2;
        }
        if !margins[i].is_finite()
            || margins[i] < 0.
            || unsafe { axol_frames(tree, n, q.as_ptr(), 14, frames.as_mut_ptr()) } != 0
        {
            return -1;
        }
        caps.clear();
        obbs.clear();
        for s in shapes {
            let f = frames[s.link as usize];
            let rot = f.orientation();
            caps.push((
                f.position() + rot * Vector3::from(s.a),
                f.position() + rot * Vector3::from(s.b),
                s.radius,
            ));
        }
        for b in boxes {
            let f = frames[b.link as usize];
            let [w, x, y, z] = b.orientation;
            let rot = f.orientation();
            obbs.push((
                f.position() + rot * Vector3::from(b.offset),
                UnitQuaternion::new_normalize(rot.into_inner() * Quaternion::new(w, x, y, z))
                    .conjugate(),
                Vector3::from(b.half),
            ));
        }
        for (j, r) in rules.iter().enumerate() {
            let (a, b, radius) = caps[r.first as usize];
            let required = r.floor + margins[i];
            let distance = if j < nc {
                let (c, d, r2) = caps[r.second as usize];
                axol_capsule_distance(point(a), point(b), radius, point(c), point(d), r2)
            } else {
                let (origin, inv, half) = obbs[r.second as usize];
                let a = inv * (a - origin);
                let b = inv * (b - origin);
                // A separating axis is sufficient to certify this pair above the requested clearance.
                if radius + required >= 0.
                    && (0..3).any(|k| {
                        a[k].min(b[k]) > half[k] + radius + required + 1e-10
                            || a[k].max(b[k]) < -half[k] - radius - required - 1e-10
                    })
                {
                    continue;
                }
                axol_box_distance(
                    point(a),
                    point(b),
                    radius,
                    point(half),
                    0.6180339887498949,
                    18,
                )
            };
            if !distance.is_finite() || distance < required {
                unsafe {
                    *result = Violation {
                        sample: i as i32,
                        rule: j as i32,
                        distance,
                        required,
                    }
                };
                return 1;
            }
        }
    }
    0
}
#[cfg(test)]
mod tests {
    use super::axol_sweep_margins;

    #[test]
    fn clearance_covers_both_edges_and_includes_extra_reserve() {
        let mut q = [0.; 56];
        q[14] = 0.25;
        q[28] = 0.25;
        q[29] = 0.5;
        q[42] = 0.25;
        q[43] = 0.5;
        let mut out = [0.; 4];
        assert_eq!(
            unsafe { axol_sweep_margins(q.as_ptr(), 4, 2.0, 0.005, out.as_mut_ptr()) },
            0
        );
        assert_eq!(out, [0.505, 1.005, 1.005, 0.005]);
    }
}
