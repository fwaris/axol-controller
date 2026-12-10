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
    pub(crate) floor: f64,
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
    pub(crate) sample: i32,
    pub(crate) rule: i32,
    pub(crate) distance: f64,
    pub(crate) required: f64,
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
        transform_shapes(frames.as_slice(), shapes, boxes, &mut caps, &mut obbs);
        for (j, r) in rules.iter().enumerate() {
            let required = r.floor + margins[i];
            let Some(distance) = separation(&caps, &obbs, r, j < nc, Some(required)) else {
                continue;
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

type WorldCapsule = (Vector3<f64>, Vector3<f64>, f64);
type WorldBox = (Vector3<f64>, UnitQuaternion<f64>, Vector3<f64>);

fn transform_shapes(
    frames: &[Frame],
    shapes: &[Shape],
    boxes: &[BoxShape],
    caps: &mut Vec<WorldCapsule>,
    obbs: &mut Vec<WorldBox>,
) {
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
}

fn separation(
    caps: &[WorldCapsule],
    obbs: &[WorldBox],
    r: &Rule,
    capsule_pair: bool,
    cutoff: Option<f64>,
) -> Option<f64> {
    let (a, b, radius) = caps[r.first as usize];
    Some(if capsule_pair {
        let (c, d, r2) = caps[r.second as usize];
        axol_capsule_distance(point(a), point(b), radius, point(c), point(d), r2)
    } else {
        let (origin, inv, half) = obbs[r.second as usize];
        let a = inv * (a - origin);
        let b = inv * (b - origin);
        // A separating axis is sufficient to certify this pair above the requested clearance.
        if cutoff.is_some_and(|required| {
            radius + required >= 0.
                && (0..3).any(|k| {
                    a[k].min(b[k]) > half[k] + radius + required + 1e-10
                        || a[k].max(b[k]) < -half[k] - radius - required - 1e-10
                })
        }) {
            return None;
        }
        axol_box_distance(
            point(a),
            point(b),
            radius,
            point(half),
            0.6180339887498949,
            18,
        )
    })
}

/// Exact distances in imported rule order, including pairs outside the current contact margin.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn axol_pair_distances(
    frames: *const Frame,
    n: usize,
    shapes: *const Shape,
    ns: usize,
    boxes: *const BoxShape,
    nb: usize,
    rules: *const Rule,
    nc: usize,
    nr: usize,
    out: *mut f64,
) -> i32 {
    if nc > nr || n > 4096 || ns > 4096 || nb > 4096 || nr > 100000 {
        return -1;
    }
    if nr == 0 {
        return 0;
    }
    if frames.is_null()
        || shapes.is_null()
        || rules.is_null()
        || out.is_null()
        || (nb > 0 && boxes.is_null())
    {
        return -1;
    }
    let f = unsafe { slice::from_raw_parts(frames, n) };
    let shapes = unsafe { slice::from_raw_parts(shapes, ns) };
    let boxes = if nb == 0 {
        &[]
    } else {
        unsafe { slice::from_raw_parts(boxes, nb) }
    };
    let rules = unsafe { slice::from_raw_parts(rules, nr) };
    let output = unsafe { slice::from_raw_parts_mut(out, nr) };
    if shapes.iter().any(|s| s.link as usize >= n) || boxes.iter().any(|b| b.link as usize >= n) {
        return -1;
    }
    let mut caps = Vec::with_capacity(ns);
    let mut obbs = Vec::with_capacity(nb);
    transform_shapes(f, shapes, boxes, &mut caps, &mut obbs);
    for (j, r) in rules.iter().enumerate() {
        if r.first as usize >= ns || r.second as usize >= (if j < nc { ns } else { nb }) {
            return -1;
        }
        let Some(d) = separation(&caps, &obbs, r, j < nc, None) else {
            return -1;
        };
        if !d.is_finite() {
            return -1;
        }
        output[j] = d;
    }
    0
}

#[derive(Clone, Copy)]
struct Clearance {
    rule: usize,
    margin: f64,
}

// Same endpoint, midpoint, depth and tie order as the SDK calibrated edge checker.
fn certify_transition(
    a: &[f64; 14],
    first: Clearance,
    b: &[f64; 14],
    last: Clearance,
    depth: usize,
    reach: f64,
    uncertainty: f64,
    report: &mut impl FnMut(&[f64; 14]) -> Result<Clearance, i32>,
    cancelled: extern "C" fn() -> i32,
) -> Result<Option<Clearance>, i32> {
    if cancelled() != 0 {
        return Err(2);
    }
    let closest = if first.margin < last.margin {
        first
    } else {
        last
    };
    if closest.margin < 0. {
        return Ok(Some(closest));
    }
    let travel = reach * a.iter().zip(b).map(|(x, y)| (x - y).abs()).sum::<f64>();
    if closest.margin >= travel + uncertainty {
        return Ok(None);
    }
    if depth == 20 {
        return Err(3);
    }
    let mid = std::array::from_fn(|i| (a[i] + b[i]) * 0.5);
    let at_mid = report(&mid)?;
    match certify_transition(
        a,
        first,
        &mid,
        at_mid,
        depth + 1,
        reach,
        uncertainty,
        report,
        cancelled,
    )? {
        Some(hit) => Ok(Some(hit)),
        None => certify_transition(
            &mid,
            at_mid,
            b,
            last,
            depth + 1,
            reach,
            uncertainty,
            report,
            cancelled,
        ),
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn axol_sdk_edge(
    tree: *const Joint,
    n: usize,
    shapes: *const Shape,
    ns: usize,
    boxes: *const BoxShape,
    nb: usize,
    rules: *const Rule,
    nc: usize,
    nr: usize,
    a: *const [f64; 14],
    b: *const [f64; 14],
    reach: f64,
    uncertainty: f64,
    out: *mut Violation,
    cancelled: extern "C" fn() -> i32,
) -> i32 {
    if tree.is_null()
        || !(1..=4096).contains(&n)
        || a.is_null()
        || b.is_null()
        || rules.is_null()
        || !(1..=100000).contains(&nr)
        || out.is_null()
        || !reach.is_finite()
        || reach < 0.
        || !uncertainty.is_finite()
        || uncertainty < 0.
    {
        return -1;
    }
    let (a, b) = unsafe { (&*a, &*b) };
    let mut frames = vec![Frame::default(); n + 1];
    let mut distances = vec![0.; nr];
    let floors = unsafe { slice::from_raw_parts(rules, nr) };
    let mut report = |q: &[f64; 14]| -> Result<Clearance, i32> {
        if cancelled() != 0 {
            return Err(2);
        }
        if unsafe { axol_frames(tree, n, q.as_ptr(), 14, frames.as_mut_ptr()) } != 0
            || unsafe {
                axol_pair_distances(
                    frames.as_ptr(),
                    n + 1,
                    shapes,
                    ns,
                    boxes,
                    nb,
                    rules,
                    nc,
                    nr,
                    distances.as_mut_ptr(),
                )
            } != 0
        {
            return Err(-1);
        }
        let mut best = Clearance {
            rule: 0,
            margin: f64::INFINITY,
        };
        for (i, (d, r)) in distances.iter().zip(floors).enumerate() {
            let margin = d - r.floor;
            if !margin.is_finite() {
                return Err(-1);
            }
            if margin < best.margin {
                best = Clearance { rule: i, margin };
            }
        }
        Ok(best)
    };
    let outcome = (|| {
        certify_transition(
            a,
            report(a)?,
            b,
            report(b)?,
            0,
            reach,
            uncertainty,
            &mut report,
            cancelled,
        )
    })();
    match outcome {
        Ok(None) => 0,
        Ok(Some(hit)) => {
            unsafe {
                *out = Violation {
                    sample: 0,
                    rule: hit.rule as i32,
                    distance: hit.margin,
                    required: 0.,
                }
            };
            1
        }
        Err(code) => code,
    }
}
