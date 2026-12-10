use nalgebra::{Quaternion, UnitQuaternion, Vector3};
use std::slice;

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct Frame {
    x: f64,
    y: f64,
    z: f64,
    w: f64,
    i: f64,
    j: f64,
    k: f64,
}
impl Frame {
    pub(crate) fn orientation(self) -> UnitQuaternion<f64> {
        UnitQuaternion::new_unchecked(Quaternion::new(self.w, self.i, self.j, self.k))
    }
    pub(crate) fn position(self) -> Vector3<f64> {
        Vector3::new(self.x, self.y, self.z)
    }
}
#[repr(C)]
pub struct Joint {
    parent: i32,
    slot: i32,
    origin: Frame,
    ax: f64,
    ay: f64,
    az: f64,
}
/// Emit root and all child frames in the validated parent-first model order.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn axol_frames(
    joints: *const Joint,
    n: usize,
    angles: *const f64,
    dof: usize,
    output: *mut Frame,
) -> i32 {
    if joints.is_null() || angles.is_null() || output.is_null() {
        return -1;
    }
    let joints = unsafe { slice::from_raw_parts(joints, n) };
    let angles = unsafe { slice::from_raw_parts(angles, dof) };
    let frames = unsafe { slice::from_raw_parts_mut(output, n + 1) };
    if angles.iter().any(|x| !x.is_finite()) {
        return -1;
    }
    frames[0] = Frame {
        x: 0.,
        y: 0.,
        z: 0.,
        w: 1.,
        i: 0.,
        j: 0.,
        k: 0.,
    };
    for (index, joint) in joints.iter().enumerate() {
        if joint.parent < 0 || joint.parent as usize > index {
            return -1;
        }
        let parent = frames[joint.parent as usize];
        let p = parent.position() + parent.orientation() * joint.origin.position();
        let mut q = parent.orientation() * joint.origin.orientation();
        if joint.slot >= 0 {
            let Some(angle) = angles.get(joint.slot as usize) else {
                return -1;
            };
            let (s, c) = (angle / 2.).sin_cos();
            q *= UnitQuaternion::new_unchecked(Quaternion::new(
                c,
                s * joint.ax,
                s * joint.ay,
                s * joint.az,
            ));
        }
        let r = q.quaternion();
        frames[index + 1] = Frame {
            x: p.x,
            y: p.y,
            z: p.z,
            w: r.w,
            i: r.i,
            j: r.j,
            k: r.k,
        };
    }
    0
}

// Evaluate the complete local hull in the supplied link frame. The height-only
// caller needs just one projection per vertex; bounds callers request all axes.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn axol_vertex_bounds(
    frame: Frame,
    points: *const [f64; 3],
    count: usize,
    height_only: i32,
    bounds: *mut [f64; 6],
) -> i32 {
    if points.is_null() || bounds.is_null() || count == 0 {
        return -1;
    }
    let translation = frame.position();
    let orientation = frame.orientation();
    if !translation
        .iter()
        .chain(orientation.coords.iter())
        .all(|v| v.is_finite())
        || (orientation.norm_squared() - 1.).abs() > 1e-8
    {
        return -1;
    }
    let matrix = orientation.to_rotation_matrix();
    let rotation = matrix.matrix();
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    let start = if height_only != 0 { 2 } else { 0 };
    for p in unsafe { slice::from_raw_parts(points, count) } {
        for axis in start..3 {
            let value = translation[axis]
                + (rotation[(axis, 0)] * p[0]
                    + rotation[(axis, 1)] * p[1]
                    + rotation[(axis, 2)] * p[2]);
            if !value.is_finite() {
                return -1;
            }
            lo[axis] = lo[axis].min(value);
            hi[axis] = hi[axis].max(value);
        }
    }
    if height_only != 0 {
        lo[..2].fill(0.);
        hi[..2].fill(0.);
    }
    unsafe { *bounds = [lo[0], lo[1], lo[2], hi[0], hi[1], hi[2]] };
    0
}

#[repr(C)]
pub struct Hull {
    frame: usize,
    offset: usize,
    count: usize,
}

fn certify_height(
    a: &[f64; 14],
    ha: f64,
    b: &[f64; 14],
    hb: f64,
    floor: f64,
    radius: f64,
    depth: u32,
    sample: &mut impl FnMut(&[f64; 14]) -> Result<f64, i32>,
) -> Result<(), i32> {
    let travel = radius * a.iter().zip(b).map(|(x, y)| (x - y).abs()).sum::<f64>() * 0.5;
    if ha.min(hb) - travel >= floor {
        return Ok(());
    }
    if depth == 0 {
        return Err(3);
    }
    let mid = std::array::from_fn(|i| (a[i] + b[i]) * 0.5);
    let hm = sample(&mid)?;
    certify_height(a, ha, &mid, hm, floor, radius, depth - 1, sample)?;
    certify_height(&mid, hm, b, hb, floor, radius, depth - 1, sample)
}

/// Certify the entire interpolated path against every imported moving hull.
/// The first lowest part in profile order is retained on ties.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn axol_check_surface_path(
    tree: *const Joint,
    n: usize,
    hulls: *const Hull,
    nh: usize,
    vertices: *const [f64; 3],
    nv: usize,
    path: *const [f64; 14],
    count: usize,
    floor: f64,
    radius: f64,
    limiting: *mut i32,
    low: *mut f64,
    cancelled: extern "C" fn() -> i32,
) -> i32 {
    if tree.is_null()
        || hulls.is_null()
        || vertices.is_null()
        || path.is_null()
        || limiting.is_null()
        || low.is_null()
        || !(1..=4096).contains(&n)
        || !(1..=4096).contains(&nh)
        || nv == 0
        || count == 0
        || !floor.is_finite()
        || !radius.is_finite()
        || radius < 0.
    {
        return -1;
    }
    let hulls = unsafe { slice::from_raw_parts(hulls, nh) };
    let points = unsafe { slice::from_raw_parts(vertices, nv) };
    if hulls
        .iter()
        .any(|h| h.frame > n || h.count == 0 || h.offset > nv || h.count > nv - h.offset)
    {
        return -1;
    }
    let rows = unsafe { slice::from_raw_parts(path, count) };
    let mut frames = vec![Frame::default(); n + 1];
    let mut sample = |q: &[f64; 14]| -> Result<f64, i32> {
        if cancelled() != 0 {
            return Err(2);
        }
        if unsafe { axol_frames(tree, n, q.as_ptr(), 14, frames.as_mut_ptr()) } != 0 {
            return Err(-1);
        }
        let mut minimum = f64::INFINITY;
        let mut part = 0;
        for (i, h) in hulls.iter().enumerate() {
            let mut bounds = [0.; 6];
            if unsafe {
                axol_vertex_bounds(
                    frames[h.frame],
                    points[h.offset..].as_ptr(),
                    h.count,
                    1,
                    &mut bounds,
                )
            } != 0
            {
                return Err(-1);
            }
            if bounds[2] < minimum {
                minimum = bounds[2];
                part = i;
            }
        }
        if minimum < floor - 1e-9 {
            unsafe {
                *limiting = part as i32;
                *low = minimum
            };
            return Err(1);
        }
        Ok(minimum)
    };
    let result = (|| {
        let mut prev = sample(&rows[0])?;
        for pair in rows.windows(2) {
            let next = sample(&pair[1])?;
            certify_height(
                &pair[0],
                prev,
                &pair[1],
                next,
                floor,
                radius,
                16,
                &mut sample,
            )?;
            prev = next;
        }
        Ok(())
    })();
    result.err().unwrap_or(0)
}

#[cfg(test)]
mod surface_tests {
    use super::*;

    extern "C" fn active() -> i32 {
        0
    }
    extern "C" fn cancelled() -> i32 {
        1
    }

    #[test]
    fn solved_scene_reports_sweep_table_and_cancellation() {
        let mount = |x| Joint {
            parent: 0,
            slot: -1,
            origin: Frame {
                x,
                w: 1.,
                ..Default::default()
            },
            ax: 0.,
            ay: 0.,
            az: 1.,
        };
        let tree = [mount(0.), mount(0.2)];
        let links = std::array::from_fn(|i| if i < 8 { 1 } else { 2 });
        let mut rows = [[0.; 14]; 2];
        // The neighbouring change adds 150 mm to the required 100 mm spacing.
        rows[1][0] = 0.15;
        let table = [-0.05, 0.05, -0.05, 0.05, 0.];
        let mut sample = usize::MAX;
        let mut detail = [0.; 2];
        let mut check = |radius, has_table, cancel| unsafe {
            axol_task_arm_scene(
                tree.as_ptr(),
                2,
                &links,
                rows.as_ptr(),
                2,
                radius,
                0.,
                &table,
                has_table,
                cancel,
                &mut sample,
                &mut detail,
            )
        };
        assert_eq!(check(0., 0, active as extern "C" fn() -> i32), 0);
        assert_eq!(check(0., 0, cancelled), 3);
        assert_eq!(check(0., 1, active), 2);
        assert_eq!(check(1., 0, active), 1);
        assert_eq!(sample, 0);
        assert!((detail[0] - 0.2).abs() < 1e-12 && (detail[1] - 0.25).abs() < 1e-12);
    }

    #[test]
    fn rejects_a_wrist_that_crosses_the_floor_between_clear_endpoints() {
        let identity = Frame {
            w: 1.,
            ..Default::default()
        };
        let joint = Joint {
            parent: 0,
            slot: 0,
            origin: identity,
            ax: 0.,
            ay: 1.,
            az: 0.,
        };
        let hull = Hull {
            frame: 1,
            offset: 0,
            count: 1,
        };
        // A point below the rotation axis is horizontal at both endpoints.
        let vertex = [[0., 0., -1.]];
        let mut path = [[0.; 14]; 2];
        path[0][0] = -std::f64::consts::FRAC_PI_2;
        path[1][0] = std::f64::consts::FRAC_PI_2;
        let (mut index, mut lowest) = (-1, f64::NAN);
        let mut check = |cancel: extern "C" fn() -> i32| unsafe {
            axol_check_surface_path(
                &joint,
                1,
                &hull,
                1,
                vertex.as_ptr(),
                1,
                path.as_ptr(),
                2,
                -0.1,
                1.,
                &mut index,
                &mut lowest,
                cancel,
            )
        };
        assert_eq!(check(cancelled), 2);
        assert_eq!(check(active), 1);
        assert_eq!(index, 0);
        assert!((lowest + 1.).abs() < 1e-12);
    }
}

/// Check the solved trajectory in one pass. Indices select eight mounted links per arm.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn axol_task_arm_scene(
    tree: *const Joint,
    n: usize,
    links: *const [usize; 16],
    rows: *const [f64; 14],
    count: usize,
    radius: f64,
    extra: f64,
    table: *const [f64; 5],
    has_table: i32,
    cancelled: extern "C" fn() -> i32,
    sample: *mut usize,
    detail: *mut [f64; 2],
) -> i32 {
    use crate::collision::{Point, axol_capsule_distance};
    if tree.is_null()
        || links.is_null()
        || rows.is_null()
        || !(1..=18000).contains(&count)
        || !(1..=4096).contains(&n)
        || table.is_null()
        || sample.is_null()
        || detail.is_null()
    {
        return -1;
    }
    let (links, rows, table) = unsafe { (&*links, slice::from_raw_parts(rows, count), &*table) };
    if links.iter().any(|&i| i > n)
        || radius < 0.
        || extra < 0.
        || !radius.is_finite()
        || !extra.is_finite()
        || (has_table != 0 && table.iter().any(|v| !v.is_finite()))
    {
        return -1;
    }
    let mut frames = vec![Frame::default(); n + 1];
    let mut previous = 0.0_f64;
    for (i, q) in rows.iter().enumerate() {
        if cancelled() != 0 {
            return 3;
        }
        if unsafe { axol_frames(tree, n, q.as_ptr(), 14, frames.as_mut_ptr()) } != 0 {
            return -1;
        }
        let next = rows.get(i + 1).map_or(0., |r| {
            radius * q.iter().zip(r).map(|(a, b)| (a - b).abs()).sum::<f64>()
        });
        let required = 0.1 + extra + previous.max(next);
        previous = next;
        let mut arms = [[Vector3::zeros(); 9]; 2];
        for (arm, indices) in arms.iter_mut().zip(links.chunks_exact(8)) {
            for (p, &index) in arm.iter_mut().zip(indices) {
                *p = frames[index].position();
            }
            let gripper = frames[indices[7]];
            arm[8] = gripper.position() + gripper.orientation() * Vector3::new(0., 0., -0.145);
        }
        let point = |p: Vector3<f64>| Point {
            x: p.x,
            y: p.y,
            z: p.z,
        };
        for a in arms[0].windows(2) {
            for b in arms[1].windows(2) {
                let d = axol_capsule_distance(
                    point(a[0]),
                    point(a[1]),
                    0.,
                    point(b[0]),
                    point(b[1]),
                    0.,
                );
                if !d.is_finite() || d < required {
                    unsafe {
                        *sample = i;
                        *detail = [d, required];
                    }
                    return 1;
                }
            }
        }
        if has_table != 0 {
            let [near, far, right, left, height] = *table;
            for arm in &arms {
                for segment in arm.windows(2) {
                    for k in 0..12 {
                        let p = segment[0] + (segment[1] - segment[0]) * (k as f64) / 11.;
                        if p.x >= near - 0.035
                            && p.x <= far + 0.035
                            && p.y >= right - 0.035
                            && p.y <= left + 0.035
                            && p.z <= height + 0.035
                        {
                            unsafe {
                                *sample = i;
                            }
                            return 2;
                        }
                    }
                }
            }
        }
    }
    0
}

/// Keep the full robot FK and moving hulls next to the finite-difference solver.
/// A configured repair rule supplies its additional pair gap independently.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn axol_scene_wrist(
    chain: *const fsik::geometry::Chain,
    state: *const [f64; 14],
    offset: usize,
    goal: *const [f64; 7],
    lower: *const [f64; 7],
    upper: *const [f64; 7],
    settings: *const [f64; 4],
    iterations: i32,
    max_lift: f64,
    tree: *const Joint,
    n: usize,
    hulls: *const Hull,
    nh: usize,
    vertices: *const [f64; 3],
    nv: usize,
    floor: f64,
    shapes: *const crate::swept::Shape,
    ns: usize,
    boxes: *const crate::swept::BoxShape,
    nb: usize,
    rules: *const crate::swept::Rule,
    nc: usize,
    nr: usize,
    reserve: f64,
    cancel: extern "C" fn() -> i32,
    out: *mut [f64; 7],
) -> i32 {
    if state.is_null()
        || tree.is_null()
        || hulls.is_null()
        || vertices.is_null()
        || !matches!(offset, 0 | 7)
        || !(1..=4096).contains(&n)
        || nr > 100000
        || nc > nr
        || !reserve.is_finite()
        || (nr > 0 && rules.is_null())
        || nh != 10
        || !floor.is_finite()
    {
        return -1;
    }
    let (state, hulls, vertices) = unsafe {
        (
            &*state,
            slice::from_raw_parts(hulls, nh),
            slice::from_raw_parts(vertices, nv),
        )
    };
    if hulls
        .iter()
        .any(|h| h.frame > n || h.count == 0 || h.offset > nv || h.count > nv - h.offset)
    {
        return -1;
    }
    let initial: [f64; 7] = std::array::from_fn(|i| state[offset + i]);
    let workspace = std::cell::RefCell::new(vec![Frame::default(); n + 1]);
    let mut distances = vec![0.; nr];
    let measure = |arm: *const f64, output: *mut f64| {
        if cancel() != 0 {
            return 2;
        }
        let mut q = *state;
        q[offset..offset + 7].copy_from_slice(unsafe { slice::from_raw_parts(arm, 7) });
        let mut frames = workspace.borrow_mut();
        if unsafe { axol_frames(tree, n, q.as_ptr(), 14, frames.as_mut_ptr()) } != 0 {
            return -1;
        }
        let mut low = f64::INFINITY;
        for h in hulls {
            let mut bounds = [0.; 6];
            if unsafe {
                axol_vertex_bounds(
                    frames[h.frame],
                    vertices[h.offset..].as_ptr(),
                    h.count,
                    1,
                    &mut bounds,
                )
            } != 0
            {
                return -1;
            }
            low = low.min(bounds[2]);
        }
        let mut distance = 1.;
        if nr > 0 {
            if unsafe {
                crate::swept::axol_pair_distances(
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
                return -1;
            }
            distance = distances
                .iter()
                .zip(unsafe { slice::from_raw_parts(rules, nr) })
                .map(|(d, rule)| d - rule.floor - reserve)
                .fold(f64::INFINITY, f64::min);
        }
        unsafe {
            *output = low - floor;
            *output.add(1) = distance;
        }
        0
    };
    unsafe {
        crate::wrist::fit(
            chain, &initial, goal, lower, upper, settings, iterations, max_lift, measure, out,
        )
    }
}

/// Endpoint guards used after certification of the complete floor sweep.
/// The descriptor includes all controller envelope boxes, including fixed links.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn axol_task_endpoint(
    tree: *const Joint,
    n: usize,
    links: *const [usize; 16],
    q: *const [f64; 14],
    limits: *const [[f64; 2]; 14],
    shapes: *const crate::swept::Shape,
    ns: usize,
    boxes: *const crate::swept::BoxShape,
    nb: usize,
    rules: *const crate::swept::Rule,
    nc: usize,
    nr: usize,
    hulls: *const Hull,
    nh: usize,
    points: *const [f64; 3],
    nv: usize,
    groups: *const i32,
    cancel: extern "C" fn() -> i32,
) -> i32 {
    if tree.is_null()
        || links.is_null()
        || q.is_null()
        || limits.is_null()
        || hulls.is_null()
        || points.is_null()
        || groups.is_null()
        || !(1..=4096).contains(&n)
        || !(1..=4096).contains(&nh)
        || nr > 100000
        || (nr > 0 && rules.is_null())
    {
        return -1;
    }
    let (angles, limits) = unsafe { (&*q, &*limits) };
    if angles
        .iter()
        .zip(limits)
        .any(|(v, [lo, hi])| !v.is_finite() || v < lo || v > hi)
    {
        return 1;
    }
    let mut frames = vec![Frame::default(); n + 1];
    if unsafe { axol_frames(tree, n, angles.as_ptr(), 14, frames.as_mut_ptr()) } != 0 {
        return -1;
    }
    let mut distances = vec![0.; nr];
    if unsafe {
        crate::swept::axol_pair_distances(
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
        return -1;
    }
    if nr > 0
        && distances
            .iter()
            .zip(unsafe { slice::from_raw_parts(rules, nr) })
            .any(|(v, r)| *v < r.floor)
    {
        return 1;
    }
    let mut detail = [0.; 2];
    let mut sample = 0;
    let cross = unsafe {
        axol_task_arm_scene(
            tree,
            n,
            links,
            q,
            1,
            0.,
            0.,
            &[0.; 5],
            0,
            cancel,
            &mut sample,
            &mut detail,
        )
    };
    if cross != 0 {
        return cross;
    }
    let hulls = unsafe { slice::from_raw_parts(hulls, nh) };
    let groups = unsafe { slice::from_raw_parts(groups, nh) };
    let mut bounds = vec![[0.; 6]; nh];
    for (h, out) in hulls.iter().zip(bounds.iter_mut()) {
        if h.frame > n || h.count == 0 || h.offset > nv || h.count > nv - h.offset {
            return -1;
        }
        if unsafe { axol_vertex_bounds(frames[h.frame], points.add(h.offset), h.count, 0, out) }
            != 0
        {
            return -1;
        }
    }
    // Sign identifies the arm, magnitude two identifies its open gripper.
    for (a, &side) in bounds.iter().zip(groups) {
        if side.abs() != 2 {
            continue;
        }
        for (b, &other) in bounds.iter().zip(groups) {
            if side * other < 0
                && (0..3).all(|i| a[3 + i] + 0.005 >= b[i] && b[3 + i] + 0.005 >= a[i])
            {
                return 1;
            }
        }
    }
    0
}
