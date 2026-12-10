#[repr(C)]
#[derive(Clone, Copy)]
pub struct Point {
    pub(crate) x: f64,
    pub(crate) y: f64,
    pub(crate) z: f64,
}
impl Point {
    fn sub(self, b: Self) -> Self {
        Self {
            x: self.x - b.x,
            y: self.y - b.y,
            z: self.z - b.z,
        }
    }
    fn dot(self, b: Self) -> f64 {
        self.x * b.x + self.y * b.y + self.z * b.z
    }
}
#[unsafe(no_mangle)]
pub extern "C" fn axol_capsule_distance(
    a: Point,
    b: Point,
    r1: f64,
    c: Point,
    d: Point,
    r2: f64,
) -> f64 {
    let u = b.sub(a);
    let v = d.sub(c);
    let r = a.sub(c);
    let aa = u.dot(u);
    let e = v.dot(v);
    let f = v.dot(r);
    let unit = |x: f64| x.clamp(0., 1.);
    let (s, t) = if aa <= 1e-24 && e <= 1e-24 {
        (0., 0.)
    } else if aa <= 1e-24 {
        (0., unit(f / e))
    } else {
        let cc = u.dot(r);
        if e <= 1e-24 {
            (unit(-cc / aa), 0.)
        } else {
            let bb = u.dot(v);
            let denominator = aa * e - bb * bb;
            let s = if denominator > 1e-15 * aa * e {
                unit((bb * f - cc * e) / denominator)
            } else {
                0.
            };
            let t = (bb * s + f) / e;
            if t < 0. {
                (unit(-cc / aa), 0.)
            } else if t > 1. {
                (unit((bb - cc) / aa), 1.)
            } else {
                (s, t)
            }
        }
    };
    let diff = Point {
        x: r.x + s * u.x - t * v.x,
        y: r.y + s * u.y - t * v.y,
        z: r.z + s * u.z - t * v.z,
    };
    diff.dot(diff).sqrt() - r1 - r2
}

#[unsafe(no_mangle)]
pub extern "C" fn axol_box_distance(
    a: Point,
    b: Point,
    radius: f64,
    half: Point,
    golden: f64,
    steps: i32,
) -> f64 {
    let d = b.sub(a);
    let sdf = |t: f64| {
        let x = (a.x + d.x * t).abs() - half.x;
        let y = (a.y + d.y * t).abs() - half.y;
        let z = (a.z + d.z * t).abs() - half.z;
        let outside = Point {
            x: x.max(0.),
            y: y.max(0.),
            z: z.max(0.),
        };
        outside.dot(outside).sqrt() + x.max(y.max(z)).min(0.)
    };
    let (mut lo, mut hi) = (0., 1.);
    for _ in 0..steps {
        let left = hi - golden * (hi - lo);
        let right = lo + golden * (hi - lo);
        if sdf(left) <= sdf(right) {
            hi = right;
        } else {
            lo = left;
        }
    }
    sdf((lo + hi) / 2.).min(sdf(0.).min(sdf(1.))) - radius
}

/// Certify the entire interpolated edge using the same conservative vertex
/// displacement bound as the reference. The callback may reject or cancel.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn axol_surface_edge(
    a: *const f64,
    b: *const f64,
    n: usize,
    ha: f64,
    hb: f64,
    floor: f64,
    radius: f64,
    depth: u32,
    height: extern "C" fn(*const f64) -> f64,
) -> i32 {
    fn check(
        (a, ha): (&[f64], f64),
        (b, hb): (&[f64], f64),
        floor: f64,
        radius: f64,
        depth: u32,
        height: extern "C" fn(*const f64) -> f64,
    ) -> i32 {
        let travel = radius * a.iter().zip(b).map(|(x, y)| (x - y).abs()).sum::<f64>() * 0.5;
        if ha.min(hb) - travel >= floor {
            return 0;
        }
        if depth == 0 {
            return 1;
        }
        let middle: Vec<_> = a.iter().zip(b).map(|(x, y)| (x + y) * 0.5).collect();
        let hm = height(middle.as_ptr());
        if !hm.is_finite() {
            return -1;
        }
        let first = check((a, ha), (&middle, hm), floor, radius, depth - 1, height);
        if first != 0 {
            return first;
        }
        check((&middle, hm), (b, hb), floor, radius, depth - 1, height)
    }
    if a.is_null()
        || b.is_null()
        || n == 0
        || depth > 32
        || radius < 0.
        || ![ha, hb, floor, radius].iter().all(|v| v.is_finite())
    {
        return -1;
    }
    check(
        (unsafe { std::slice::from_raw_parts(a, n) }, ha),
        (unsafe { std::slice::from_raw_parts(b, n) }, hb),
        floor,
        radius,
        depth,
        height,
    )
}

/// Certify groups of successive joint segments using their total variation.
/// Uncertain single segments go through the calibrated swept-edge oracle.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn axol_certify_route(
    rows: *const f64,
    count: usize,
    dof: usize,
    reach: f64,
    error: f64,
    clearance: extern "C" fn(i32) -> f64,
    edge: extern "C" fn(i32) -> i32,
) -> i32 {
    struct Path<'a> {
        rows: &'a [f64],
        dof: usize,
        reach: f64,
        error: f64,
        clearance: extern "C" fn(i32) -> f64,
        edge: extern "C" fn(i32) -> i32,
    }
    impl Path<'_> {
        fn certify(&self, a: usize, b: usize, low: f64, high: f64) -> i32 {
            if !low.is_finite() || !high.is_finite() {
                return -1;
            }
            let begin = a * self.dof;
            let end = b * self.dof;
            let travel = self.rows[begin..end]
                .iter()
                .zip(&self.rows[begin + self.dof..end + self.dof])
                .map(|(x, y)| (x - y).abs())
                .sum::<f64>();
            if low.min(high) > travel * self.reach + self.error + 1e-12 {
                return 0;
            }
            if b == a + 1 {
                return match (self.edge)(a as i32) {
                    1 => 0,
                    0 => b as i32,
                    _ => -1,
                };
            }
            let mid = a + (b - a) / 2;
            let center = (self.clearance)(mid as i32);
            let first = self.certify(a, mid, low, center);
            if first != 0 {
                return first;
            }
            self.certify(mid, b, center, high)
        }
    }
    if rows.is_null()
        || count < 2
        || count > i32::MAX as usize
        || dof == 0
        || !reach.is_finite()
        || reach < 0.
        || !error.is_finite()
        || error < 0.
    {
        return -1;
    }
    let path = Path {
        rows: unsafe { std::slice::from_raw_parts(rows, count * dof) },
        dof,
        reach,
        error,
        clearance,
        edge,
    };
    path.certify(0, count - 1, clearance(0), clearance((count - 1) as i32))
}
