//! Pointers borrow the managed session's immutable arrays for exactly one
//! synchronous plan invocation. No pointers or callbacks escape that call.
use crate::{frames::*, swept::*};
use fsik::geometry::Chain;
type Cancel = extern "C" fn() -> i32;
pub struct Scene {
    tree: *const Joint,
    n: usize,
    links: *const [usize; 16],
    limits: *const [[f64; 2]; 14],
    shapes: *const Shape,
    ns: usize,
    boxes: *const BoxShape,
    nb: usize,
    rules: *const Rule,
    nc: usize,
    nr: usize,
    envelopes: *const Hull,
    ne: usize,
    corners: *const [f64; 3],
    nv: usize,
    groups: *const i32,
    surfaces: *const Hull,
    vertices: *const [f64; 3],
    np: usize,
    floor: f64,
    radius: f64,
    reach: f64,
    uncertainty: f64,
    repairs: *const Rule,
    nrc: usize,
    nrr: usize,
    active: i32,
    reserve: f64,
    wrist: *const [f64; 4],
    iterations: i32,
}
#[unsafe(no_mangle)]
pub unsafe extern "C" fn axol_with_task_scene(
    tree: *const Joint,
    n: usize,
    links: *const [usize; 16],
    limits: *const [[f64; 2]; 14],
    shapes: *const Shape,
    ns: usize,
    boxes: *const BoxShape,
    nb: usize,
    rules: *const Rule,
    nc: usize,
    nr: usize,
    envelopes: *const Hull,
    ne: usize,
    corners: *const [f64; 3],
    nv: usize,
    groups: *const i32,
    surfaces: *const Hull,
    nh: usize,
    vertices: *const [f64; 3],
    np: usize,
    floor: f64,
    radius: f64,
    reach: f64,
    uncertainty: f64,
    repairs: *const Rule,
    nrc: usize,
    nrr: usize,
    active: i32,
    reserve: f64,
    wrist: *const [f64; 4],
    iterations: i32,
    run: extern "C" fn(*const Scene),
) -> i32 {
    if nh != 20
        || surfaces.is_null()
        || wrist.is_null()
        || vertices.is_null()
        || links.is_null()
        || limits.is_null()
        || nrr < nrc
    {
        return -1;
    }
    let scene = Scene {
        tree,
        n,
        links,
        limits,
        shapes,
        ns,
        boxes,
        nb,
        rules,
        nc,
        nr,
        envelopes,
        ne,
        corners,
        nv,
        groups,
        surfaces,
        vertices,
        np,
        floor,
        radius,
        reach,
        uncertainty,
        repairs,
        nrc,
        nrr,
        active,
        reserve,
        wrist,
        iterations,
    };
    run(&scene);
    0
}
impl Scene {
    pub(crate) fn clear(&self, a: [f64; 14], b: [f64; 14], cancel: Cancel) -> bool {
        let pair = [a, b];
        let mut part = -1;
        let mut low = 0.;
        unsafe {
            if axol_check_surface_path(
                self.tree,
                self.n,
                self.surfaces,
                20,
                self.vertices,
                self.np,
                pair.as_ptr(),
                2,
                self.floor,
                self.radius,
                &mut part,
                &mut low,
                cancel,
            ) != 0
            {
                return false;
            }
            if axol_task_endpoint(
                self.tree,
                self.n,
                self.links,
                &b,
                self.limits,
                self.shapes,
                self.ns,
                self.boxes,
                self.nb,
                self.rules,
                self.nc,
                self.nr,
                self.envelopes,
                self.ne,
                self.corners,
                self.nv,
                self.groups,
                cancel,
            ) != 0
            {
                return false;
            }
            let mut hit = Violation {
                sample: 0,
                rule: 0,
                distance: 0.,
                required: 0.,
            };
            axol_sdk_edge(
                self.tree,
                self.n,
                self.shapes,
                self.ns,
                self.boxes,
                self.nb,
                self.rules,
                self.nc,
                self.nr,
                &a,
                &b,
                self.reach,
                self.uncertainty,
                &mut hit,
                cancel,
            ) == 0
        }
    }
    pub(crate) fn fit(
        &self,
        side: usize,
        chain: *const Chain,
        seed: [f64; 14],
        goal: &[f64; 7],
        lift: f64,
        cancel: Cancel,
        out: &mut [f64; 7],
    ) -> bool {
        let offset = side * 7;
        let active = self.active & (1 << side) != 0;
        let limits = unsafe { &*self.limits };
        let lower = std::array::from_fn(|i| limits[offset + i][0]);
        let upper = std::array::from_fn(|i| limits[offset + i][1]);
        unsafe {
            axol_scene_wrist(
                chain,
                &seed,
                offset,
                goal,
                &lower,
                &upper,
                self.wrist,
                self.iterations,
                lift,
                self.tree,
                self.n,
                self.surfaces.add(side * 10),
                10,
                self.vertices,
                self.np,
                self.floor,
                self.shapes,
                self.ns,
                self.boxes,
                self.nb,
                self.repairs,
                if active { self.nrc } else { 0 },
                if active { self.nrr } else { 0 },
                self.reserve,
                cancel,
                out,
            ) == 0
        }
    }
}
