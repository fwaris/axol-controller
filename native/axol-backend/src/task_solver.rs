//! Ordered observation-relative Cosmos planning. The geometry adapter supplies
//! a certified edge and wrist fit for the exact session scene.
use crate::ik::{axol_ik_forward, axol_ik_solve, next_lift, posture_pair};
use fsik::geometry::Chain;
use std::{
    ffi::{CStr, c_char},
    ptr,
    time::Instant,
};
type Row = [f64; 16];
type Pose = [f64; 7];
type Arm = [f64; 9]; // seven joints, position residual (mm), orientation residual (degrees)
type Pair = [Arm; 2];
type Check = extern "C" fn(*const f64, *const f64, *mut *const c_char) -> i32;
type Fit = extern "C" fn(i32, *const f64, *const f64, *mut f64) -> i32;
type Cancel = extern "C" fn() -> i32;

struct Planner<'a> {
    chains: [*const Chain; 2],
    settings: &'a [f64; 4],
    iterations: i32,
    lower: &'a [f64; 14],
    upper: &'a [f64; 14],
    scene: bool,
    native: Option<&'a crate::task_scene::Scene>,
    short: bool,
    step: f64,
    lift: f64,
    budget: f64,
    start: Instant,
    check: Check,
    fit: Fit,
    cancel: Cancel,
}
fn joints(row: &Row) -> [f64; 14] {
    std::array::from_fn(|i| row[i + i / 7])
}
fn pose(row: &Row, side: usize) -> Pose {
    std::array::from_fn(|i| row[side * 8 + i])
}
fn distance(a: &Pose, b: &Pose) -> f64 {
    a[..3]
        .iter()
        .zip(b)
        .map(|(x, y)| (x - y).powi(2))
        .sum::<f64>()
        .sqrt()
}
fn rotation(a: &Pose, b: &Pose) -> f64 {
    2. * a[3..]
        .iter()
        .zip(&b[3..])
        .map(|(x, y)| x * y)
        .sum::<f64>()
        .abs()
        .min(1.)
        .acos()
}
fn joint_row(pair: &Pair, target: &Row) -> Row {
    std::array::from_fn(|i| {
        if i % 8 == 7 {
            target[i]
        } else {
            pair[i / 8][i % 8]
        }
    })
}
fn packed(pair: &Pair, target: &Row) -> [f64; 20] {
    let mut row = [0.; 20];
    row[..16].copy_from_slice(&joint_row(pair, target));
    row[16..18].copy_from_slice(&pair[0][7..]);
    row[18..].copy_from_slice(&pair[1][7..]);
    row
}
fn mix(a: &Pose, b: &Pose, f: f64) -> Pose {
    let sign = if a[3..].iter().zip(&b[3..]).map(|(x, y)| x * y).sum::<f64>() < 0. {
        -1.
    } else {
        1.
    };
    let mut mixed: Pose = std::array::from_fn(|i| {
        if i < 3 {
            a[i] + f * (b[i] - a[i])
        } else {
            (1. - f) * a[i] + f * sign * b[i]
        }
    });
    let norm = mixed[3..].iter().map(|x| x * x).sum::<f64>().sqrt();
    mixed[3..].iter_mut().for_each(|q| *q /= norm);
    mixed
}
impl Planner<'_> {
    fn clear(&self, seed: &Row, row: &Row) -> bool {
        match self.native {
            Some(scene) => scene.clear(joints(seed), joints(row), self.cancel),
            None => self.describe_edge(seed, row).is_ok(),
        }
    }
    fn edge(&self, seed: &Row, row: &Row) -> Result<(), String> {
        if self.native.is_none() {
            return self.describe_edge(seed, row);
        }
        if self.clear(seed, row) {
            return Ok(());
        }
        // Re-evaluate only to describe the limiting geometry; a native rejection
        // remains a rejection even if the diagnostic implementation rounds differently.
        self.describe_edge(seed, row)
            .and(Err("Native task transition could not be certified".into()))
    }
    fn describe_edge(&self, seed: &Row, row: &Row) -> Result<(), String> {
        if !self.scene {
            return Ok(());
        }
        let mut msg = ptr::null();
        match (self.check)(seed.as_ptr(), row.as_ptr(), &mut msg) {
            1 => Ok(()),
            0 if !msg.is_null() => Err(unsafe { CStr::from_ptr(msg) }
                .to_string_lossy()
                .into_owned()),
            _ => Err("Task scene evaluation interrupted".into()),
        }
    }
    fn forward(&self, side: usize, angles: &[f64]) -> Result<Pose, String> {
        let mut p = [0.; 7];
        if unsafe { axol_ik_forward(self.chains[side], angles.as_ptr(), 7, &mut p) } == 0 {
            Ok(p)
        } else {
            Err("Invalid task FK".into())
        }
    }
    fn solve(&self, side: usize, seed: &Row, target: &Row) -> Result<Arm, String> {
        let name = ["left", "right"][side];
        let goal = pose(target, side);
        let mut s = [0.; 10];
        let code = unsafe {
            axol_ik_solve(
                self.chains[side],
                seed[side * 8..].as_ptr(),
                7,
                goal.as_ptr(),
                self.settings.as_ptr(),
                self.iterations,
                0,
                0.,
                s.as_mut_ptr(),
            )
        };
        if code == 1 {
            return Err(format!(
                "{name} IK residual {:.3} mm, {:.3} deg",
                s[7] * 1000.,
                s[8].to_degrees()
            ));
        }
        if code != 0 {
            return Err(format!("{name} IK invalid input"));
        }
        let actual = self.forward(side, &s)?;
        let mm = distance(&actual, &goal) * 1000.;
        let deg = rotation(&actual, &goal).to_degrees();
        if !mm.is_finite() || !deg.is_finite() || mm > 1. || deg > 5. {
            return Err(format!("{name} FK residual {mm:.3} mm, {deg:.3} deg"));
        }
        let mut result = [0.; 9];
        result[..7].copy_from_slice(&s[..7]);
        result[7..].copy_from_slice(&[mm, deg]);
        Ok(result)
    }
    fn select(&self, seed: &Row, target: &Row, pair: Pair) -> Result<Pair, String> {
        let Err(why) = self.edge(seed, &joint_row(&pair, target)) else {
            return Ok(pair);
        };
        let mut out = [[0.; 9]; 2];
        let goals = std::array::from_fn(|i| target[i + i / 7]);
        let status = unsafe {
            posture_pair(
                self.chains[0],
                self.chains[1],
                &joints(seed),
                &goals,
                &pair,
                self.lower,
                self.upper,
                self.settings,
                self.iterations,
                |p| i32::from(self.clear(seed, &joint_row(&*p.cast::<Pair>(), target))),
                self.cancel,
                &mut out,
            )
        };
        if status == 0 { Ok(out) } else { Err(why) }
    }
    fn wrist(&self, side: usize, seed: &Row, goal: &Pose, requested: &Pose) -> Option<(Arm, Pose)> {
        let mut arm = [0.; 9];
        if let Some(scene) = self.native {
            let mut q = [0.; 7];
            if !scene.fit(
                side,
                self.chains[side],
                joints(seed),
                goal,
                self.lift,
                self.cancel,
                &mut q,
            ) {
                return None;
            }
            arm[..7].copy_from_slice(&q);
        } else if (self.fit)(side as i32, seed.as_ptr(), goal.as_ptr(), arm.as_mut_ptr()) != 1 {
            return None;
        }
        let actual = self.forward(side, &arm).ok()?;
        arm[7] = distance(&actual, requested) * 1000.;
        arm[8] = rotation(&actual, requested).to_degrees();
        Some((arm, actual))
    }
    fn lift_candidate(
        &self,
        side: usize,
        seed: &Row,
        target: &Row,
        cursor: &mut i32,
    ) -> Option<Arm> {
        let mut out = [0.; 9];
        let begin = pose(seed, side);
        let goal = pose(target, side);
        let level_count = (self.lift / self.step).round() as i32 + 1;
        let status = unsafe {
            next_lift(
                self.chains[side],
                &begin,
                &goal,
                self.settings,
                self.iterations,
                self.lower[side * 7 + 2],
                self.upper[side * 7 + 2],
                self.step,
                level_count,
                cursor,
                self.budget - self.start.elapsed().as_secs_f64(),
                |q| {
                    let mut row = *seed;
                    row[side * 8..side * 8 + 7].copy_from_slice(std::slice::from_raw_parts(q, 7));
                    row[side * 8 + 7] = target[side * 8 + 7];
                    i32::from(self.clear(seed, &row))
                },
                self.cancel,
                &mut out,
            )
        };
        (status == 0).then_some(out)
    }
    fn corrected(&self, index: usize, seed: &Row, target: &Row) -> Result<Pair, String> {
        let exact = self
            .solve(0, seed, target)
            .and_then(|l| self.solve(1, seed, target).map(|r| [l, r]));
        let solved = if self.short && self.scene {
            if let Ok(p) = &exact
                && self.clear(seed, &joint_row(p, target))
            {
                return Ok(*p);
            }
            let fits = [0, 1].map(|side| {
                let goal = pose(target, side);
                self.wrist(side, seed, &goal, &goal).map(|(a, _)| a)
            });
            if let [Some(l), Some(r)] = fits
                && self.clear(seed, &joint_row(&[l, r], target))
            {
                return Ok([l, r]);
            }
            if index > 0 {
                return Err("Next row needs a new clearance-aware approach".into());
            }
            exact.and_then(|p| self.select(seed, target, p))
        } else {
            exact.and_then(|p| self.select(seed, target, p))
        };
        let Err(original) = solved else {
            return solved;
        };
        if !self.scene {
            return Err(original);
        }
        let (mut li, mut ri) = (0, 0);
        let mut right = Vec::new();
        let mut exhausted = false;
        while let Some(l) = self.lift_candidate(0, seed, target, &mut li) {
            for &r in &right {
                if self.clear(seed, &joint_row(&[l, r], target)) {
                    return Ok([l, r]);
                }
            }
            if !exhausted {
                while let Some(r) = self.lift_candidate(1, seed, target, &mut ri) {
                    right.push(r);
                    if self.clear(seed, &joint_row(&[l, r], target)) {
                        return Ok([l, r]);
                    }
                }
                exhausted = true;
            }
        }
        Err(format!(
            "No clear target within the permitted vertical correction. Original target: {original}"
        ))
    }
    fn approach(
        &self,
        seed: &Row,
        anchor: &Row,
        target: &Row,
        max: f64,
    ) -> Option<([f64; 20], f64)> {
        let travel = (0..2)
            .map(|s| distance(&pose(anchor, s), &pose(target, s)))
            .fold(0., f64::max);
        if travel <= 0.029 {
            let exact = self.solve(0, seed, target).and_then(|l| {
                self.solve(1, seed, target)
                    .and_then(|r| self.select(seed, target, [l, r]))
            });
            if max == 1.
                && let Ok(p) = exact
                && (0..14).all(|i| (p[i / 7][i % 7] - seed[i + i / 7]).abs() <= 0.30)
            {
                return None;
            }
        }
        if !self.scene || travel <= 0.001 {
            return None;
        }
        for f in [1., 0.75, 0.5, 0.25, 0.125, 0.0625, 0.03125, 0.015625] {
            if f > max || f * travel > 0.029 {
                continue;
            }
            let fits = [0, 1].map(|side| {
                let start = pose(anchor, side);
                let end = pose(target, side);
                let nominal = mix(&start, &end, f);
                let (arm, actual) = self.wrist(side, seed, &nominal, &end)?;
                let dz = actual[2] - nominal[2];
                (((actual[0] - nominal[0]).powi(2) + (actual[1] - nominal[1]).powi(2)).sqrt()
                    <= 0.001
                    && dz >= -0.001
                    && dz <= self.lift
                    && rotation(&actual, &nominal) <= std::f64::consts::PI / 36.
                    && (0..7).all(|i| (arm[i] - seed[side * 8 + i]).abs() <= 0.30)
                    && distance(&start, &actual) <= 0.029)
                    .then_some(arm)
            });
            if let [Some(l), Some(r)] = fits {
                let jaw_source = if f == 1. { target } else { anchor };
                if self.clear(seed, &joint_row(&[l, r], jaw_source)) {
                    return Some((packed(&[l, r], jaw_source), f));
                }
            }
        }
        None
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn axol_plan_tool_chunk(
    left: *const Chain,
    right: *const Chain,
    state: *const Row,
    anchor: *const Row,
    targets: *const [Row; 32],
    settings: *const [f64; 4],
    iterations: i32,
    lower: *const [f64; 14],
    upper: *const [f64; 14],
    scene: i32,
    native: *const crate::task_scene::Scene,
    short: i32,
    max: f64,
    step: f64,
    lift: f64,
    budget: f64,
    check: Check,
    fit: Fit,
    cancel: Cancel,
    diagnostic: extern "C" fn(*const u8, usize),
    output: *mut [[f64; 20]; 32],
    approach: *mut f64,
) -> i32 {
    if left.is_null()
        || right.is_null()
        || state.is_null()
        || anchor.is_null()
        || targets.is_null()
        || settings.is_null()
        || lower.is_null()
        || upper.is_null()
        || output.is_null()
        || approach.is_null()
        || !(max > 0. && max <= 1. && step > 0. && lift >= step && budget.is_finite())
    {
        return -1;
    }
    let (mut seed, anchor, targets, output) =
        unsafe { (*state, &*anchor, &*targets, &mut *output) };
    let planner = Planner {
        chains: [left, right],
        settings: unsafe { &*settings },
        iterations,
        lower: unsafe { &*lower },
        upper: unsafe { &*upper },
        scene: scene != 0,
        native: unsafe { native.as_ref() },
        short: short != 0,
        step,
        lift,
        budget,
        start: Instant::now(),
        check,
        fit,
        cancel,
    };
    let report = |msg: String| diagnostic(msg.as_ptr(), msg.len());
    unsafe {
        *approach = 1.;
    }
    if let Err(why) = planner.edge(&seed, &seed) {
        report(format!("Measured task start: {why}"));
        return 0;
    }
    if short != 0
        && let Some((row, f)) = planner.approach(&seed, anchor, &targets[0], max)
    {
        output[0] = row;
        unsafe {
            *approach = f;
        }
        return 1;
    }
    if max < 1. {
        report("No smaller clearance-aware approach fits this cycle".into());
        return 0;
    }
    for (index, target) in targets.iter().enumerate() {
        if cancel() != 0 {
            return -2;
        }
        match planner.corrected(index, &seed, target) {
            Ok(pair) => {
                output[index] = packed(&pair, target);
                seed = joint_row(&pair, target);
            }
            Err(why) => {
                report(format!("Cosmos row {index}: {why}"));
                return index as i32;
            }
        }
    }
    32
}
