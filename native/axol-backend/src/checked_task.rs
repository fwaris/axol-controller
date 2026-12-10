//! Run the timed numerical contract and all final scene checks in one call.
//! Only the decision crosses back to the controller. Model descriptors live
//! in the caller for the duration of the synchronous call.
use crate::{Result, frames::*, solved, swept::*};
use serde_json::{Value, json};
use std::slice;

#[unsafe(no_mangle)]
pub unsafe extern "C" fn axol_preflight_task(
    request: *const u8,
    length: usize,
    tree: *const Joint,
    n: usize,
    links: *const [usize; 16],
    hulls: *const Hull,
    nh: usize,
    pts: *const [f64; 3],
    nv: usize,
    shapes: *const Shape,
    ns: usize,
    boxes: *const BoxShape,
    nb: usize,
    rules: *const Rule,
    nc: usize,
    nr: usize,
    surface_radius: f64,
    radius: f64,
    margin: f64,
    path_reserve: f64,
    cancel: extern "C" fn() -> i32,
    reply: extern "C" fn(*const u8, usize),
) -> i32 {
    if request.is_null()
        || length > 1024 * 1024
        || tree.is_null()
        || links.is_null()
        || hulls.is_null()
        || pts.is_null()
    {
        return -1;
    }
    let evaluate = || -> Result<Value> {
        let message = serde_json::from_slice(unsafe { slice::from_raw_parts(request, length) })?;
        let mut result = solved::evaluate_cancellable(&message, &|| cancel() != 0)?;
        let rows: Vec<[f64; 14]> = serde_json::from_value(result["path"].take())?;
        let count = rows.len();
        if !(2..=18000).contains(&count) {
            return Err("Invalid swept trajectory dimensions".into());
        }
        let number = |v: &Value| {
            v.as_f64()
                .filter(|x| x.is_finite())
                .ok_or("Invalid scene number")
        };
        let floor = number(&result["floor"])?;
        let extra = number(&result["extra_clearance"])?;
        let terminal = number(&result["endpoint_reserve"])?;
        let mut part = -1;
        let mut low = 0.;
        for (samples, required, kind) in [
            (&rows[..], floor + path_reserve + margin, "surface"),
            (&rows[count - 1..], floor + margin + terminal, "terminal"),
        ] {
            match unsafe {
                axol_check_surface_path(
                    tree,
                    n,
                    hulls,
                    nh,
                    pts,
                    nv,
                    samples.as_ptr(),
                    samples.len(),
                    required,
                    surface_radius,
                    &mut part,
                    &mut low,
                    cancel,
                )
            } {
                0 => (),
                1 => return Ok(json!({"kind":kind,"part":part,"low":low,"required":required})),
                3 => {
                    return Err(
                        "Cannot certify scene height clearance between trajectory samples".into(),
                    );
                }
                _ => return Err("Invalid full-arm surface path or collision profile".into()),
            }
        }
        let t = &result["measured_table"];
        let mut table = [0.; 5];
        if !t.is_null() {
            for (slot, key) in table
                .iter_mut()
                .zip(["near", "far", "right", "left", "height"])
            {
                *slot = number(&t[key])?;
            }
            let [near, far, right, left, height] = table;
            if height <= -1.
                || height >= 2.
                || near < -0.5
                || near >= far
                || far > 2.
                || right < -2.
                || right >= left
                || left > 2.
            {
                return Err("Invalid confirmed table geometry".into());
            }
        }
        let mut sample = 0;
        let mut detail = [0.; 2];
        match unsafe {
            axol_task_arm_scene(
                tree,
                n,
                links,
                rows.as_ptr(),
                count,
                radius,
                extra,
                &table,
                (!t.is_null()) as i32,
                cancel,
                &mut sample,
                &mut detail,
            )
        } {
            0 => (),
            1 => {
                return Err(format!(
                    "Cross-arm swept clearance at sample {sample}: {:.6} m; requires {:.6} m",
                    detail[0], detail[1]
                )
                .into());
            }
            2 => return Err(format!("Arm/table clearance below 35 mm at sample {sample}").into()),
            _ => return Err("Invalid task arm scene".into()),
        }
        let mut reserves = vec![0.; count];
        let path = rows.as_ptr().cast();
        if unsafe { axol_sweep_margins(path, count, radius, extra, reserves.as_mut_ptr()) } != 0 {
            return Err("Invalid swept motion inputs".into());
        }
        let mut hit = Violation {
            sample: 0,
            rule: 0,
            distance: 0.,
            required: 0.,
        };
        match unsafe {
            axol_check_swept_path(
                tree,
                n,
                shapes,
                ns,
                boxes,
                nb,
                rules,
                nc,
                nr,
                path,
                count,
                reserves.as_ptr(),
                &mut hit,
                cancel,
            )
        } {
            0 => Ok(json!({"latest_submission_elapsed":result["latest_submission_elapsed"]})),
            1 => Ok(
                json!({"kind":"body","rule":hit.rule,"sample":hit.sample,"distance":hit.distance,"required":hit.required,
                          "reserve":reserves.into_iter().fold(0.,f64::max)}),
            ),
            _ => Err("Invalid Rust swept path or collision profile".into()),
        }
    };
    let result = match std::panic::catch_unwind(evaluate) {
        Ok(Ok(value)) => value,
        Ok(Err(error)) => json!({"rejected":error.to_string()}),
        Err(_) => return -1,
    };
    if cancel() != 0 {
        return 2;
    }
    let bytes = result.to_string();
    reply(bytes.as_ptr(), bytes.len());
    0
}
