//! Session-bound preparation of a solved Cosmos chunk for workstation numerical checks.
use super::{Result, retime};
use fsik::geometry::Chain;
use serde_json::{Value, json};
use sha2::{Digest, Sha256};
use std::fs;
use uuid::Uuid;
pub const REV: &str = "46acc2601c2eb3c0beeb291ddc1ff88cbd9b7d0263b0ae99cac930fc8d777768";
const SEQ: &str = "observe_move_hold_v1";
type Row = [f64; 16];
fn num(v: &Value) -> Result<f64> {
    v.as_f64()
        .filter(|x| x.is_finite())
        .ok_or_else(|| "Finite numerical guard required".into())
}
fn id(v: &Value) -> Result<&str> {
    let s = v.as_str().ok_or("Missing identifier")?;
    Uuid::parse_str(s)?;
    Ok(s)
}
fn eq(a: &Value, b: &Value) -> bool {
    match (a, b) {
        (Value::Number(_), Value::Number(_)) => a.as_f64() == b.as_f64(),
        (Value::Object(x), Value::Object(y)) => {
            x.len() == y.len() && x.iter().all(|(k, v)| y.get(k).is_some_and(|w| eq(v, w)))
        }
        _ => a == b,
    }
}
fn choice(source: &Value, name: &str, choices: &[i64]) -> Result<i64> {
    if source.is_null() {
        return Ok(*choices.last().unwrap());
    }
    source[name]
        .as_i64()
        .filter(|v| choices.contains(v))
        .ok_or_else(|| format!("Invalid bounded guard {name}").into())
}
fn forecast(ctx: &Value, count: usize, features: Vec<f64>) -> Result<()> {
    if ctx.is_null() {
        return Ok(());
    }
    let history = ctx["history"]
        .as_array()
        .ok_or("Invalid progress history")?;
    if history.len() < count - 1 {
        return Ok(());
    }
    let guards = &ctx["guards"];
    let many = |key: &str| guards[key].as_bool().ok_or("Invalid progress guard");
    let mut commands = Vec::new();
    let mut actual = Vec::new();
    for item in &history[history.len() - (count - 1)..] {
        let read = |name: &str| -> Result<Vec<f64>> {
            let f: Vec<f64> = serde_json::from_value(item[name]["features"].clone())?;
            if f.len() != features.len() {
                return Err("Invalid progress dimensions".into());
            }
            Ok(f)
        };
        commands.push(read("commanded")?);
        actual.push(read("achieved")?);
    }
    commands.push(features.clone());
    actual.push(features);
    let norm = |x: &Vec<f64>| x.iter().map(|v| v * v).sum::<f64>().sqrt();
    if many("negligible")? && commands.iter().all(|v| norm(v) < 1.) {
        return Err(format!("Predicted task progress guard: No feasible movement: {} negligible planned moves; request a fresh observation",if count==3{"three".into()}else{count.to_string()}).into());
    }
    let lengths: f64 = actual.iter().map(norm).sum();
    let mut sum = vec![0.; 14];
    for a in &actual {
        for (v, x) in sum.iter_mut().zip(a) {
            *v += x
        }
    }
    if many("reversing")?
        && lengths >= count as f64
        && norm(&sum) < 0.25 * lengths
        && actual
            .windows(2)
            .any(|w| w[0].iter().zip(&w[1]).map(|(a, b)| a * b).sum::<f64>() < 0.)
    {
        return Err("Predicted task progress guard: Repeated reversing predictions; request a fresh observation".into());
    }
    Ok(())
}
pub fn evaluate(m: &Value) -> Result<Value> {
    evaluate_cancellable(m, &|| false)
}

pub(crate) fn evaluate_cancellable(m: &Value, cancelled: &dyn Fn() -> bool) -> Result<Value> {
    let preview = m["preview"].as_bool().ok_or("Missing preflight intent")?;
    let r = &m["request"];
    let c = &m["chunk"];
    let a = if preview { r } else { &r["action"] };
    if a["solved_validator_revision"] != REV {
        return Err("Workstation and Jetson validation revisions differ. Update the Jetson adapter and reconnect.".into());
    }
    let xml = fs::read_to_string(m["urdf"].as_str().ok_or("Missing URDF")?)?;
    let model = format!("{:x}", Sha256::digest(xml.as_bytes()));
    if c["model_id"] != model
        || c["profile_id"] != m["profile_id"]
        || c["solved_joint_version"].as_u64() != Some(1)
        || c["source_count"].as_u64() != Some(32)
    {
        return Err("Invalid solved joint chunk binding or count".into());
    }
    id(&c["run_id"])?;
    id(&c["observation_id"])?;
    if c["observation_id"] != a[if preview { "id" } else { "observation_id" }]
        || (!preview && c["run_id"] != a["run_id"])
        || c["parent_plan_id"] != a["splice"]["parent_plan_id"]
    {
        return Err("Invalid solved joint chunk identity".into());
    }
    let limbs = [
        Chain::from_urdf(&xml, "root", "left_gripper")?,
        Chain::from_urdf(&xml, "root", "right_gripper")?,
    ];
    let names: Vec<String> = ["left", "right"]
        .into_iter()
        .flat_map(|s| {
            [
                "shoulder_1",
                "shoulder_2",
                "shoulder_3",
                "elbow",
                "wrist_1",
                "wrist_2",
                "wrist_3",
                "gripper",
            ]
            .map(|j| format!("{s}_{j}"))
        })
        .collect();
    if c["joint_order"] != json!(names) || limbs.iter().any(|l| l.names().len() != 7) {
        return Err("Solved chunk joint order differs from the robot model".into());
    }
    let mut rows: Vec<Row> = serde_json::from_value(c["rows"].clone())?;
    if rows.is_empty() || rows.len() > 32 || c["solved_count"].as_u64() != Some(rows.len() as u64) {
        return Err("Invalid solved joint chunk row count".into());
    }
    let check_row = |q: &Row| -> Result<()> {
        for (side, l) in limbs.iter().enumerate() {
            let k = 8 * side;
            if !(0.0..=1.0).contains(&q[k + 7]) {
                return Err("Grippers must use 0 closed / 1 open".into());
            }
            if l.limits()
                .iter()
                .enumerate()
                .any(|(i, (lo, hi))| q[k + i] < *lo || q[k + i] > *hi)
            {
                return Err("Solved waypoint exceeds the URDF joint limits".into());
            }
        }
        Ok(())
    };
    for q in &rows {
        check_row(q)?
    }
    let observed: Row = serde_json::from_value(a["state"].clone())?;
    let mut src = observed;
    let contract = &a["task_constraints"];
    let settings = if contract.is_null() {
        &a["task_guard_limits"]
    } else {
        &contract["task_guard_limits"]
    };
    let guards = [
        ("pose_gap_ms", &[50, 75, 100][..]),
        ("pose_offset_ms", &[25, 50]),
        ("progress_cycles", &[2, 3]),
        ("response_percent", &[40, 30, 20]),
        ("rejection_count", &[1, 2, 3]),
        ("extra_body_mm", &[5, 2, 0]),
        ("camera_skew_ms", &[75, 100, 150]),
        ("capture_age_ms", &[250, 400, 500]),
        ("transfer_ms", &[2000, 3500, 5000]),
        ("cycle_seconds", &[4, 6, 8]),
        ("travel_mm", &[10, 20, 30]),
        ("jaw_permille", &[5, 10]),
        ("reserve_mm", &[10, 8, 5]),
        ("stable_ms", &[500, 300, 200]),
        ("age_s", &[10, 20, 30]),
        ("start_joint_mdeg", &[250, 500]),
        ("start_jaw_permille", &[10, 20]),
    ];
    let mut selected = json!({});
    for (name, opts) in guards {
        selected[name] = json!(choice(settings, name, opts)?);
    }
    if !settings.is_null() && !eq(&selected, settings) {
        return Err("Invalid bounded guard snapshot".into());
    }
    let guard = |k: &str| selected[k].as_f64().unwrap();
    let strategy = &a[if preview {
        "preview_strategy"
    } else {
        "execution_strategy"
    }];
    let sequential = strategy == SEQ;
    let splice = &a["splice"];
    let joined = !splice.is_null();
    let continuous = if preview {
        !sequential
    } else {
        a["continuity_version"].as_u64() == Some(1)
    };
    if !preview
        && ((!strategy.is_null() && !sequential)
            || (sequential && (joined || continuous))
            || (joined && !continuous)
            || a["kind"] != "task_policy"
            || a["operator_direct"] != true
            || a["task_execution_policy"] != "bounded_prefix_v1"
            || a["joint_target_policy"] != "range_margin_10pct_v1"
            || a["solved_joint_version"] != 1)
    {
        return Err("Incompatible solved task execution intent".into());
    }
    if !preview {
        id(&a["operator_token"])?;
    }
    if joined {
        id(&splice["parent_plan_id"])?;
        num(&splice["start_at"])?;
    }
    let floor = num(&a["minimum_tip_height"])?;
    if !(-1.0 < floor && floor < 2.)
        || a["tip_height_version"].as_u64() != Some(3)
        || a["gripper_surface_margin"] != 0.01
        || a["gripper_surface_geometry"]
            != "b671d9f0ffdd49342019ab4b5882f5cf2cf6cbd7c923db82cfec72bd7ca72e01"
    {
        return Err("Incompatible table height or gripper surface geometry".into());
    }
    if !joined && !preview {
        let start: [f64; 14] = serde_json::from_value(r["start"].clone())?;
        src[..7].copy_from_slice(&start[..7]);
        src[8..15].copy_from_slice(&start[7..]);
        if !r["measured_grippers"].is_null() {
            let jaws: [f64; 2] = serde_json::from_value(r["measured_grippers"].clone())?;
            src[7] = jaws[0];
            src[15] = jaws[1];
        }
        if !contract.is_null()
            && (0..16).any(|i| {
                (src[i] - observed[i]).abs()
                    > if i % 8 == 7 {
                        guard("start_jaw_permille") / 1000.
                    } else {
                        (guard("start_joint_mdeg") / 1000.).to_radians()
                    }
            })
        {
            return Err("Arms or grippers moved; observe and predict again".into());
        }
    }
    check_row(&src)?;
    if !c["approach_fraction"].is_null() {
        let f = num(&c["approach_fraction"])?;
        if !sequential
            || joined
            || rows.len() != 1
            || ![0.75, 0.5, 0.25, 0.125, 0.0625, 0.03125, 0.015625].contains(&f)
            || rows[0][7] != observed[7]
            || rows[0][15] != observed[15]
        {
            return Err("Invalid partial approach or jaw binding".into());
        }
        rows[0][7] = src[7];
        rows[0][15] = src[15];
    }
    if sequential {
        let mut prev = src;
        rows = rows
            .into_iter()
            .flat_map(|q| {
                let mut hold = q;
                hold[7] = prev[7];
                hold[15] = prev[15];
                prev = q;
                [hold, q]
            })
            .collect();
    }
    let limits = &a["solved_joint_limits"];
    let limit = |k: &str, cap: f64| -> Result<f64> {
        let x = num(&limits[k])?;
        if x <= 0. {
            return Err("Invalid task motion limit".into());
        }
        Ok(x.min(cap))
    };
    let velocity = limit("velocity", 0.05)?;
    let effective = json!({"velocity":velocity,"elbow":limit("elbow",velocity)?,"acceleration":limit("acceleration",0.1)?,"tip":limit("tip",0.01)?});
    let env = &a["workspace"];
    let mode = a["table_mode"]
        .as_str()
        .unwrap_or(if preview { "model_led" } else { "measured" });
    if !["model_led", "measured"].contains(&mode) || (mode == "measured" && env.is_null()) {
        return Err("Invalid task workspace".into());
    }
    if !env.is_null() {
        if env.as_object().map(|object| object.len()) != Some(5) {
            return Err("Invalid measured table footprint".into());
        }
        let height = num(&env["height"])?;
        let near = num(&env["near"])?;
        let far = num(&env["far"])?;
        let right = num(&env["right"])?;
        let left = num(&env["left"])?;
        if !(height > -1.
            && height < 2.
            && near >= -0.5
            && near < far
            && far <= 2.
            && right >= -2.
            && right < left
            && left <= 2.)
        {
            return Err("Invalid measured table footprint".into());
        }
    }
    if !contract.is_null() {
        let measured = &contract["measured"];
        let measured = json!({"tracking_deg":num(&measured["tracking_deg"])?,
                              "authority_ms":num(&measured["authority_ms"])?,
                              "contact_limit":num(&measured["contact_limit"])?});
        let ep = &contract["endpoint"];
        let joint = num(&ep["joint_deg"])?;
        let position = num(&ep["position_mm"])?;
        if !(0.10..=1.).contains(&joint) || ![3., 4.].contains(&position) {
            return Err("Invalid task endpoint tolerance".into());
        }
        let rebuilt = json!({"version":1,"revision":REV,"run_id":c["run_id"],"model_id":model,"strategy":if sequential{json!(SEQ)}else{Value::Null},"floor_m":floor,"workspace":env,"table_mode":mode,"table_margin_m":0.01,
 "task_guard_limits":selected,"planner":{"rate_hz":120,"max_joint_velocity":0.1,"max_joint_acceleration":0.2,"max_tip_speed":0.02,"path_reserve_m":0.005,"max_retarget_lift_m":0.2},
 "joint_limits":limits,"effective_joint_limits":effective,"progress":contract["progress"],"measured":measured,"cycle":{"max_seconds":guard("cycle_seconds"),"max_travel_m":guard("travel_mm")/1000.,"hold_seconds":1.5},"observation":{"max_age_s":guard("age_s"),"reserve_s":1},"endpoint":{"position_mm":position,"joint_deg":joint,"orientation_deg":joint,"jaw":guard("jaw_permille")/1000.,"clearance_m":guard("reserve_mm")/1000.,"stable_s":guard("stable_ms")/1000.},"start":{"joint_deg":guard("start_joint_mdeg")/1000.,"jaw":guard("start_jaw_permille")/1000.}});
        if !eq(contract, &rebuilt)
            || (!a["preflight_progress"].is_null()
                && contract["progress"] != a["preflight_progress"]["guards"])
        {
            return Err("Jetson task constraints changed; reconnect matching software".into());
        }
    }
    let elapsed = num(&m["elapsed"])?;
    if elapsed < 0. {
        return Err("Invalid elapsed time".into());
    }
    let budget = &a["observation_budget"];
    let age = elapsed
        + if preview {
            a["age_seconds"].as_f64().unwrap_or(0.)
        } else {
            num(&budget["age_seconds"])?
        };
    if !preview
        && (budget["version"].as_u64() != Some(1)
            || budget["force_prefix"].as_bool().is_none()
            || (!continuous && budget["force_prefix"] == true))
    {
        return Err("Invalid observation execution budget".into());
    }
    let delivery = if budget.get("delivery_reserve_seconds").is_some() {
        num(&budget["delivery_reserve_seconds"])?
    } else {
        0.
    };
    if !(0.0..=3.).contains(&delivery) || age < 0. || age >= guard("age_s") {
        return Err("Invalid observation execution budget".into());
    }
    let delay = if joined {
        num(&splice["handoff_delay"])?
    } else {
        0.
    };
    if !(0.0..=24.).contains(&delay) {
        return Err("Invalid handoff delay".into());
    }
    let mut window = (guard("age_s") - 1. - age - delay).min(24.) - delivery;
    if sequential {
        window = (window - 1.5).min(guard("cycle_seconds") - 1.5)
    }
    let lookahead = if preview || sequential {
        0.
    } else {
        num(&a["latency_budget"])?
    };
    let timed = retime::retime_cancellable(
        &json!({"source":src,"urdf":m["urdf"],"rows":rows,"splice":splice,"effective":effective,"lookahead":lookahead,"window":window,"travel_limit":if sequential{json!(guard("travel_mm")/1000.)}else{Value::Null}}),
        cancelled,
    )?;
    let duration = num(&timed["duration"])? + if sequential { 1.5 } else { 0. };
    if duration > 24.0_f64.min(guard("age_s") - 1. - age - delivery) + 1e-9
        || duration > 24.0_f64.min(29. - age - delay) + 1e-9
    {
        return Err("Trajectory exceeds fresh execution window".into());
    }
    let data: Vec<[Row; 3]> = serde_json::from_value(timed["samples"].clone())?;
    let mut path = Vec::with_capacity(data.len() + 180);
    let mut last_v = if joined {
        serde_json::from_value::<Row>(splice["v"].clone())?
    } else {
        [0.; 16]
    };
    for (i, s) in data.iter().enumerate() {
        if i % 32 == 0 && cancelled() {
            return Err("Planning cancelled".into());
        }
        check_row(&s[0])?;
        if i > 0 {
            for j in (0..16).filter(|j| j % 8 != 7) {
                let speed = (s[0][j] - data[i - 1][0][j]) * 120.;
                if speed.abs() > 0.1 + 1e-5 || ((speed - last_v[j]) * 120.).abs() > 0.2 + 1e-4 {
                    return Err("App trajectory exceeds joint velocity/acceleration limits".into());
                }
                last_v[j] = speed;
            }
        }
        let q = std::array::from_fn::<f64, 14, _>(|j| s[0][if j < 7 { j } else { j + 1 }]);
        path.push(q)
    }
    if (0..16)
        .filter(|j| j % 8 != 7)
        .any(|j| last_v[j].abs() * 120. > 0.2 + 1e-4)
    {
        return Err("App stopping acceleration exceeds limit".into());
    }
    let start = data.first().unwrap();
    let end = data.last().unwrap();
    if end[1..].iter().flatten().any(|x| x.abs() > 1e-10) {
        return Err("Invalid trajectory stop".into());
    }
    if sequential {
        let q = *path.last().unwrap();
        path.extend(std::iter::repeat_n(q, 180));
    }
    if !a["preflight_progress"].is_null() {
        let mut features = vec![];
        for (side, l) in limbs.iter().enumerate() {
            let k = side * 8;
            let f = l.forward(&start[0][k..k + 7])?;
            let t = l.forward(&end[0][k..k + 7])?;
            features.extend((1000. * (t.position - f.position)).iter().copied());
            features.extend(
                ((t.orientation * f.orientation.inverse()).scaled_axis()
                    * (180. / std::f64::consts::PI / 0.5))
                    .iter()
                    .copied(),
            );
            features.push((end[0][k + 7] - start[0][k + 7]) / 0.01);
        }
        forecast(
            &a["preflight_progress"],
            guard("progress_cycles") as usize,
            features,
        )?;
    }
    let mut deadline = elapsed + guard("age_s") - 1. - age - duration - delivery;
    if let Some(x) = a.get("task_remaining_s") {
        let remaining = num(x)?;
        if duration > remaining {
            return Err(
                "Task deadline leaves insufficient time for this complete trajectory".into(),
            );
        }
        deadline = deadline.min(remaining - duration - delivery);
    }
    if joined {
        deadline = deadline.min(delay)
    }
    Ok(
        json!({"path":path,"latest_submission_elapsed":deadline,"extra_clearance":guard("extra_body_mm")/1000.,"endpoint_reserve":if sequential && !contract.is_null(){guard("reserve_mm")/1000.}else{0.},"floor":floor,"measured_table":if mode=="measured"{env.clone()}else{Value::Null}}),
    )
}
