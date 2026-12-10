//! Independent admission of an ordinary workstation arm plan.
use super::{Result, solved::REV};
use fsik::geometry::{Chain, Vec3};
use serde_json::{Value, json};
use sha2::{Digest, Sha256};
use std::fs;
type Row = [f64; 14];
fn number(v: &Value) -> Result<f64> {
    v.as_f64()
        .filter(|x| x.is_finite())
        .ok_or_else(|| "Expected a finite number".into())
}
fn row(v: &Value) -> Result<Row> {
    Ok(serde_json::from_value(v.clone())?)
}
pub fn check(m: &Value) -> Result<Value> {
    let text = m["request_text"].as_str().ok_or("Missing request")?;
    let r: Value = serde_json::from_str(text)?;
    let a = &r["action"];
    let p = &m["plan"];
    let ctx = &m["context"];
    let kind = a["kind"].as_str().ok_or("Missing action")?;
    if !["hold", "joint", "saved", "rest", "translate"].contains(&kind) {
        return Err("Unsupported ordinary motion".into());
    }
    let revision = ctx
        .get("validator_revision")
        .or_else(|| a.get("validator_revision"));
    if revision.is_some_and(|v| !v.is_null() && v != REV) {
        return Err(
            "Workstation and Jetson validation revisions differ. Update the adapter and reconnect."
                .into(),
        );
    }
    let xml = fs::read_to_string(m["urdf"].as_str().ok_or("Missing URDF")?)?;
    let model = format!("{:x}", Sha256::digest(xml.as_bytes()));
    if p["model_id"] != model
        || p["planner"] != "fsharp"
        || p["collision_profile"] != m["profile_id"]
    {
        return Err("App collision profile or model mismatch".into());
    }
    for key in ["cartesian", "pose_scene_override_policy"] {
        if !a[key].is_null() {
            return Err("Unexpected task or pose override".into());
        }
    }
    for key in [
        "cartesian_ik",
        "surface_recovery_policy",
        "pose_retraction",
        "raised_ready_policy",
        "pose_scene_override_policy",
        "path16",
        "velocity16",
        "acceleration16",
    ] {
        if p.get(key).is_some() {
            return Err(format!("Unexpected {key} on an ordinary motion").into());
        }
    }
    if p["preparation_profile"] == "surface_recovery" {
        return Err("Unexpected recovery profile".into());
    }
    if !a["operator_environment"].is_null()
        && (p["operator_environment"] != a["operator_environment"]
            || p["workspace"] != a["workspace"])
    {
        return Err("Arm environment binding mismatch".into());
    }
    if p["minimum_tip_height"] != a["minimum_tip_height"] {
        return Err("Surface height binding mismatch".into());
    }
    if !a["minimum_tip_height"].is_null() {
        let h = number(&a["minimum_tip_height"])?;
        if h <= -1.
            || h >= 2.
            || a["tip_height_version"] != 3
            || a["gripper_surface_margin"] != 0.01
            || a["gripper_surface_geometry"]
                != "b671d9f0ffdd49342019ab4b5882f5cf2cf6cbd7c923db82cfec72bd7ca72e01"
            || [
                "tip_height_version",
                "gripper_surface_margin",
                "gripper_surface_geometry",
            ]
            .iter()
            .any(|k| p[k] != a[k])
        {
            return Err("Invalid surface guard binding".into());
        }
    }
    if !a["workspace"].is_null() && a["workspace"].as_object().map(|o| o.len()) != Some(5) {
        return Err("Invalid table footprint".into());
    }
    let path: Vec<Row> = serde_json::from_value(p["path"].clone())?;
    let n = path.len();
    if !(2..=18001).contains(&n)
        || (kind == "translate" && n > 18000)
        || p["rate"] != 120
        || (number(&p["duration"])? - (n - 1) as f64 / 120.).abs() > 1e-9
    {
        return Err("Invalid trajectory timing or size".into());
    }
    let mut digest = Sha256::new();
    digest.update(text);
    digest.update([0]);
    digest.update(m["profile_id"].as_str().ok_or("Missing profile")?);
    digest.update((n as i32).to_le_bytes());
    digest.update(14i32.to_le_bytes());
    for x in path.iter().flatten() {
        digest.update((if *x == 0. { 0. } else { *x }).to_le_bytes())
    }
    if p["digest"] != format!("{:x}", digest.finalize()) {
        return Err("Plan/request integrity mismatch".into());
    }
    let chains = [
        Chain::from_urdf(&xml, "root", "left_gripper")?,
        Chain::from_urdf(&xml, "root", "right_gripper")?,
    ];
    let limits: Vec<_> = chains
        .iter()
        .flat_map(|c| c.limits().iter().copied())
        .collect();
    if limits.len() != 14 {
        return Err("Expected two seven-joint arms".into());
    }
    let normalize = |v: &Value| -> Result<Row> {
        let mut q = row(v)?;
        for (x, (lo, hi)) in q.iter_mut().zip(&limits) {
            if *x < lo - 0.2f64.to_radians() || *x > hi + 0.2f64.to_radians() {
                return Err("Measured pose exceeds joint limits".into());
            }
            *x = x.clamp(*lo, *hi);
        }
        Ok(q)
    };
    let start = normalize(&r["start"])?;
    let goal = path[n - 1];
    if path[0] != start {
        return Err("Arm trajectory begins at another pose".into());
    }
    let side = match a["side"].as_str() {
        Some("left") => 0,
        Some("right") => 1,
        _ if kind != "joint" && kind != "translate" => 0,
        _ => return Err("Invalid arm".into()),
    };
    if kind == "hold" && path.iter().any(|q| *q != start) {
        return Err("Hold cannot change joint positions".into());
    }
    if kind == "joint" {
        let joint = a["joint"].as_str().ok_or("Missing joint")?;
        let j = [
            "shoulder_1",
            "shoulder_2",
            "shoulder_3",
            "elbow",
            "wrist_1",
            "wrist_2",
            "wrist_3",
        ]
        .iter()
        .position(|name| *name == joint)
        .ok_or("Invalid joint")?
            + 7 * side;
        let d = number(&a["delta_rad"])?;
        if d == 0.
            || d.abs() > 5f64.to_radians()
            || (goal[j] - start[j] - d).abs() > 1e-10
            || path
                .iter()
                .any(|q| (0..14).any(|k| k != j && q[k] != start[k]))
        {
            return Err("Joint step changed the requested motion".into());
        }
    }
    if kind == "saved" || kind == "rest" {
        let target = normalize(if kind == "rest" {
            &ctx["rest_target"]
        } else {
            &a["target"]
        })?;
        if goal.iter().zip(target).any(|(x, y)| (x - y).abs() > 1e-10)
            || (kind == "saved" && a["model_id"] != model)
        {
            return Err("Arm target mismatch".into());
        }
    }
    if kind == "rest" {
        let reset = ctx["native_reset"].as_bool().unwrap_or(false);
        if p["baseline"] != "vr_settled_rest"
            || p["rest_contact_threshold"] != ctx["rest_contact_threshold"]
            || p["native_reset"].as_bool().unwrap_or(false) != reset
            || (reset
                && (p["reset_profile"] != ctx["reset_profile"] || number(&p["duration"])? > 30.))
        {
            return Err("Rest guard mismatch".into());
        }
    }
    let translation = kind == "translate";
    let extra = r["extra_checks"].as_bool().unwrap_or(true);
    let delta = if translation {
        let [x, y, z]: [f64; 3] = serde_json::from_value(a["delta"].clone())?;
        Vec3::new(x, y, z)
    } else {
        Vec3::zeros()
    };
    if translation && (delta.norm() == 0. || delta.norm() > 0.100001) {
        return Err("Invalid translation delta".into());
    }
    let mut velocity = [0.; 14];
    let mut previous = [Vec3::zeros(); 2];
    let initial = chains[side].forward(&start[7 * side..7 * side + 7])?;
    let tip_offset = Vec3::new(0., 0., -0.145);
    let origin = initial.position + initial.orientation * tip_offset;
    let (vmax, amax, tmax, slack) = if translation {
        (0.1 * 1.00001, 0.2 * 1.00001, 0.02 * 1.00001, 0.)
    } else {
        (0.1 + 1e-5, 0.2 + 1e-4, 0.02 + 1e-5, 1e-5)
    };
    for (i, q) in path.iter().enumerate() {
        for j in 0..14 {
            if q[j] < limits[j].0 - slack
                || q[j] > limits[j].1 + slack
                || (translation && j / 7 != side && q[j] != start[j])
            {
                return Err("Arm trajectory exceeds joint bounds or moves the parked arm".into());
            }
            if i > 0 {
                let v = (q[j] - path[i - 1][j]) * 120.;
                if v.abs() > vmax || ((v - velocity[j]) * 120.).abs() > amax {
                    return Err(format!("Joint dynamics at sample {i}").into());
                }
                velocity[j] = v;
            }
        }
        for (arm, c) in chains.iter().enumerate() {
            let pose = c.forward(&q[7 * arm..7 * arm + 7])?;
            let tip = pose.position + pose.orientation * tip_offset;
            if i > 0 && (tip - previous[arm]).norm() * 120. > tmax {
                return Err(format!("Tip speed at sample {i}").into());
            }
            previous[arm] = tip;
            if translation && arm == side {
                let along = ((tip - origin).dot(&delta) / delta.norm_squared()).clamp(0., 1.);
                if extra
                    && ((tip - origin - along * delta).norm() > 0.0001
                        || initial.orientation.angle_to(&pose.orientation) > 0.1f64.to_radians())
                {
                    return Err("Straight-line or orientation tolerance exceeded".into());
                }
                if i == n - 1 && (tip - origin - delta).norm() > if extra { 0.0001 } else { 0.005 }
                {
                    return Err("Requested translation was not reached".into());
                }
            }
        }
    }
    if velocity.iter().any(|v| (v * 120.).abs() > amax) {
        return Err("Stopping acceleration exceeds joint limits".into());
    }
    Ok(json!({"checks":[{"rest":kind=="rest"}]}))
}
