//! Serial reconstruction of the controller's stopped trajectory on the 120 Hz robot clock.
use super::Result;
use fsik::geometry::{Chain, Vec3};
use serde_json::{Value, json};
use std::{array, fs};
type Row = [f64; 16];
type Sample = [Row; 3];
const RATE: f64 = 120.;
fn row(v: &Value) -> Result<Row> {
    Ok(serde_json::from_value(v.clone())?)
}
fn number(v: &Value) -> Result<f64> {
    v.as_f64()
        .filter(|x| x.is_finite())
        .ok_or_else(|| "Expected finite trajectory parameter".into())
}
fn polynomial(a: &Sample, b: &Sample, d: f64, t: f64) -> Sample {
    let x = t / d;
    let mut out = [[0.; 16]; 3];
    for j in 0..16 {
        let c0 = a[0][j];
        let c1 = a[1][j] * d;
        let c2 = a[2][j] * d * d * 0.5;
        let delta = b[0][j] - c0 - c1 - c2;
        let dv = b[1][j] * d - c1 - 2. * c2;
        let da = b[2][j] * d * d - 2. * c2;
        let c3 = 10. * delta - 4. * dv + 0.5 * da;
        let c4 = -15. * delta + 7. * dv - da;
        let c5 = 6. * delta - 3. * dv + 0.5 * da;
        out[0][j] = c0 + x * (c1 + x * (c2 + x * (c3 + x * (c4 + x * c5))));
        out[1][j] = (c1 + x * (2. * c2 + x * (3. * c3 + x * (4. * c4 + x * 5. * c5)))) / d;
        out[2][j] = (2. * c2 + x * (6. * c3 + x * (12. * c4 + x * 20. * c5))) / (d * d);
    }
    out
}
struct Reference {
    knots: Vec<Sample>,
    times: Vec<f64>,
    spans: Vec<f64>,
}
impl Reference {
    fn new(source: Row, rows: &[Row], spans: &[f64]) -> Self {
        let mut knots: Vec<Sample> = std::iter::once(source)
            .chain(rows.iter().copied())
            .map(|q| [q, [0.; 16], [0.; 16]])
            .collect();
        for i in 1..rows.len() {
            for j in 0..16 {
                let a = (knots[i][0][j] - knots[i - 1][0][j]) / spans[i - 1];
                let b = (knots[i + 1][0][j] - knots[i][0][j]) / spans[i];
                if a * b > 0. {
                    knots[i][1][j] = 2. * a * b / (a + b)
                }
            }
        }
        let mut times = vec![0.];
        for span in spans {
            times.push(times.last().unwrap() + span)
        }
        Self {
            knots,
            times,
            spans: spans.to_owned(),
        }
    }
    fn at(&self, t: f64) -> Sample {
        let t = t.clamp(0., *self.times.last().unwrap());
        let i = self
            .times
            .partition_point(|x| *x < t)
            .saturating_sub(1)
            .min(self.spans.len() - 1);
        polynomial(
            &self.knots[i],
            &self.knots[i + 1],
            self.spans[i],
            t - self.times[i],
        )
    }
}
fn reconstruct(
    curve: &Reference,
    join: Option<Sample>,
    offset: f64,
    blend: f64,
    duration: f64,
) -> Vec<Sample> {
    let goal = curve.at(offset + blend);
    let last = (duration * RATE).round() as usize;
    (0..=last)
        .map(|tick| {
            let t = tick as f64 / RATE;
            let u = (t - (duration - 1.)).clamp(0., 1.);
            let clock = if t <= duration - 1. {
                t
            } else {
                duration - 1. + u - u.powi(3) + 0.5 * u.powi(4)
            };
            let mut s = match join.as_ref() {
                Some(start) if clock < blend => polynomial(start, &goal, blend, clock),
                _ => curve.at(offset + clock),
            };
            let speed = 1. - 3. * u * u + 2. * u.powi(3);
            let accel = -6. * u + 6. * u * u;
            for j in 0..16 {
                s[2][j] = s[2][j] * speed * speed + s[1][j] * accel;
                s[1][j] *= speed
            }
            s
        })
        .collect()
}
fn validate(
    samples: &[Sample],
    chains: &[Chain; 2],
    vel: &Row,
    acc: f64,
    tip: f64,
    travel_limit: Option<f64>,
    cancelled: &dyn Fn() -> bool,
) -> Result<Vec<[Vec3; 2]>> {
    let mut speeds = [0.; 16];
    let mut travel = [0.; 2];
    let mut tips: Vec<[Vec3; 2]> = Vec::with_capacity(samples.len());
    for (i, [q, v, a]) in samples.iter().enumerate() {
        if i % 32 == 0 && cancelled() {
            return Err("Planning cancelled".into());
        }
        for j in 0..16 {
            if ![q[j], v[j], a[j]].into_iter().all(f64::is_finite) {
                return Err("Non-finite task trajectory".into());
            }
            let jaw = j == 7 || j == 15;
            if jaw && (v[j].abs() > 0.1 + 1e-6 || a[j].abs() > 0.2 + 1e-6) {
                return Err("Task gripper dynamics exceed reserved limit".into());
            }
            if !jaw {
                if v[j].abs() > vel[j] + 1e-9 || a[j].abs() > acc + 1e-9 {
                    return Err("Cartesian prefix exceeds controller joint limits".into());
                }
                if i > 0 {
                    let speed = (q[j] - samples[i - 1][0][j]) * RATE;
                    if speed.abs() > 0.05 + 1e-5
                        || (i > 1 && ((speed - speeds[j]) * RATE).abs() > 0.1 + 1e-4)
                    {
                        return Err("Sampled task dynamics failed".into());
                    }
                    speeds[j] = speed;
                }
            }
        }
        let mut hands = [Vec3::zeros(); 2];
        for side in 0..2 {
            let k = side * 8;
            let p = chains[side].forward(&q[k..k + 7])?;
            hands[side] = p.position + p.orientation * Vec3::new(0., 0., -0.145);
            if i > 0 {
                let dist = (hands[side] - tips[i - 1][side]).norm();
                travel[side] += dist;
                if dist * RATE > tip {
                    return Err("Cartesian prefix exceeds hand speed reserve".into());
                }
            }
        }
        tips.push(hands)
    }
    if travel_limit.is_some_and(|limit| travel.iter().any(|x| *x > limit)) {
        return Err("Sequential travel exceeds controller cycle budget".into());
    }
    Ok(tips)
}
pub fn retime(v: &Value) -> Result<Value> {
    retime_cancellable(v, &|| false)
}

pub(crate) fn retime_cancellable(v: &Value, cancelled: &dyn Fn() -> bool) -> Result<Value> {
    let source = row(&v["source"])?;
    let rows: Vec<Row> = serde_json::from_value(v["rows"].clone())?;
    if rows.is_empty() || rows.len() > 64 {
        return Err("Invalid solved waypoint count".into());
    }
    let xml = fs::read_to_string(v["urdf"].as_str().ok_or("Missing URDF")?)?;
    let chains = [
        Chain::from_urdf(&xml, "root", "left_gripper")?,
        Chain::from_urdf(&xml, "root", "right_gripper")?,
    ];
    if chains.iter().any(|c| c.names().len() != 7) {
        return Err("Unexpected robot joint layout".into());
    }
    let limits = &v["effective"];
    let joint = number(&limits["velocity"])?;
    let elbow = number(&limits["elbow"])?;
    let acc = number(&limits["acceleration"])?;
    let tip = number(&limits["tip"])?;
    if joint <= 0.
        || elbow <= 0.
        || acc <= 0.
        || tip <= 0.
        || joint > 0.05
        || acc > 0.1
        || tip > 0.01
        || elbow > joint
    {
        return Err("Invalid effective retiming limits".into());
    }
    let vel = array::from_fn(|j| {
        if j == 3 || j == 11 {
            elbow
        } else if j == 7 || j == 15 {
            0.1
        } else {
            joint
        }
    });
    let mut prev = source;
    let mut spans = Vec::new();
    for q in &rows {
        let mut span = 1. / RATE;
        for j in 0..16 {
            let delta = (q[j] - prev[j]).abs();
            let acceleration = if j == 7 || j == 15 { 0.2 } else { acc };
            span = span
                .max(2. * delta / vel[j])
                .max((6. * delta / acceleration).sqrt());
        }
        spans.push(span);
        prev = *q
    }
    let splice = &v["splice"];
    let join = if splice.is_null() {
        None
    } else {
        Some([row(&splice["q"])?, row(&splice["v"])?, row(&splice["a"])?])
    };
    let offset = if join.is_some() {
        number(&splice["elapsed"])?
    } else {
        0.
    };
    let mut blend = if join.is_some() { 1.0_f64 } else { 0. };
    let window = number(&v["window"])?;
    let lookahead = number(&v["lookahead"])?;
    if !(0.0..=24.0).contains(&window) || !(0.0..30.0).contains(&offset) || lookahead < 0. {
        return Err("Insufficient fresh time for a stopped Cartesian successor".into());
    }
    let travel = if v["travel_limit"].is_null() {
        None
    } else {
        Some(number(&v["travel_limit"])?)
    };
    for attempt in 0..10 {
        if cancelled() {
            return Err("Planning cancelled".into());
        }
        if spans.iter().sum::<f64>() > 3600. {
            return Err("Invalid continuous waypoint clock".into());
        }
        let requested = (blend + 2.)
            .max(lookahead + 2.)
            .max(spans.iter().sum::<f64>() - offset + 0.5);
        let duration = (window * RATE).floor().min((requested * RATE).ceil()) / RATE;
        if duration < 2. || (join.is_some() && blend + 1. >= duration) {
            return Err("Insufficient fresh time for a stopped Cartesian successor".into());
        }
        let samples = reconstruct(
            &Reference::new(source, &rows, &spans),
            join,
            offset,
            blend,
            duration,
        );
        match validate(&samples, &chains, &vel, acc, tip, travel, cancelled) {
            Ok(tips) => {
                if let Some(start) = join {
                    let curve = Reference::new(source, &rows, &spans);
                    let steps = (blend * RATE).ceil() as usize;
                    let mut last = start[0];
                    let mut positive = [false; 2];
                    let mut negative = [false; 2];
                    for tick in 0..=steps {
                        let sample = curve.at(offset + blend * tick as f64 / steps as f64)[0];
                        for (side, j) in [7, 15].into_iter().enumerate() {
                            let delta = sample[j] - last[j];
                            positive[side] |= delta > 1e-7;
                            negative[side] |= delta < -1e-7;
                            if positive[side] && negative[side] {
                                return Err("Continuous join would skip a gripper reversal".into());
                            }
                        }
                        last = sample;
                    }
                }
                let hands = tips
                    .iter()
                    .map(|s| s.map(|v| [v.x, v.y, v.z]))
                    .collect::<Vec<_>>();
                return Ok(
                    json!({"samples":samples,"hands":hands,"duration":duration,"blend":blend,"spans":spans}),
                );
            }
            Err(e) if attempt == 9 => return Err(e),
            Err(_) => {
                spans.iter_mut().for_each(|s| *s *= 1.4);
                blend *= 1.25;
            }
        }
    }
    unreachable!()
}
