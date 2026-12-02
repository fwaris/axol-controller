//! Local numerical worker. The SDK adapter supplies calibrated FK and owns acceptance.
use serde_json::{Value, json};
use std::error::Error;
use std::io::{self, BufRead, Read, Write};

type Result<T> = std::result::Result<T, Box<dyn Error>>;
type Joints = [f64; 14];

fn receive(input: &mut impl BufRead) -> Result<Value> {
    let mut bytes = Vec::new();
    input.take(8193).read_until(b'\n', &mut bytes)?;
    if bytes.len() > 8192 || bytes.last() != Some(&b'\n') {
        return Err("Incomplete or oversized worker request".into());
    }
    Ok(serde_json::from_slice(&bytes)?)
}

fn send(out: &mut impl Write, value: Value) -> Result<()> {
    writeln!(out, "{value}")?;
    out.flush()?;
    Ok(())
}

struct Timing {
    velocity: Joints,
    acceleration: f64,
    tip: f64,
    rate: u32,
    stage_ticks: u32,
    total_ticks: u32,
    used: u32,
}

fn positive(value: &Value, key: &str) -> Result<f64> {
    Ok(value[key]
        .as_f64()
        .filter(|x| x.is_finite() && *x > 0.)
        .ok_or("Invalid timing limit")?)
}

impl Timing {
    fn new(request: &Value) -> Result<Self> {
        let mut velocity = [positive(request, "velocity")?; 14];
        for index in [3, 10] {
            velocity[index] = positive(request, "elbow")?.min(velocity[index]);
        }
        let rate = request["rate"]
            .as_u64()
            .filter(|n| (1..=120).contains(n))
            .ok_or("Invalid rate")? as u32;
        let stage_ticks = request["stage_ticks"]
            .as_u64()
            .filter(|n| (1..=18000).contains(n))
            .ok_or("Invalid stage budget")? as u32;
        let total_ticks = request["total_ticks"]
            .as_u64()
            .filter(|n| (1..=72000).contains(n))
            .ok_or("Invalid total budget")? as u32;
        Ok(Self {
            velocity,
            acceleration: positive(request, "acceleration")?,
            tip: positive(request, "tip")?,
            rate,
            stage_ticks,
            total_ticks,
            used: 0,
        })
    }

    fn segment(
        &mut self,
        a: Joints,
        b: Joints,
        input: &mut impl BufRead,
        out: &mut impl Write,
        depth: u32,
    ) -> Result<()> {
        let rate = f64::from(self.rate);
        // A half-cosine velocity ramp joins constant-speed travel with zero
        // acceleration at each boundary. All joints use the same path phase.
        let mut cruise_time = 1. / rate;
        let mut acceleration_time_squared: f64 = 0.;
        for i in 0..14 {
            let distance = (b[i] - a[i]).abs();
            cruise_time = cruise_time.max(distance / self.velocity[i]);
            acceleration_time_squared = acceleration_time_squared
                .max(std::f64::consts::FRAC_PI_2 * distance / self.acceleration);
        }
        cruise_time = cruise_time.max(acceleration_time_squared.sqrt());
        let ramp_time = acceleration_time_squared / cruise_time;
        let mut duration = cruise_time + ramp_time;
        let ramp = (ramp_time / duration).min(0.5);
        for _ in 0..12 {
            let count = (duration * rate).ceil();
            if !count.is_finite() || count > f64::from(self.total_ticks - self.used) || depth > 16 {
                return Err("Pose exceeds its timing budget".into());
            }
            let ticks = count as u32;
            if ticks > self.stage_ticks {
                let middle = std::array::from_fn(|i| (a[i] + b[i]) * 0.5);
                self.segment(a, middle, input, out, depth + 1)?;
                return self.segment(middle, b, input, out, depth + 1);
            }
            send(out, json!({"candidate_ticks":ticks}))?;
            let mut bytes = Vec::with_capacity((ticks as usize + 1) * 14 * 8);
            for tick in 0..=ticks {
                let t = f64::from(tick) / f64::from(ticks);
                let ramp_distance = |u: f64| {
                    (u - ramp / std::f64::consts::PI * (std::f64::consts::PI * u / ramp).sin())
                        / (2. * (1. - ramp))
                };
                let phase = if t < ramp {
                    ramp_distance(t)
                } else if t > 1. - ramp {
                    1. - ramp_distance(1. - t)
                } else {
                    (t - 0.5 * ramp) / (1. - ramp)
                };
                for i in 0..14 {
                    let q = if tick == ticks {
                        b[i]
                    } else {
                        a[i] + phase * (b[i] - a[i])
                    };
                    bytes.extend_from_slice(&q.to_le_bytes());
                }
            }
            out.write_all(&bytes)?;
            out.flush()?;
            let reply = receive(input)?;
            let speed = reply["peak_tip"]
                .as_f64()
                .filter(|s| s.is_finite() && *s >= 0.)
                .ok_or("Invalid FK response")?;
            if speed <= self.tip + 1e-10 {
                self.used += ticks;
                return send(out, json!({"accepted_end_tick":self.used}));
            }
            duration = f64::from(ticks) / rate * speed / self.tip * 1.001;
        }
        Err("Cannot satisfy hand-speed limit".into())
    }
}

fn run() -> Result<()> {
    let mut input = io::stdin().lock();
    let mut out = io::BufWriter::new(io::stdout().lock());
    let setup = receive(&mut input)?;
    if setup["version"] != 1 || setup["mode"] != "named_pose" {
        return Err("Unsupported Jetson planner contract".into());
    }
    let mut timing = Timing::new(&setup)?;
    send(&mut out, json!({"ready":"named_pose","version":1}))?;
    if std::env::args().nth(1).as_deref() == Some("--probe") {
        return Ok(());
    }
    let pose = receive(&mut input)?;
    let a: Joints = serde_json::from_value(pose["start"].clone())?;
    let b: Joints = serde_json::from_value(pose["goal"].clone())?;
    timing.segment(a, b, &mut input, &mut out, 0)?;
    send(&mut out, json!({"complete":true}))
}

fn main() {
    if let Err(error) = run() {
        eprintln!("{error}");
        std::process::exit(1);
    }
}
