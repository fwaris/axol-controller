//! Jetson arm grant. Only the arm executor's private command pipe may start a grant.
use super::{Result, receive, send};
use serde_json::{Value, json};
use std::{
    collections::HashSet,
    io::{self, BufRead, BufReader},
    os::unix::net::{UnixListener, UnixStream},
    sync::{Arc, Mutex},
    thread,
    time::Duration,
};

fn now() -> f64 {
    // Linux CLOCK_MONOTONIC, the same epoch as Python time.monotonic().
    unsafe extern "C" {
        fn clock_gettime(id: i32, tp: *mut [i64; 2]) -> i32;
    }
    let mut ts = [0; 2];
    assert_eq!(unsafe { clock_gettime(1, &mut ts) }, 0);
    ts[0] as f64 + ts[1] as f64 * 1e-9
}

use super::motion_guard::{MotionTick, TrackingSample};
use serde::{Deserialize, Serialize};

#[derive(Deserialize)]
#[serde(tag = "op", rename_all = "snake_case")]
enum Command {
    Owner {
        generation: Option<String>,
    },
    Begin {
        message: GrantInput,
    },
    Stop {
        reason: Option<String>,
    },
    State,
    Tracking {
        sample: TrackingSample,
    },
    MotionTick {
        tick: MotionTick,
    },
    ControlRenewal {
        kind: RenewalCommand,
        sequence: Option<u64>,
        generation: String,
        epoch: u64,
        current_epoch: u64,
        message: GrantInput,
    },
}

#[derive(Deserialize)]
#[serde(rename_all = "snake_case")]
enum RenewalCommand {
    Status,
    TaskPredict,
    TaskObserve,
}

#[derive(Deserialize)]
struct GrantInput {
    authority_id: String,
    authority_epoch: u64,
    epoch: Option<u64>,
    can_move: bool,
    age_ms: f64,
    authority_deadline: f64,
}

#[derive(Clone, Copy, Serialize)]
#[serde(rename_all = "snake_case")]
enum Outcome {
    Clock,
    Inactive,
    Stale,
    Expired,
    Revoked,
    ExpiredPacket,
    Superseded,
    Renewed,
}

type Key = (String, u64);
fn key(v: &GrantInput) -> Result<Key> {
    let id = v.authority_id.as_str();
    if id.len() != 36
        || !id.bytes().enumerate().all(|(i, c)| {
            if [8, 13, 18, 23].contains(&i) {
                c == b'-'
            } else {
                c.is_ascii_digit() || (b'a'..=b'f').contains(&c)
            }
        })
    {
        return Err("invalid grant ID".into());
    }
    Ok((id.into(), v.authority_epoch))
}
#[derive(Default)]
struct Gate {
    generation: Option<String>,
    serial: u64,
    connected: bool,
    budget: f64,
    active: Option<(Key, f64)>,
    retired: HashSet<Key>,
    trace: Value,
    reason: Option<String>,
    last_accept: Option<f64>,
}
impl Gate {
    fn clear(&mut self, reason: Option<&str>) {
        if let Some((key, _)) = self.active.take() {
            self.retired.insert(key);
        }
        if self.reason.is_none() {
            self.reason = reason.map(str::to_owned)
        }
    }
    fn valid_deadline(&self, v: &GrantInput, t: f64) -> Result<f64> {
        let age = v.age_ms / 1000.;
        let d = v.authority_deadline;
        if age < 0. || d <= t || d - t + age > self.budget + 1e-9 {
            return Err("expired or out-of-budget authority deadline".into());
        }
        Ok(d)
    }
    fn start(&mut self, v: &GrantInput, t: f64) -> Result<()> {
        let id = key(v)?;
        let d = self.valid_deadline(v, t)?;
        if !self.connected
            || self.retired.contains(&id)
            || v.epoch != Some(id.1)
            || !v.can_move
            || v.age_ms > 100.
        {
            return Err("fresh authorized Start required".into());
        }
        if let Some((current, old)) = &self.active {
            if *current == id && t >= *old {
                return Err("expired grant requires a fresh Start".into());
            }
            if *current != id {
                self.clear(None)
            }
        }
        self.active = Some((id, d));
        self.last_accept = Some(t);
        self.trace = Value::Null;
        self.reason = None;
        Ok(())
    }
    fn renew(&mut self, v: &GrantInput, t: f64) -> Result<Outcome> {
        let id = key(v)?;
        let fresh = v.can_move && (0.0..=self.budget * 1000.0).contains(&v.age_ms);
        if !fresh {
            self.retired.insert(id.clone());
        }
        let Some((k, d)) = &self.active else {
            return Ok(Outcome::Inactive);
        };
        if *k != id {
            return Ok(Outcome::Stale);
        }
        if t >= *d {
            self.clear(None);
            return Ok(Outcome::Expired);
        }
        if !fresh {
            self.clear(Some("Movement authority revoked by controller"));
            return Ok(Outcome::Revoked);
        }
        let Ok(next) = self.valid_deadline(v, t) else {
            return Ok(Outcome::ExpiredPacket);
        };
        if next <= *d {
            return Ok(Outcome::Superseded);
        }
        self.active = Some((id, next));
        self.last_accept = Some(t);
        Ok(Outcome::Renewed)
    }
    fn command(&mut self, c: Value) -> Result<Value> {
        let t = now();
        match serde_json::from_value::<Command>(c)? {
            Command::Owner { generation } => {
                self.clear(None);
                self.serial += 1;
                self.connected = false;
                self.generation = generation;
                self.retired.clear();
            }
            Command::Begin { message } => self.start(&message, t)?,
            Command::Stop { reason } => self.clear(reason.as_deref()),
            Command::ControlRenewal {
                kind,
                sequence,
                generation,
                epoch,
                current_epoch,
                message,
            } => {
                let eligible = match kind {
                    RenewalCommand::Status
                    | RenewalCommand::TaskPredict
                    | RenewalCommand::TaskObserve => {
                        self.connected
                            && self.active.is_some()
                            && epoch == current_epoch
                            && self.generation.as_ref() == Some(&generation)
                            && message.can_move
                    }
                };
                if !eligible {
                    return Ok(json!(Outcome::Inactive));
                }
                self.valid_deadline(&message, t)?;
                let outcome = self.renew(&message, t)?;
                if matches!(outcome, Outcome::Renewed) {
                    self.trace = json!({"renewal_source":"control","sequence":sequence,"outcome":outcome,
                        "rust_checked_s":t,"ui_age_ms":message.age_ms,
                        "deadline_remaining_ms":(message.authority_deadline-t)*1000.});
                }
                return Ok(json!(outcome));
            }
            Command::MotionTick { tick } => {
                let expired = self.active.as_ref().is_none_or(|(_, d)| t >= *d);
                let failure = self.reason.clone().unwrap_or_else(|| {
                    format!(
                        "Remote movement authority expired; {} ms budget",
                        (1000. * self.budget).round()
                    )
                });
                let decision = tick.evaluate(expired.then_some(failure.as_str()));
                let diagnostics = if expired {
                    let mut fields = self.trace.as_object().cloned().unwrap_or_default();
                    fields.insert("channel_connected".into(), json!(self.connected));
                    if let Some(last) = self.last_accept {
                        fields.insert("last_renewal_age_ms".into(), json!((t - last) * 1000.));
                    }
                    Some(fields)
                } else {
                    None
                };
                return Ok(json!({"pause":decision,"expiry":diagnostics}));
            }
            Command::Tracking { sample } => return Ok(json!(sample.check()?)),
            Command::State => {
                return Ok(
                    json!({"connected":self.connected,"active":self.active.is_some(),
                "expired":self.active.as_ref().is_none_or(|(_,d)|t>=*d),"reason":self.reason,
                "trace":self.trace,"last_accept":self.last_accept}),
                );
            }
        }
        Ok(Value::Null)
    }
}
type Shared = Arc<Mutex<Gate>>;
fn peer(mut socket: UnixStream, gate: Shared, token: &str) -> Result<()> {
    socket.set_read_timeout(Some(Duration::from_secs(3)))?;
    socket.set_write_timeout(Some(Duration::from_secs(1)))?;
    let mut input = BufReader::new(socket.try_clone()?);
    let hello = receive(&mut input)?;
    let generation = hello["generation"].as_str().ok_or("missing generation")?;
    let (serial, budget) = {
        let mut g = gate.lock().unwrap();
        if hello["kind"] != "authority_hello"
            || hello["version"] != 1
            || hello["token"] != token
            || g.connected
            || g.generation.as_deref() != Some(generation)
        {
            return Err("invalid authority handshake".into());
        }
        g.serial += 1;
        g.connected = true;
        (g.serial, g.budget)
    };
    let result = (|| -> Result<()> {
        send(
            &mut socket,
            json!({"kind":"authority_hello","version":1,"generation":generation,"budget_ms":(budget*1000.).round() as u64,"server_time":now()}),
        )?;
        socket.set_read_timeout(None)?;
        // Ack congestion must never prevent the receiver from checking a newer grant.
        let (acks, receiver) = std::sync::mpsc::sync_channel::<Value>(1);
        let mut writer = socket.try_clone()?;
        thread::spawn(move || {
            for ack in receiver {
                if send(&mut writer, ack).is_err() {
                    let _ = writer.shutdown(std::net::Shutdown::Both);
                    break;
                }
            }
        });
        let mut sequence = 0;
        let mut previous = None;
        loop {
            let v = receive(&mut input)?;
            let seq = v["sequence"].as_u64().ok_or("missing sequence")?;
            let t = now();
            let outcome = {
                let mut g = gate.lock().unwrap();
                if g.serial != serial
                    || v["generation"] != generation
                    || seq <= sequence
                    || v["kind"] != "authority"
                    || v["version"] != 1
                {
                    return Err("stale authority session".into());
                }
                let accepted = now();
                let outcome = if v["authority_id"].is_null() {
                    Outcome::Clock
                } else {
                    g.renew(&serde_json::from_value(v.clone())?, accepted)?
                };
                if matches!(outcome, Outcome::Renewed) {
                    g.trace = json!({"renewal_source":"heartbeat","sequence":seq,"outcome":outcome,"sender_unix_ms":v["sender_unix_ms"],"sender_gap_ms":v["sender_gap_ms"],"ui_age_ms":v["age_ms"],"rust_received_s":t,"rust_checked_s":accepted,"bridge_received_s":v["bridge_received_s"],"receive_gap_ms":previous.map(|p:f64|(t-p)*1000.),"deadline_remaining_ms":g.active.as_ref().map(|(_,d)|(d-accepted)*1000.)});
                }
                outcome
            };
            previous = Some(t);
            sequence = seq;
            let ack = json!({"kind":"authority_ack","version":1,"generation":generation,"sequence":seq,"outcome":outcome,"server_time":now()});
            if let Err(std::sync::mpsc::TrySendError::Disconnected(_)) = acks.try_send(ack) {
                return Err("authority reply channel closed".into());
            }
        }
    })();
    let mut g = gate.lock().unwrap();
    if g.serial == serial {
        g.connected = false;
        g.clear(Some("Remote authority channel disconnected; hold retained"))
    }
    result
}

pub(super) fn run() -> Result<()> {
    let mut input = io::stdin().lock();
    let mut output = io::stdout().lock();
    let init = receive(&mut input)?;
    if init["protocol_version"].as_u64() != Some(2) {
        return Err("incompatible motion guard protocol; redeploy controller bundle".into());
    }
    let budget = init["budget_ms"]
        .as_u64()
        .filter(|n| (100..=2000).contains(n))
        .ok_or("invalid authority budget")?;
    let token = Arc::new(
        init["token"]
            .as_str()
            .filter(|s| !s.is_empty())
            .ok_or("arm token required")?
            .to_owned(),
    );
    let listener = UnixListener::bind(std::env::var("AXOL_AUTHORITY_SOCKET")?)?;
    let state = Arc::new(Mutex::new(Gate {
        budget: budget as f64 / 1000.,
        ..Gate::default()
    }));
    let receivers = state.clone();
    thread::spawn(move || {
        for socket in listener.incoming().map_while(std::result::Result::ok) {
            let g = receivers.clone();
            let token = token.clone();
            thread::spawn(move || {
                let _ = peer(socket, g, &token);
            });
        }
    });
    send(&mut output, json!({"ok":true,"value":2}))?;
    while !input.fill_buf()?.is_empty() {
        let command = receive(&mut input)?;
        let reply = match state.lock().unwrap().command(command) {
            Ok(data) => json!({"ok":true,"value":data}),
            Err(e) => json!({"ok":false,"error":e.to_string()}),
        };
        send(&mut output, reply)?;
    }
    Ok(())
}
