//! One tmo-teleop session owned by a desktop or robot supervisor.
#[path = "axol_support/pipe.rs"]
mod pipe;

use anyhow::{bail, ensure, Context, Result};
use pipe::{Packet, EVENT, READY, RECORD};
use serde::Deserialize;
use std::{collections::VecDeque, io, sync::Arc, thread, time::{Duration, Instant}};
use tmo_teleop::{channels::{ChannelId, Channels, SendError}, ChannelEvent, ChannelSession, PeerConfig};
use tokio::sync::mpsc as asynchronous;

#[derive(Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct Profile {
    peer: PeerConfig,
}

#[derive(Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct CameraChannel {
    admission_ms: u64,
    retention_ms: u64,
    partial_timeout_ms: u64,
    keep_alive_ms: u32,
}

fn main() -> Result<()> {
    let profile_path = std::env::args_os().nth(1).context("expected local endpoint profile path")?;
    let profile: Profile = serde_json::from_slice(&std::fs::read(profile_path)?)?;
    let mut channels: Channels = serde_json::from_str(include_str!("axol_support/channels.json"))?;
    let mut keep_alive_ms = 1000;
    if let Some(value) = std::env::var_os("AXOL_QUIC_CAMERA_CHANNEL") {
        let settings: CameraChannel = serde_json::from_str(value.to_str().context("invalid camera settings")?)?;
        ensure!((100..=4000).contains(&settings.keep_alive_ms), "keepAliveMs outside 100..4000");
        keep_alive_ms = settings.keep_alive_ms;
        let video = channels.channels.iter_mut().find(|c| c.id.0 == 6).context("missing video channel")?;
        video.delivery.admission_ms = Some(settings.admission_ms);
        video.delivery.retention_ms = Some(settings.retention_ms);
        video.delivery.partial_timeout_ms = Some(settings.partial_timeout_ms);
    }
    channels.validate()?;
    // Set before starting Tokio or MsQuic worker threads.
    std::env::set_var("AXOL_MSQUIC_KEEP_ALIVE_MS", keep_alive_ms.to_string());
    run(profile, channels)
}

#[tokio::main]
async fn run(profile: Profile, channels: Channels) -> Result<()> {
    let limits = channels.channels.iter().map(|c| (c.id.0 as u16, c.delivery.max_message)).collect::<std::collections::BTreeMap<_,_>>();
    let mut session = ChannelSession::peer(profile.peer, channels).await?;

    let (incoming, mut input) = asynchronous::channel(2);
    thread::spawn(move || {
        let mut stdin = io::stdin().lock();
        loop {
            let packet = Packet::read(&mut stdin);
            let terminal = !matches!(packet, Ok(Some(_)));
            if incoming.blocking_send((Instant::now(),packet)).is_err() || terminal { break; }
        }
    });
    let (out, mut output) = asynchronous::channel::<Packet>(16);
    thread::spawn(move || {
        let mut stdout = io::stdout().lock();
        while let Some(packet) = output.blocking_recv() {
            if packet.write(&mut stdout).is_err() { break; }
        }
    });
    let result: Result<()> = async {
        out.try_send(Packet {kind: READY, channel: 0, recovery: false, payload: vec![]})?;
        let mut pending = VecDeque::<(u16, Instant, Arc<[u8]>, bool)>::new();
        let mut pending_bytes = 0usize;
        // Retain at most one additional received record while stdout catches up.
        // Outbound commands and authority keep running during this wait.
        let mut waiting_output: Option<Packet> = None;
        let mut output_deadline = tokio::time::Instant::now();
        let mut tick = tokio::time::interval(Duration::from_millis(1));
        tick.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);
        loop {
            tokio::select! {
                packet = input.recv(), if pending_bytes < 1024*1024 && pending.len() < 256 => {
                    let Some((received, packet)) = packet else { break };
                    let Some(packet) = packet? else { break };
                    ensure!(packet.kind == RECORD, "invalid supervisor packet type");
                    let limit = limits.get(&packet.channel).context("unregistered channel")?;
                    ensure!(packet.payload.len() <= *limit, "channel payload too large");
                    let channel = packet.channel;
                    if matches!(channel, 3 | 4 | 5) {
                        if let Some(index) = pending.iter().position(|p| p.0==channel) {
                            pending_bytes -= pending.remove(index).unwrap().2.len();
                        }
                    }
                    pending_bytes += packet.payload.len();
                    pending.push_back((channel, received, packet.payload.into(), packet.recovery));
                }
                _ = tick.tick(), if !pending.is_empty() => {
                    // Retry only the blocked lane. Preserve FIFO within each lane.
                    let mut blocked = 0u32;
                    for _ in 0..pending.len() {
                        let packet = pending.pop_front().unwrap();
                        let (channel, generated, ref bytes, recovery) = packet;
                        let mask = 1u32 << channel;
                        if blocked & mask != 0 {
                            pending.push_back(packet);
                            continue;
                        }
                        match session.send(ChannelId(u32::from(channel)), Arc::clone(bytes), generated, recovery) {
                            Ok(_) => pending_bytes -= bytes.len(),
                            Err(SendError::WouldBlock) => {
                                blocked |= mask;
                                pending.push_back(packet);
                            }
                            Err(error) => return Err(error.into()),
                        }
                    }
                }
                permit = out.reserve(), if waiting_output.is_some() => {
                    permit.context("supervisor output disconnected")?.send(waiting_output.take().unwrap());
                }
                _ = tokio::time::sleep_until(output_deadline), if waiting_output.is_some() => {
                    bail!("supervisor output stalled for 200 ms");
                }
                event = session.next_event(), if waiting_output.is_none() => {
                    let packet = match event {
                        Some(ChannelEvent::Received {channel, recovery, payload, ..}) =>
                            Packet {kind: RECORD, channel: channel.0.try_into()?, recovery, payload},
                        Some(ChannelEvent::Closed { .. }) | None => bail!("QUIC session closed"),
                        Some(other) => Packet {kind: EVENT, channel: 0, recovery: false, payload: serde_json::to_vec(&other)?},
                    };
                    match out.try_send(packet) {
                        Ok(()) => {}
                        Err(asynchronous::error::TrySendError::Full(packet)) => {
                            waiting_output = Some(packet);
                            output_deadline = tokio::time::Instant::now() + Duration::from_millis(200);
                        }
                        Err(asynchronous::error::TrySendError::Closed(_)) => bail!("supervisor output disconnected"),
                    }
                }
            }
        }
        Ok(())
    }.await;
    session.shutdown().await;
    result
}
