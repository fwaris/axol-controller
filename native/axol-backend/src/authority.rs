use std::{sync::Mutex, time::Duration};
use tokio::sync::Notify;
use tokio::time::{MissedTickBehavior, interval};

// The managed transport adapter owns the handle and serializes all grant changes.
// An empty handle cannot authorize a move. The request UUID also serves as the
// wire grant ID, so another request cannot inherit the autonomous heartbeat.
#[derive(Default)]
struct PoseLease {
    request: Option<[u8; 16]>,
    plan: Option<[u8; 16]>,
    started: bool,
}

#[derive(Default)]
struct Authority {
    pose: Mutex<PoseLease>,
    wake: Notify,
}

#[unsafe(no_mangle)]
pub extern "C" fn axol_pose_lease_new() -> *mut std::ffi::c_void {
    Box::into_raw(Box::new(Authority::default())).cast()
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn axol_pose_lease_free(handle: *mut std::ffi::c_void) {
    unsafe { drop(Box::from_raw(handle.cast::<Authority>())) }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn axol_pose_lease_reset(handle: *mut std::ffi::c_void, request: &[u8; 16]) {
    let authority = unsafe { &*handle.cast::<Authority>() };
    let mut lease = authority.pose.lock().unwrap();
    lease.request = (*request != [0; 16]).then_some(*request);
    lease.plan = None;
    lease.started = false;
    if lease.request.is_none() {
        authority.wake.notify_one();
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn axol_pose_lease_matches(
    handle: *mut std::ffi::c_void,
    request: &[u8; 16],
) -> i32 {
    let lease = unsafe { &*handle.cast::<Authority>() }.pose.lock().unwrap();
    i32::from(lease.request == Some(*request))
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn axol_pose_lease_plan(
    handle: *mut std::ffi::c_void,
    request: &[u8; 16],
    plan: &[u8; 16],
    bind: i32,
) -> i32 {
    let authority = unsafe { &*handle.cast::<Authority>() };
    let mut lease = authority.pose.lock().unwrap();
    if lease.request != Some(*request) || *plan == [0; 16] {
        return 0;
    }
    if bind != 0 && lease.plan.is_none() {
        lease.plan = Some(*plan);
    }
    i32::from(lease.plan == Some(*plan))
}

// The command acknowledgement may still show the pre-planning hold. Once the
// robot has entered planning or execution, returning to hold ends this grant.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn axol_pose_lease_active(handle: *mut std::ffi::c_void, active: i32) -> i32 {
    let authority = unsafe { &*handle.cast::<Authority>() };
    let mut lease = authority.pose.lock().unwrap();
    if active != 0 {
        lease.started = true;
    }
    i32::from(lease.request.is_some() && (active != 0 || !lease.started))
}

// Receive UUIDs in network byte order for the wire representation. The lease key
// is passed separately in the host Guid layout used by the other lease calls.
fn wire_uuid(bytes: &[u8; 16]) -> String {
    let id = u128::from_be_bytes(*bytes);
    format!(
        "{:08x}-{:04x}-{:04x}-{:04x}-{:012x}",
        id >> 96,
        (id >> 80) as u16,
        (id >> 64) as u16,
        (id >> 48) as u16,
        id & 0xffffffffffff
    )
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn axol_pose_heartbeat(
    handle: *mut std::ffi::c_void,
    request: &[u8; 16],
    wire_request: &[u8; 16],
    generation: &[u8; 16],
    epoch: i64,
    sequence: i64,
    deadline: f64,
    gap_ms: f64,
    output: *mut u8,
    capacity: usize,
) -> i32 {
    let lease = unsafe { &*handle.cast::<Authority>() }.pose.lock().unwrap();
    if lease.request != Some(*request)
        || !deadline.is_finite()
        || deadline <= 0.0
        || !gap_ms.is_finite()
        || gap_ms < 0.0
        || sequence < 1
        || output.is_null()
    {
        return -1;
    }
    let data = serde_json::json!({
        "version": 1, "kind": "authority", "authority_id": wire_uuid(wire_request),
        "generation": wire_uuid(generation), "authority_epoch": epoch, "sequence": sequence,
        "sender_unix_ms": std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).unwrap_or_default().as_millis() as u64,
        "authority_deadline": deadline, "can_move": true, "age_ms": 0, "sender_gap_ms": gap_ms
    })
    .to_string();
    if data.len() > capacity {
        return -1;
    }
    unsafe {
        std::ptr::copy_nonoverlapping(data.as_ptr(), output, data.len());
    }
    data.len() as i32
}

// Runs on its own dedicated host thread. A delayed write never queues catch-up
// packets. A callback stops the loop on cancellation or transport failure.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn axol_authority_run(
    handle: *mut std::ffi::c_void,
    period_ms: u32,
    send: extern "C" fn(i64) -> i32,
) -> i32 {
    if period_ms == 0 {
        return -1;
    }
    let Ok(runtime) = tokio::runtime::Builder::new_current_thread()
        .enable_time()
        .build()
    else {
        return -1;
    };
    let authority = unsafe { &*handle.cast::<Authority>() };
    runtime.block_on(async {
        let mut timer = interval(Duration::from_millis(period_ms.into()));
        timer.set_missed_tick_behavior(MissedTickBehavior::Skip);
        for sequence in 1..i64::MAX {
            tokio::select! {
                biased;
                _ = authority.wake.notified() => {},
                _ = timer.tick() => {},
            }
            if send(sequence) == 0 {
                break;
            }
        }
    });
    0
}
