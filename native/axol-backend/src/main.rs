mod basic;
mod preview;
use axol_camera::{retime, solved};

use fsik::{
    geometry::{Chain, Vec3},
    trajectory::{self, Timing},
};
use reqwest::{
    Url,
    blocking::{Client, Response, multipart},
    redirect::Policy,
};
use serde_json::{Value, json};
use sha2::{Digest, Sha256};
use std::{
    error::Error,
    fs,
    io::Read,
    path::Path,
    time::{Duration, Instant},
};

type Result<T> = std::result::Result<T, Box<dyn Error>>;

fn load(path: &Path, name: &str) -> Result<Value> {
    Ok(serde_json::from_slice(&fs::read(path.join(name))?)?)
}

fn text<'a>(value: &'a Value, key: &str) -> Result<&'a str> {
    value[key]
        .as_str()
        .ok_or_else(|| format!("Missing {key}").into())
}

fn row(value: &Value, width: usize) -> Result<Vec<f64>> {
    let numbers: Vec<f64> = serde_json::from_value(value.clone())?;
    if numbers.len() != width || numbers.iter().any(|n| !n.is_finite()) {
        return Err(format!("Expected {width} finite numbers").into());
    }
    Ok(numbers)
}

fn response_json(response: Response) -> Result<Value> {
    let mut bytes = Vec::new();
    let status = response.status();
    response.take(262145).read_to_end(&mut bytes)?;
    if bytes.len() > 262144 {
        return Err("Oversized model server reply".into());
    }
    if !status.is_success() {
        let detail = serde_json::from_slice::<Value>(&bytes)
            .ok()
            .and_then(|v| v.get("error").cloned());
        let message = match detail {
            Some(Value::String(s)) => s,
            Some(v) if !v.is_null() => v.to_string(),
            _ => String::from_utf8_lossy(&bytes).into_owned(),
        };
        return Err(format!(
            "vLLM returned {status}: {}",
            message.chars().take(800).collect::<String>()
        )
        .into());
    }
    Ok(serde_json::from_slice(&bytes)?)
}

fn actions(action: &Value, width: usize) -> Result<Vec<Vec<f64>>> {
    if let Some(rows) = action.as_array() {
        if rows.len() != 32 {
            return Err("Expected 32 action rows".into());
        }
        return rows.iter().map(|r| row(r, width)).collect();
    }
    if action["shape"] != json!([32, width]) && action["shape"] != json!([1, 32, width]) {
        return Err("Unexpected policy output shape".into());
    }
    fn flatten(v: &Value, flat: &mut Vec<f64>) -> Result<()> {
        if let Some(a) = v.as_array() {
            for x in a {
                flatten(x, flat)?;
            }
        } else {
            flat.push(v.as_f64().ok_or("Non-numeric action")?);
        }
        Ok(())
    }
    let mut flat = Vec::new();
    flatten(&action["data"], &mut flat)?;
    if flat.len() != 32 * width {
        return Err("Unexpected flattened policy action length".into());
    }
    Ok(flat.chunks_exact(width).map(|r| r.to_vec()).collect())
}

fn predict(
    client: &Client,
    image: Vec<u8>,
    input: &Value,
    serving: &Value,
) -> Result<Vec<Vec<f64>>> {
    let width = match serving["extra_params"]["raw_action_dim"].as_u64() {
        Some(16) => 16,
        Some(20) => 20,
        _ => return Err("Invalid policy action width".into()),
    };
    row(&serving["extra_params"]["axol_state"], width)?;
    let url = Url::parse(text(input, "endpoint")?)?;
    if url.scheme() != "http"
        || !matches!(url.host_str(), Some("127.0.0.1" | "localhost" | "[::1]"))
        || url.path() != "/"
        || url.query().is_some()
        || url.fragment().is_some()
        || !url.username().is_empty()
        || url.password().is_some()
    {
        return Err("Expected loopback HTTP base URL".into());
    }

    let millis = |name: &str| {
        input[name]
            .as_u64()
            .filter(|v| *v > 0 && *v <= i32::MAX as u64)
            .map(Duration::from_millis)
            .ok_or_else(|| format!("Missing or invalid controller setting: {name}"))
    };
    let timeout = millis("timeout_ms")?;
    let poll = millis("poll_ms")?;
    if poll > timeout {
        return Err("Polling interval exceeds inference budget".into());
    }
    let deadline = Instant::now() + timeout;
    let budget = || {
        deadline
            .checked_duration_since(Instant::now())
            .ok_or("Inference deadline elapsed")
    };
    let get = |path: &str| -> Result<Value> {
        response_json(client.get(url.join(path)?).timeout(budget()?).send()?)
    };
    let model = text(serving, "model")?;
    let models = get("/v1/models")?;
    if !models["data"]
        .as_array()
        .is_some_and(|a| a.iter().any(|m| m["id"] == model))
    {
        return Err("Recorded model is unavailable".into());
    }
    if !serving["contract"].is_null() {
        let contract = get("/v1/axol/contract")?;
        if contract["version"] != 1
            || contract["model"] != model
            || contract["contract"] != serving["contract"]
        {
            return Err("Served contract differs from recording".into());
        }
    }
    let mut form = multipart::Form::new()
        .text("model", model.to_owned())
        .text("prompt", text(serving, "prompt")?.to_owned())
        .text("extra_params", serving["extra_params"].to_string());
    for (key, source) in [("num_frames", "frames"), ("fps", "fps")] {
        let value = input[source]
            .as_u64()
            .filter(|n| *n > 0)
            .ok_or("Missing controller model dimensions")?;
        form = form.text(key, value.to_string());
    }
    form = form.text("size", text(input, "size")?.to_owned());
    for key in [
        "num_inference_steps",
        "guidance_scale",
        "flow_shift",
        "seed",
    ] {
        let value = serving["extra_params"][key]
            .as_number()
            .ok_or("Missing model sampling parameter")?;
        form = form.text(key, value.to_string());
    }
    let image = multipart::Part::bytes(image)
        .file_name("observation.png")
        .mime_str("image/png")?;
    let mut job = response_json(
        client
            .post(url.join("/v1/videos")?)
            .multipart(form.part("input_reference", image))
            .timeout(budget()?)
            .send()?,
    )?;
    let id = text(&job, "id")?.to_owned();
    if id.is_empty()
        || id.len() > 200
        || id == "."
        || id == ".."
        || !id
            .bytes()
            .all(|b| b.is_ascii_alphanumeric() || b"._-".contains(&b))
    {
        return Err("Invalid job identifier".into());
    }
    loop {
        if job["id"] != id || job["model"] != model {
            return Err("Job identity changed".into());
        }
        match text(&job, "status")? {
            "completed" => return actions(&job["action"], width),
            "queued" | "pending" | "running" | "in_progress" => {
                std::thread::sleep(poll.min(budget()?));
                job = get(&format!("/v1/videos/{id}"))?;
            }
            status => return Err(format!("Policy job ended with {status}").into()),
        }
    }
}

fn replay(
    client: &Client,
    dir: &Path,
    model: &Path,
    live: bool,
    trace: bool,
    timing: &Value,
) -> Result<Value> {
    let mut input = load(dir, "input.json")?;
    let serving = load(dir, "serving-input.json")?;
    if live {
        let extra = &serving["extra_params"];
        let dimensions = extra["image_size"]
            .as_array()
            .ok_or("Missing recorded model dimensions")?;
        if dimensions.len() != 4 {
            return Err("Invalid recorded model dimensions".into());
        }
        let positive = |n: &Value| {
            n.as_f64()
                .filter(|x| x.is_finite() && *x >= 1. && x.fract() == 0. && *x < u32::MAX as f64)
                .map(|x| x as u32)
                .ok_or("Invalid recorded model dimension")
        };
        input["endpoint"] = timing["endpoint"].clone();
        input["size"] = json!(format!(
            "{}x{}",
            positive(&dimensions[1])?,
            positive(&dimensions[0])?
        ));
        input["frames"] = json!(1 + u64::from(positive(&extra["action_chunk_size"])?));
        input["fps"] = json!(positive(&serving["contract"]["fps"])?);
        input["timeout_ms"] = timing["timeout_ms"].clone();
        input["poll_ms"] = timing["poll_ms"].clone();
    }
    let observation = &input["observation"];
    let observed_id = text(observation, "id")?;
    if serving["contract"]["representation"] != "axol_cartesian_tools_v1"
        || serving["extra_params"]["axol_observation_id"] != observed_id
    {
        return Err("Expected a bound Cartesian recording".into());
    }
    let bytes = fs::read(model)?;
    let identity = format!("{:x}", Sha256::digest(&bytes));
    if observation["model_id"] != identity {
        return Err("Observation geometry mismatch".into());
    }
    let contract = &serving["contract"];
    let tip = contract["tool_frames"]
        .get(0)
        .and_then(Value::as_str)
        .ok_or("Missing left tool frame")?;
    let chain = Chain::from_urdf(
        std::str::from_utf8(&bytes)?,
        text(contract, "root_frame")?,
        tip,
    )?;
    let state = row(&observation["state"], 16)?;
    let seed = &state[..7];
    let began = Instant::now();
    let rows = if live {
        predict(
            client,
            fs::read(dir.join("prepared.png"))?,
            &input,
            &serving,
        )?
    } else {
        let p = load(dir, "prediction.json")?;
        let binding = &p["cartesian"];
        if binding["observation_id"] != observed_id
            || binding["geometry_id"] != identity
            || binding["contract_id"] != serving["extra_params"]["axol_contract_id"]
            || p["measured_state"] != observation["state"]
        {
            return Err("Recorded prediction binding mismatch".into());
        }
        actions(&binding["actions"], 20)?
    };
    let policy_ms = began.elapsed().as_secs_f64() * 1000.;
    let start = Instant::now();
    let pose = chain.forward(seed)?;
    let delta = pose.orientation * Vec3::new(rows[0][0], rows[0][1], rows[0][2]);
    let settings = &timing["planner"];
    let positive = |name: &str| {
        settings[name]
            .as_f64()
            .filter(|x| x.is_finite() && *x > 0.)
            .ok_or_else(|| format!("Missing or invalid {name}"))
    };
    let integer = |name: &str| {
        settings[name]
            .as_u64()
            .ok_or_else(|| format!("Missing or invalid {name}"))
    };
    let limits = trajectory::Limits {
        rate: integer("SampleRateHz")?.try_into()?,
        velocity: positive("JointVelocity")?,
        acceleration: positive("JointAcceleration")?,
        tip_speed: positive("TipSpeed")?,
        duration: positive("MaxDurationSeconds")?,
    };
    let continuity = trajectory::Continuity {
        radius: positive("ContinuityRadius")?,
        depth: integer("SubdivisionDepth")?.try_into()?,
        max_points: integer("MaxWaypoints")?.try_into()?,
    };
    if limits.rate == 0
        || limits.duration * f64::from(limits.rate) > 1_000_000.
        || !(2..=1_000_000).contains(&continuity.max_points)
    {
        return Err("Preview exceeds supported trajectory capacity".into());
    }
    let waypoints = trajectory::waypoints(&chain, seed, delta, continuity)
        .map_err(|e| format!("Translation rejected: {e:?}"))?;
    let path = trajectory::retime(&chain, &waypoints, limits, Timing::Continuous)
        .map_err(|e| format!("Retiming rejected: {e:?}"))?;
    let planning_ms = start.elapsed().as_secs_f64() * 1000.;
    Ok(
        json!({"observation_id":observed_id,"policy_source":if live {"vllm"} else {"recorded"},
       "preview":"First left tool translation, holding observed orientation","delta_m":delta.as_slice(),
       "path":if trace {Some(&path.samples)} else {None},"seed":seed,"sample_count":path.samples.len(),"duration_s":path.duration,"final_joints":path.samples.last(),
       "policy_ms":policy_ms,"planning_ms":planning_ms}),
    )
}

/// Only the owning desktop can open the server end of this local pipe.
#[cfg(windows)]
fn serve(client: &Client, name: &str) -> Result<()> {
    use std::io::{BufRead, BufReader, Write};
    if name.len() != 32 || !name.bytes().all(|c| c.is_ascii_hexdigit()) {
        return Err("Invalid desktop session identifier".into());
    }
    let mut pipe = fs::OpenOptions::new()
        .read(true)
        .write(true)
        .open(format!(r"\\.\pipe\axol-backend-{name}"))?;
    let mut reader = BufReader::new(pipe.try_clone()?);
    loop {
        let mut frame = Vec::new();
        let count = reader.by_ref().take(65537).read_until(b'\n', &mut frame)?;
        if count == 0 {
            return Ok(());
        }
        if count > 65536 || frame.last() != Some(&b'\n') {
            return Err("Invalid IPC frame".into());
        }
        let request: Value = serde_json::from_slice(&frame)?;
        let id = request["id"].as_u64().ok_or("Missing request identifier")?;
        let result = (|| -> Result<Value> {
            if request["version"] != 1 {
                return Err("Unsupported backend protocol".into());
            }
            if request["command"] == "predict" {
                let length = request["png_bytes"]
                    .as_u64()
                    .filter(|n| (1..=1_048_576).contains(n))
                    .ok_or("Invalid prepared image length")?;
                let mut image = vec![0; length as usize];
                reader.read_exact(&mut image)?;
                return Ok(json!(predict(
                    client,
                    image,
                    &request,
                    &request["serving"]
                )?));
            }
            let live = match text(&request, "command")? {
                "replay" => false,
                "replay-live" => true,
                _ => return Err("Unknown preview command".into()),
            };
            replay(
                client,
                Path::new(text(&request, "directory")?),
                Path::new(text(&request, "model")?),
                live,
                false,
                &request,
            )
        })();
        let reply = match result {
            Ok(result) => json!({"version":1,"id":id,"result":result}),
            Err(error) => json!({"version":1,"id":id,"error":error.to_string()}),
        };
        serde_json::to_writer(&mut pipe, &reply)?;
        pipe.write_all(b"\n")?;
        pipe.flush()?;
    }
}
fn main() {
    let args: Vec<_> = std::env::args_os().skip(1).collect();
    if args.len() == 1
        && (args[0] == "retime-solved-v1"
            || args[0] == "preflight-solved-v1"
            || args[0] == "preflight-basic-v1")
    {
        let run = || -> Result<Value> {
            let request: Value = serde_json::from_reader(std::io::stdin().lock().take(
                if args[0] == "preflight-basic-v1" {
                    32 * 1024 * 1024
                } else {
                    1024 * 1024
                },
            ))?;
            if args[0] == "preflight-basic-v1" {
                basic::check(&request)
            } else if args[0] == "preflight-solved-v1" {
                solved::evaluate(&request)
            } else {
                retime::retime(&request)
            }
        };
        let result = match run() {
            Ok(v) => v,
            Err(e) => json!({"rejected":e.to_string()}),
        };
        serde_json::to_writer(std::io::stdout().lock(), &result).expect("write retimer reply");
        return;
    }
    if args.len() == 2 && args[0] == "policy-preview" {
        if let Err(e) = preview::serve(args[1].to_str().unwrap_or("")) {
            eprintln!("{e}");
            std::process::exit(1);
        }
        return;
    }
    let client = Client::builder()
        .no_proxy()
        .redirect(Policy::none())
        .build()
        .expect("HTTP client initialization");
    #[cfg(windows)]
    if args.len() == 2 && args[0] == "serve" {
        if let Err(error) = serve(&client, args[1].to_str().unwrap_or("")) {
            eprintln!("{error}");
            std::process::exit(1);
        }
        return;
    }
    if args.len() != 4
        || !(args[0] == "replay" || args[0] == "replay-live" || args[0] == "replay-trace")
    {
        eprintln!(
            "Usage: axol-backend replay|replay-live|replay-trace CYCLE_DIRECTORY RUNTIME_URDF CONTROLLER_SETTINGS_JSON"
        );
        std::process::exit(2);
    }
    let run = || -> Result<Value> {
        let config: Value =
            serde_json::from_str(args[3].to_str().ok_or("Invalid controller settings")?)?;
        let options = json!({"timeout_ms":config["InferenceTimeoutMs"],"poll_ms":config["PollIntervalMs"],"endpoint":config["Endpoint"],"planner":config});
        replay(
            &client,
            Path::new(&args[1]),
            Path::new(&args[2]),
            args[0] == "replay-live",
            args[0] == "replay-trace",
            &options,
        )
    };
    match run() {
        Ok(result) => println!("{result}"),
        Err(error) => {
            eprintln!("{error}");
            std::process::exit(1);
        }
    }
}
