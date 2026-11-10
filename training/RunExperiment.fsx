open System
open System.Diagnostics
open System.IO
open System.Text.Json
open System.Threading

// Windows orchestration only. Training runs in WSL; no robot commands exist here.
let experimentRoot = @"D:\s\models\axol-cartesian-experiment"
let sourceReport = @"D:\s\datasets\axol_pre_training-1c4ee360-download.json"
let logPath = Path.Combine(experimentRoot, "logs", "paired-experiment.log")
let resumeJoint = fsi.CommandLineArgs |> Array.contains "--resume-joint"

let log message =
    let line = $"{DateTimeOffset.UtcNow:O} {message}"
    printfn "%s" line
    File.AppendAllText(logPath, line + Environment.NewLine)

let invoke program arguments =
    let start = ProcessStartInfo(program)
    start.UseShellExecute <- false
    start.CreateNoWindow <- true
    start.RedirectStandardOutput <- true
    start.RedirectStandardError <- true

    for argument in arguments do
        start.ArgumentList.Add argument

    use child = new Process(StartInfo = start)

    if not (child.Start()) then
        failwith $"Could not start {program}"

    let output = child.StandardOutput.ReadToEndAsync()
    let errors = child.StandardError.ReadToEndAsync()
    child.WaitForExit()
    let text = output.GetAwaiter().GetResult() + errors.GetAwaiter().GetResult()

    if not (String.IsNullOrWhiteSpace text) then
        log (text.Trim())

    if child.ExitCode <> 0 then
        failwith $"{program} exited with {child.ExitCode}"

    text.Trim()

let dataReady () =
    if not (File.Exists sourceReport) then
        false
    else
        try
            use report = JsonDocument.Parse(File.ReadAllText sourceReport)

            match report.RootElement.TryGetProperty "video_complete" with
            | true, value ->
                value.GetBoolean()
                && report.RootElement.GetProperty("revision").GetString() = "1c4ee3601114cf8e7ffd3ecf1e35ebb56f02ca56"
            | _ -> false
        with
        | :? JsonException
        | :? IOException -> false

let appClosed () =
    let processes = Process.GetProcessesByName "Axol.Controller"

    try
        processes.Length = 0
    finally
        for child in processes do
            child.Dispose()

let train representation name resume =
    log $"Starting {name}: 1000 updates, held-out validation, no hardware execution"

    let arguments =
        [ "-d"
          "Ubuntu"
          "--cd"
          "/mnt/d/s/repos/axol-controller"
          "--exec"
          "/home/fwaris/axol-cosmos-training/.venv/bin/python"
          "-u"
          "-m"
          "training.run"
          "--root"
          "/mnt/d/s/models/axol-cartesian-experiment"
          "--data"
          "/mnt/d/s/datasets/axol-cartesian-v1"
          "--stage"
          "train"
          "--representation"
          representation
          "--name"
          name ]
        @ (if resume then [ "--resume" ] else [])

    invoke "wsl" arguments |> ignore

if fsi.CommandLineArgs |> Array.contains "--check" then
    printfn "Experiment orchestrator type checked. No processes or training started."
else
    Directory.CreateDirectory(Path.GetDirectoryName logPath) |> ignore
    // Keep a single campaign owner even if this script is accidentally relaunched.
    use owner = new Mutex(false, "Local\\AxolCartesianTrainingCampaign")

    if not (owner.WaitOne(0)) then
        failwith "The paired experiment is already running"

    try
        log "Waiting for verified videos and a closed Axol app; existing inference remains available"

        while not (dataReady () && appClosed ()) do
            Thread.Sleep 5000

        let image =
            invoke "docker" [ "inspect"; "axol-policy-preview"; "--format"; "{{.Config.Image}}" ]

        if image <> "axol-policy-vllm:0.30.0-direct.1" then
            failwith "Inference container changed; inspect before allocating its GPU"

        let running =
            invoke "docker" [ "inspect"; "axol-policy-preview"; "--format"; "{{.State.Running}}" ]

        if not (appClosed ()) then
            failwith "Axol was opened while checking the GPU; training not started"

        if running = "true" then
            invoke "docker" [ "stop"; "axol-policy-preview" ] |> ignore

        try
            if resumeJoint then
                use completed =
                    JsonDocument.Parse(
                        File.ReadAllText(Path.Combine(experimentRoot, "logs", "cartesian-1000-launch.json"))
                    )

                if completed.RootElement.GetProperty("exit_code").GetInt32() <> 0 then
                    failwith "Cartesian experiment is not complete; inspect the campaign first"

                log "Preserving completed Cartesian experiment; resuming the failed joint comparison"
            else
                train "cartesian" "cartesian-1000" false

            train "joint" "joint-control-1000" resumeJoint
            log "Both 1000-update experiments completed; held-out policy evaluation and runtime integration remain"
        finally
            if running = "true" then
                invoke "docker" [ "start"; "axol-policy-preview" ] |> ignore

            log "Original inference-service running state restored"
    finally
        owner.ReleaseMutex()
