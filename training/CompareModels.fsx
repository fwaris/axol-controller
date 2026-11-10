open System
open System.Diagnostics
open System.IO
open System.Net.Http
open System.Text.Json
open System.Threading

let root = @"D:\s\models\axol-cartesian-experiment"
let repo = Path.GetFullPath(Path.Combine(__SOURCE_DIRECTORY__, ".."))
let cases = Path.Combine(root, "evaluation", "heldout-1000-v2")
let logPath = Path.Combine(cases, "comparison.log")

let invoke program arguments =
    let info =
        ProcessStartInfo(
            program,
            WorkingDirectory = repo,
            UseShellExecute = false,
            CreateNoWindow = true,
            RedirectStandardOutput = true,
            RedirectStandardError = true
        )

    arguments |> List.iter info.ArgumentList.Add
    use child = new Process(StartInfo = info)

    if not (child.Start()) then
        failwith $"Could not launch {program}"

    let output, errors =
        child.StandardOutput.ReadToEndAsync(), child.StandardError.ReadToEndAsync()

    child.WaitForExit()
    let text = output.Result + errors.Result
    let argumentsText = String.concat " " arguments
    File.AppendAllText(logPath, $"{DateTimeOffset.UtcNow:O} {program} {argumentsText}\n{text}\n")

    if child.ExitCode <> 0 then
        failwith text

    text.Trim()

let healthy () =
    use client = new HttpClient(Timeout = TimeSpan.FromSeconds 3.)
    let until = DateTime.UtcNow.AddMinutes 5.

    let rec poll () =
        let ready =
            try
                client.GetAsync("http://127.0.0.1:8010/health").Result.IsSuccessStatusCode
            with _ ->
                false

        if not ready then
            if DateTime.UtcNow >= until then
                failwith "Evaluation inference startup timed out"

            Thread.Sleep 1000
            poll ()

    poll ()

if fsi.CommandLineArgs |> Array.contains "--check" then
    printfn "Comparison orchestrator type checked; no inference started."
else
    if Process.GetProcessesByName("Axol.Controller").Length <> 0 then
        failwith "Close the robot app before allocating the comparison GPU"

    if not (File.Exists(Path.Combine(cases, "cases.json"))) then
        failwith "Prepare matched camera inputs first"

    use owner = new Mutex(false, "Local\\AxolCartesianTrainingCampaign")

    if not (owner.WaitOne 0) then
        failwith "Another experiment owns the GPU"

    let running =
        invoke "docker" [ "inspect"; "axol-policy-preview"; "--format"; "{{.State.Running}}" ] = "true"

    try
        if running then
            invoke "docker" [ "stop"; "axol-policy-preview" ] |> ignore

        for name in [ "cartesian-1000"; "joint-control-1000" ] do
            let export = Path.Combine(root, "exports", name)

            use metadata =
                JsonDocument.Parse(File.ReadAllText(Path.Combine(export, "export.json")))

            let model =
                metadata.RootElement.GetProperty("served_model_name").GetString()
                |> Option.ofObj
                |> Option.get

            let container =
                "axol-eval-" + name + "-" + Guid.NewGuid().ToString("N").Substring(0, 6)

            printfn "Evaluating %s on the fixed held-out inputs" name

            invoke
                "docker"
                [ "run"
                  "-d"
                  "--name"
                  container
                  "--gpus"
                  "all"
                  "--ipc=host"
                  "-p"
                  "127.0.0.1:8010:8000"
                  "--mount"
                  $"type=bind,source={export}\\model,target=/model,readonly"
                  "-e"
                  "AXOL_ACTION_CONTRACT=/model/axol-action-contract.json"
                  "-e"
                  "AXOL_SERVED_MODEL=" + model
                  "axol-policy-vllm:0.30.0-contract.1"
                  "serve"
                  "/model"
                  "--omni"
                  "--served-model-name"
                  model
                  "--model-class-name"
                  "Cosmos3OmniDiffusersPipeline"
                  "--host"
                  "0.0.0.0"
                  "--port"
                  "8000"
                  "--init-timeout"
                  "1800"
                  "--no-guardrails" ]
            |> ignore

            try
                healthy ()

                let output =
                    invoke
                        (Path.Combine(repo, ".venv", "Scripts", "python.exe"))
                        [ "-u"; "-m"; "training.evaluate"; "--cases"; cases; "--export"; export ]

                printfn "%s" output
            finally
                invoke "docker" [ "logs"; container ] |> ignore
                invoke "docker" [ "stop"; container ] |> ignore
    finally
        if running then
            invoke "docker" [ "start"; "axol-policy-preview" ] |> ignore

        owner.ReleaseMutex()
        printfn "Original inference service state restored. No robot commands sent."
