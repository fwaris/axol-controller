namespace Axol.Motion

open System
open System.Diagnostics
open System.IO
open System.Text.Json
open System.Threading

module WorkstationPreflight =
    let python () =
        let rec find (directory: DirectoryInfo option) =
            match directory with
            | None -> "python"
            | Some d ->
                let relative =
                    if OperatingSystem.IsWindows() then
                        ".venv/Scripts/python.exe"
                    else
                        ".venv/bin/python"

                let candidate = Path.Combine(d.FullName, relative)

                if File.Exists candidate then
                    candidate
                else
                    find (Option.ofObj d.Parent)

        match Environment.GetEnvironmentVariable "AXOL_SIMULATOR_PYTHON" with
        | configured when not (String.IsNullOrWhiteSpace configured) -> nonNull configured
        | _ -> find (Some(DirectoryInfo AppContext.BaseDirectory))

    let run (message: string) (token: CancellationToken) =
        token.ThrowIfCancellationRequested()
        let executable = python ()
        let info = ProcessStartInfo(executable)
        info.ArgumentList.Add(Path.Combine(AppContext.BaseDirectory, "preflight", "workstation_preflight.py"))
        info.UseShellExecute <- false
        info.CreateNoWindow <- true
        info.RedirectStandardInput <- true
        info.RedirectStandardOutput <- true
        info.RedirectStandardError <- true

        use worker = new Process(StartInfo = info)

        if not (worker.Start()) then
            invalidOp "Could not start workstation trajectory preflight"

        use registration =
            token.Register(fun () ->
                try
                    if not worker.HasExited then
                        worker.Kill(true)
                with :? InvalidOperationException ->
                    ())

        let output = worker.StandardOutput.ReadToEndAsync()
        let errors = worker.StandardError.ReadToEndAsync()

        worker.StandardInput.Write(message)
        worker.StandardInput.Close()
        worker.WaitForExit()
        token.ThrowIfCancellationRequested()

        if worker.ExitCode <> 0 then
            invalidOp $"Workstation trajectory preflight failed: {errors.Result}"

        use doc = JsonDocument.Parse(output.Result)
        doc.RootElement.Clone()

    let private validateRest model (rows: JsonElement) token =
        let measure q =
            MotionModel.collisionMeasurements model (MotionModel.frames model (MotionJson.numbers 14 q))

        let initial = measure rows[0]
        let last = rows.GetArrayLength() - 1

        for i in 0..last do
            (token: CancellationToken).ThrowIfCancellationRequested()

            List.iter2
                (fun struct (_, _, start, floor) struct (first, second, distance, _) ->
                    // Exported rules include a two-micrometre workstation cushion.
                    let required =
                        if i < last && start < floor - 0.000002 then
                            start - 0.000001
                        else
                            floor

                    if not (Double.IsFinite distance) || distance < required then
                        invalidOp $"Workstation SDK rest clearance: {first}/{second} at sample {i}")
                initial
                (measure rows[i])

    let desktop (model: MotionModel) (request: string) (context: JsonElement) (plan: JsonElement) token =
        let message =
            JsonSerializer.Serialize
                {| urdf = model.UrdfPath
                   profile_id = model.ProfileId
                   request_text = request
                   context = context
                   plan = plan |}

        let reply = run message token

        match MotionJson.optional "rejected" reply with
        | Some error -> invalidOp $"Workstation trajectory preflight: {MotionJson.text error}"
        | None ->
            for check in (reply.GetProperty "checks").EnumerateArray() do
                let rows =
                    MotionJson.optional "rows" check
                    |> Option.defaultWith (fun () -> plan.GetProperty "path")

                if check.GetProperty("rest").GetBoolean() then
                    validateRest model rows token
                else
                    rows.EnumerateArray()
                    |> Seq.iteri (fun i q ->
                        token.ThrowIfCancellationRequested()

                        match MotionModel.timedBodyViolation model (MotionJson.numbers 14 q) 0. with
                        | Some(a, b, d, f) ->
                            invalidOp
                                $"Workstation SDK body clearance: {a}/{b} at sample {i}: {d * 1000.:F3} mm; requires {f * 1000.:F3} mm"
                        | None -> ())

        plan
