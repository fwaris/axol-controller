namespace Axol.Client

open System
open System.IO
open System.Net.Http
open System.Net.Http.Headers
open System.Net.WebSockets
open System.Text
open System.Text.Json
open System.Threading
open System.Threading.Tasks
open System.Diagnostics

/// Small, numeric-only replay records; never stores images, prompts or credentials.
module PredictionDiagnostics =
    let private gate = obj ()
    let mutable private slot = 0

    let save (directory: string) (state: float list) (actions: float list list) =
        if
            state.Length <> 16
            || actions.Length <> 32
            || actions |> List.exists (fun row -> row.Length <> 16)
            || not (List.forall Double.IsFinite (state @ List.concat actions))
        then
            invalidArg "actions" "A finite native prediction is required for a diagnostic replay"

        let bytes =
            JsonSerializer.SerializeToUtf8Bytes
                {| version = 1
                   captured_at = DateTimeOffset.UtcNow
                   state = state
                   actions = actions |}

        if bytes.Length > 65536 then
            invalidArg "actions" "Prediction diagnostic exceeds its size bound"

        lock gate (fun () ->
            Directory.CreateDirectory directory |> ignore
            slot <- (slot + 1) % 8
            let target = Path.Combine(directory, $"prediction-{slot}.json")
            let temporary = target + ".tmp"
            File.WriteAllBytes(temporary, bytes)
            File.Move(temporary, target, true))

    let saveCartesian (directory: string) (state: float list) (binding: JsonElement) =
        let values name count =
            binding.GetProperty(name: string).EnumerateArray()
            |> Seq.map _.GetDouble()
            |> Seq.toList
            |> fun values ->
                if values.Length <> count || not (List.forall Double.IsFinite values) then
                    invalidArg name "Invalid Cartesian diagnostic values"

                values

        if state.Length <> 16 || not (List.forall Double.IsFinite state) then
            invalidArg "state" "A measured native state is required"

        let anchor = values "anchor" 20

        let actions =
            binding.GetProperty("actions").EnumerateArray()
            |> Seq.map (fun row ->
                let row = row.EnumerateArray() |> Seq.map _.GetDouble() |> Seq.toList

                if row.Length <> 20 || not (List.forall Double.IsFinite row) then
                    invalidArg "actions" "Invalid Cartesian diagnostic row"

                row)
            |> Seq.toList

        if actions.Length <> 32 then
            invalidArg "actions" "Expected 32 Cartesian diagnostic rows"

        // Whitelist only replay metadata; never serialize observation authority.
        let bytes =
            JsonSerializer.SerializeToUtf8Bytes
                {| version = 2
                   captured_at = DateTimeOffset.UtcNow
                   state = state
                   cartesian =
                    {| version = binding.GetProperty("version").GetInt32()
                       contract_id = binding.GetProperty("contract_id").GetString()
                       geometry_id = binding.GetProperty("geometry_id").GetString()
                       representation = binding.GetProperty("representation").GetString()
                       observation_id = binding.GetProperty("observation_id").GetString()
                       capture_time_s = binding.GetProperty("capture_time_s").GetDouble()
                       anchor = anchor
                       actions = actions |} |}

        if bytes.Length > 65536 then
            invalidArg "actions" "Prediction diagnostic exceeds its size bound"

        lock gate (fun () ->
            Directory.CreateDirectory directory |> ignore
            slot <- (slot + 1) % 8
            let target = Path.Combine(directory, $"cartesian-{slot}.json")
            File.WriteAllBytes(target + ".tmp", bytes)
            File.Move(target + ".tmp", target, true))

    let private recordCore save =
        try
            let directory =
                Path.Combine(
                    Environment.GetFolderPath Environment.SpecialFolder.LocalApplicationData,
                    "Axol.Controller",
                    "diagnostics",
                    "predictions"
                )

            save directory
        with
        | :? IOException
        | :? UnauthorizedAccessException -> ()

    let record state actions =
        recordCore (fun directory -> save directory state actions)

    let recordCartesian state binding =
        recordCore (fun directory -> saveCartesian directory state binding)

module PolicyClient =
    let private receive (socket: Axol.LiveKit.SessionSocket) token =
        task {
            use stream = new MemoryStream()
            let buffer = Array.zeroCreate<byte> 65536
            let mutable doneReading = false

            while not doneReading do
                let! part = socket.ReceiveAsync(buffer.AsMemory(), token)

                if part.MessageType <> WebSocketMessageType.Text then
                    failwith "Policy camera channel closed."

                stream.Write(buffer, 0, part.Count)

                if stream.Length > 12L * 1024L * 1024L then
                    failwith "Policy observation too large."

                doneReading <- part.EndOfMessage

            return Encoding.UTF8.GetString(stream.ToArray())
        }

    let captureWithCancellation (access: CameraAccess option) simulation cancellationToken =
        task {
            try
                let access =
                    access
                    |> Option.defaultWith (fun () -> failwith "Connect camera previews first.")

                if StreamFrames.contains access then
                    let! captured = StreamFrames.capture access simulation cancellationToken
                    return Ok captured
                else
                    use budget =
                        CancellationTokenSource.CreateLinkedTokenSource(cancellationToken: CancellationToken)

                    budget.CancelAfter(TimeSpan.FromSeconds 8.)
                    use socket = new Axol.LiveKit.SessionSocket()
                    let endpoint = UriBuilder(access.Endpoint)
                    endpoint.Path <- "/policy"
                    do! socket.ConnectAsync(endpoint.Uri, budget.Token)

                    let send value =
                        socket.SendAsync(
                            Encoding.UTF8.GetBytes(value: string).AsMemory(),
                            WebSocketMessageType.Text,
                            true,
                            budget.Token
                        )

                    do!
                        send (
                            JsonSerializer.Serialize
                                {| version = 1
                                   kind = "hello"
                                   token = access.Token |}
                        )

                    do! send """{"kind":"capture_policy"}"""
                    let! raw = receive socket budget.Token
                    use document = JsonDocument.Parse raw
                    let value = document.RootElement

                    match value.TryGetProperty "error" with
                    | true, error when error.ValueKind = JsonValueKind.String ->
                        failwith (
                            error.GetString()
                            |> Option.ofObj
                            |> Option.defaultValue "Native camera capture failed."
                        )
                    | _ -> ()

                    if value.GetProperty("simulation").GetBoolean() <> simulation then
                        failwith "Policy camera mode mismatch."

                    let cameras = value.GetProperty("cameras").EnumerateArray() |> Seq.toList

                    let slots =
                        cameras |> List.map (fun c -> c.GetProperty("slot").GetString()) |> Set.ofList

                    if cameras.Length <> 3 || slots <> set [ "overhead"; "left_arm"; "right_arm" ] then
                        failwith "All policy cameras are required."

                    return Ok raw
            with error ->
                return Error error.Message
        }

    let capture access simulation =
        captureWithCancellation access simulation CancellationToken.None

    let cameraMetadata raw =
        use document = JsonDocument.Parse(raw: string)

        if fst (document.RootElement.TryGetProperty "local_frame_id") then
            document.RootElement.GetProperty("cameras").GetRawText()
        else
            document.RootElement.GetProperty("cameras").EnumerateArray()
            |> Seq.map (fun c ->
                {| slot = c.GetProperty("slot").GetString()
                   source_id = c.GetProperty("source_id").GetString()
                   sequence = c.GetProperty("sequence").GetInt64() |})
            |> JsonSerializer.Serialize

    let private predictCore preview endpoint taskText observation cameras (cancellationToken: CancellationToken) =
        task {
            try
                use budget = CancellationTokenSource.CreateLinkedTokenSource cancellationToken
                let settings = BackendSettings.load ()
                budget.CancelAfter(settings.InferenceTimeoutMs)
                use observed = JsonDocument.Parse(observation: string)
                use captured = JsonDocument.Parse(cameras: string)

                let state =
                    observed.RootElement.GetProperty("state").EnumerateArray()
                    |> Seq.map _.GetDouble()
                    |> Seq.toList

                if state.Length <> 16 || not (List.forall Double.IsFinite state) then
                    failwith "Invalid measured policy state"
                // PNG decode/resampling must not run synchronously on the Elmish dispatcher.
                let! prepared =
                    Task.Run(
                        (fun () ->
                            match StreamFrames.resolve cameras with
                            | Some pixels -> PolicyImages.prepareBgra taskText pixels budget.Token
                            | None ->
                                let images =
                                    captured.RootElement.GetProperty("cameras").EnumerateArray()
                                    |> Seq.collect (fun c -> c.GetProperty("images").EnumerateObject())
                                    |> Seq.map (fun f ->
                                        f.Name, f.Value.GetString() |> Option.ofObj |> Option.defaultValue "")
                                    |> Map.ofSeq

                                PolicyImages.prepare taskText images budget.Token),
                        budget.Token
                    )

                if not preview then
                    let cycle = observed.RootElement.GetProperty("id").GetGuid()

                    do!
                        Task.Run(fun () ->
                            CycleRecording.write cycle "prepared.png" (prepared.Png.ToArray())

                            CycleRecording.json
                                cycle
                                "input.json"
                                {| observation = observed.RootElement
                                   prompt = prepared.Prompt
                                   endpoint = endpoint |})

                use handler = new HttpClientHandler(AllowAutoRedirect = false, UseProxy = false)
                use http = new HttpClient(handler)

                if preview then
                    let! result =
                        PolicyVllm.predictDesktop
                            settings
                            false
                            http
                            endpoint
                            observed.RootElement
                            state
                            prepared
                            budget.Token

                    match result.Cartesian with
                    | Some binding -> do! Task.Run(fun () -> PredictionDiagnostics.recordCartesian state binding)
                    | None -> ()

                    return Ok result
                else
                    let! result =
                        PolicyVllm.predictDesktop
                            settings
                            true
                            http
                            endpoint
                            observed.RootElement
                            state
                            prepared
                            budget.Token

                    let cycle = observed.RootElement.GetProperty("id").GetGuid()

                    do!
                        Task.Run(fun () ->
                            CycleRecording.json
                                cycle
                                "prediction.json"
                                {| measured_state = state
                                   input_state = result.InputState
                                   actions = result.Actions
                                   cartesian = result.Cartesian |})

                    do!
                        Task.Run(fun () ->
                            match result.Cartesian with
                            | Some binding -> PredictionDiagnostics.recordCartesian state binding
                            | None -> PredictionDiagnostics.record state result.Actions)

                    return Ok result
            with error ->
                return Error error.Message
        }

    let predictPreviewWithCancellation endpoint taskText observation cameras cancellationToken =
        predictCore true endpoint taskText observation cameras cancellationToken

    let predictTaskWithCancellation endpoint taskText observation cameras cancellationToken =
        predictCore false endpoint taskText observation cameras cancellationToken

    let predictWithCancellation endpoint taskText observation cameras cancellationToken =
        task {
            let! result = predictCore false endpoint taskText observation cameras cancellationToken
            return result |> Result.map (fun value -> value.InputState, value.Actions)
        }

    let predict endpoint taskText observation cameras =
        predictWithCancellation endpoint taskText observation cameras CancellationToken.None

/// Local visualization resources only. There is no robot SDK or motor endpoint here.
module PolicyPreview =
    let private gate = new SemaphoreSlim(1, 1)
    let mutable private child: Process option = None
    let mutable private token = ""
    let mutable private previewUrl = ""

    let private root () =
        let rec find (candidate: DirectoryInfo option) =
            let path =
                candidate
                |> Option.defaultWith (fun () -> failwith "Run the app from its source workspace.")

            if
                Directory.Exists(Path.Combine(path.FullName, "policy"))
                && File.Exists(Path.Combine(path.FullName, "Axol.slnx"))
            then
                path.FullName
            else
                find (path.Parent |> Option.ofObj)

        find (Some(DirectoryInfo AppContext.BaseDirectory))

    let private client () =
        let http = new HttpClient(Timeout = TimeSpan.FromSeconds 5.)
        http.DefaultRequestHeaders.Add("Authorization", token)
        http

    let openPlan (plan: PolicyPlan) =
        task {
            do! gate.WaitAsync()

            try
                try
                    if child |> Option.forall _.HasExited then
                        token <- Guid.NewGuid().ToString("N")

                        let info =
                            ProcessStartInfo(Path.Combine(AppContext.BaseDirectory, "axol-backend.exe"))

                        info.UseShellExecute <- false
                        info.CreateNoWindow <- true
                        info.RedirectStandardOutput <- true
                        info.RedirectStandardError <- true

                        for argument in [ "policy-preview"; token ] do
                            info.ArgumentList.Add argument

                        let worker =
                            Process.Start info
                            |> Option.ofObj
                            |> Option.defaultWith (fun () -> failwith "Could not start simulator.")

                        child <- Some worker
                        let! ready = worker.StandardOutput.ReadLineAsync().WaitAsync(TimeSpan.FromSeconds 10.)

                        let prefix = "POLICY_PREVIEW_READY "

                        match Option.ofObj ready with
                        | Some line when line.StartsWith(prefix, StringComparison.Ordinal) ->
                            match Int32.TryParse(line.Substring(prefix.Length)) with
                            | true, port when port > 0 && port <= 65535 -> previewUrl <- $"http://127.0.0.1:{port}"
                            | _ -> failwith "Invalid simulator preview port."
                        | _ -> failwith "Simulator preview failed to start."

                    use http = client ()
                    use content = new StringContent(plan.Json, Encoding.UTF8, "application/json")
                    let! response = http.PostAsync(previewUrl + "/plan", content)
                    response.EnsureSuccessStatusCode() |> ignore

                    Process.Start(ProcessStartInfo(previewUrl + "/#" + token, UseShellExecute = true))
                    |> ignore

                    return Ok()
                with error ->
                    return Error error.Message
            finally
                gate.Release() |> ignore
        }

    let completed (plan: PolicyPlan) =
        task {
            try
                use http = client ()
                let! raw = http.GetStringAsync(previewUrl + "/status")
                use document = JsonDocument.Parse raw
                let value = document.RootElement

                if not (value.GetProperty("completed").GetBoolean()) then
                    failwith "Play the entire current simulator segment first."

                if
                    value.GetProperty("id").GetString() <> string plan.Id
                    || value.GetProperty("digest").GetString() <> plan.Digest
                then
                    failwith "Simulator preview belongs to a different segment."

                return Ok()
            with error ->
                return Error error.Message
        }

    let close () =
        child
        |> Option.iter (fun worker ->
            if not worker.HasExited then
                worker.Kill true)

        child <- None


    let startServer () =
        task {
            try
                let info = ProcessStartInfo("pwsh")
                info.UseShellExecute <- false
                info.CreateNoWindow <- true
                info.RedirectStandardOutput <- true
                info.RedirectStandardError <- true

                for argument in
                    [ "-NoProfile"
                      "-File"
                      Path.Combine(root (), "scripts", "Start-PolicyServer.ps1") ] do
                    info.ArgumentList.Add argument

                use worker =
                    Process.Start info
                    |> Option.ofObj
                    |> Option.defaultWith (fun () -> failwith "Could not start model server.")

                let output = worker.StandardOutput.ReadToEndAsync()
                let errors = worker.StandardError.ReadToEndAsync()
                do! worker.WaitForExitAsync()
                let! text = output
                let! error = errors

                if worker.ExitCode <> 0 then
                    failwith error

                return Ok text
            with error ->
                return Error error.Message
        }
