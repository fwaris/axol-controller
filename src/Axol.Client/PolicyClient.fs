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

    let record state actions =
        try
            let directory =
                Path.Combine(
                    Environment.GetFolderPath Environment.SpecialFolder.LocalApplicationData,
                    "Axol.Controller",
                    "diagnostics",
                    "predictions"
                )

            save directory state actions
        with
        | :? IOException
        | :? UnauthorizedAccessException -> ()

module PolicyClient =
    let private receive (socket: ClientWebSocket) token =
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
                    use socket = new ClientWebSocket()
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

    let predictWithCancellation endpoint taskText observation cameras (cancellationToken: CancellationToken) =
        task {
            try
                use budget = CancellationTokenSource.CreateLinkedTokenSource cancellationToken
                budget.CancelAfter(TimeSpan.FromSeconds 55.)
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

                use handler = new HttpClientHandler(AllowAutoRedirect = false, UseProxy = false)
                use http = new HttpClient(handler)
                let! actions = PolicyVllm.predictWithClient http endpoint state prepared budget.Token
                do! Task.Run(fun () -> PredictionDiagnostics.record state actions)
                return Ok(state, actions)
            with error ->
                return Error error.Message
        }

    let predict endpoint taskText observation cameras =
        predictWithCancellation endpoint taskText observation cameras CancellationToken.None

/// Local visualization resources only. There is no robot SDK or motor endpoint here.
module PolicyPreview =
    let private gate = new SemaphoreSlim(1, 1)
    let mutable private child: Process option = None
    let mutable private token = ""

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
                        let folder = root ()
                        let info = ProcessStartInfo(Path.Combine(folder, ".venv", "Scripts", "python.exe"))
                        info.UseShellExecute <- false
                        info.CreateNoWindow <- true
                        info.RedirectStandardOutput <- true
                        info.RedirectStandardError <- true

                        for argument in [ "-u"; Path.Combine(folder, "policy", "preview.py"); "--token"; token ] do
                            info.ArgumentList.Add argument

                        let worker =
                            Process.Start info
                            |> Option.ofObj
                            |> Option.defaultWith (fun () -> failwith "Could not start simulator.")

                        child <- Some worker
                        let! ready = worker.StandardOutput.ReadLineAsync().WaitAsync(TimeSpan.FromSeconds 10.)

                        if ready <> "POLICY_PREVIEW_READY" then
                            failwith "Simulator preview failed to start."

                    use http = client ()
                    use content = new StringContent(plan.Json, Encoding.UTF8, "application/json")
                    let! response = http.PostAsync("http://127.0.0.1:8012/plan", content)
                    response.EnsureSuccessStatusCode() |> ignore

                    Process.Start(ProcessStartInfo("http://127.0.0.1:8012/#" + token, UseShellExecute = true))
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
                let! raw = http.GetStringAsync("http://127.0.0.1:8012/status")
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
