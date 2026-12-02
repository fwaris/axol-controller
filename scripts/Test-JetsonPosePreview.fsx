// Run from the repository with the Release controller already built.
#I "../src/Axol.Controller/bin/Release/net11.0-windows"
#r "Axol.Motion.dll"
#r "Axol.LiveKit.dll"
#r "Renci.SshNet.dll"
#r "Axol.Client.dll"

open System
open System.Collections.Concurrent
open System.Diagnostics
open System.IO
open System.Threading
open Axol.Client

let app =
    Path.GetFullPath(Path.Combine(__SOURCE_DIRECTORY__, "../src/Axol.Controller/bin/Release/net11.0-windows"))

AppContext.SetData("APP_CONTEXT_BASE_DIRECTORY", app + string Path.DirectorySeparatorChar)

let transport =
    match fsi.CommandLineArgs |> Array.skip 1 with
    | [| "quic" |] -> TmoQuic
    | [| "livekit" |] -> LiveKit
    | _ -> invalidArg "transport" "Select quic or livekit"

let seconds = 35

let percentile (samples: ResizeArray<float>) fraction =
    if samples.Count = 0 then
        Double.NaN
    else
        let sorted = samples |> Seq.sort |> Seq.toArray
        sorted[int (ceil (float sorted.Length * fraction)) - 1]

open System.Text.Json
open System.Net.WebSockets

let exchange (socket: Axol.LiveKit.SessionSocket) token payload =
    let bytes = JsonSerializer.SerializeToUtf8Bytes(payload)
    socket.SendAsync(bytes.AsMemory(), WebSocketMessageType.Text, true, token).AsTask().GetAwaiter().GetResult()
    use output = new MemoryStream()
    let chunk = Array.zeroCreate<byte> 65536
    let mutable more = true

    while more do
        let reply =
            socket.ReceiveAsync(chunk.AsMemory(), token).AsTask().GetAwaiter().GetResult()

        if reply.MessageType = WebSocketMessageType.Close || output.Length > 32000000L then
            failwith "Closed or oversized reply"

        output.Write(chunk, 0, reply.Count)
        more <- not reply.EndOfMessage

    use doc = JsonDocument.Parse(output.ToArray())
    doc.RootElement.Clone()

let preview (robot: SshRobotSession) =
    use timeout = new CancellationTokenSource(TimeSpan.FromSeconds 85.)
    let ct = timeout.Token
    let access = (robot :> IArmSession).ArmAccess.Value
    use socket = new Axol.LiveKit.SessionSocket()
    socket.ConnectAsync(access.Endpoint, ct).GetAwaiter().GetResult()

    let hello =
        exchange
            socket
            ct
            {| version = 1
               kind = "hello"
               token = access.Token |}

    let status = hello.GetProperty("status")

    if status.GetProperty("enabled").GetBoolean() then
        failwith "Expected disabled arms"

    let generation = status.GetProperty("generation").GetString()
    let epoch = status.GetProperty("epoch").GetInt32()
    let mutable n = 1

    let msg kind =
        {| version = 1
           kind = kind
           generation = generation
           epoch = epoch
           sequence = n
           request_id = System.Guid.NewGuid().ToString()
           destination = "table_ready_splayed"
           table_mode = "model_led"
           pose_scene_override_policy = "set_pose_scene_override_v3" |}

    let check (r: JsonElement) =
        if not (r.GetProperty("ok").GetBoolean()) then
            failwith (r.GetProperty("error").GetString())

        if r.GetProperty("status").GetProperty("enabled").GetBoolean() then
            failwith "Preview enabled motors"

    for _ in 1..3 do
        n <- n + 1
        let start = exchange socket ct (msg "task_operator_preview")
        check start
        let mutable donePreview = false

        while not donePreview do
            Thread.Sleep 200
            n <- n + 1

            let r =
                exchange
                    socket
                    ct
                    {| version = 1
                       kind = "status"
                       generation = generation
                       epoch = epoch
                       sequence = n |}

            check r
            let p = r.GetProperty("policy")

            if p.ValueKind = JsonValueKind.Object then
                match p.TryGetProperty("stage") with
                | true, stage when stage.GetString() = "failed" -> failwith (p.GetProperty("reason").GetString())
                | true, stage when stage.GetString() = "pose_preview" ->
                    printfn
                        "PREVIEW %s samples; %s"
                        (p.GetProperty("sample_count").ToString())
                        (p.GetProperty("stages").ToString())

                    donePreview <- true
                | _ -> ()

let snapshot (robot: SshRobotSession) =
    let access = (robot :> ICameraSession).CameraAccess.Value
    use timeout = new CancellationTokenSource(TimeSpan.FromSeconds 30.)
    let ct = timeout.Token
    use socket = new Axol.LiveKit.SessionSocket()
    socket.ConnectAsync(UriBuilder(access.Endpoint, Path = "/policy").Uri, ct).GetAwaiter().GetResult()

    let hello =
        JsonSerializer.SerializeToUtf8Bytes
            {| version = 1
               kind = "hello"
               token = access.Token |}

    socket.SendAsync(hello.AsMemory(), WebSocketMessageType.Text, true, ct).AsTask().GetAwaiter().GetResult()
    let result = exchange socket ct {| kind = "capture_policy" |}

    if result.GetProperty("kind").GetString() <> "policy_observation" then
        failwith "Policy capture failed"

    let mutable count = 0

    for camera in result.GetProperty("cameras").EnumerateArray() do
        for image in camera.GetProperty("images").EnumerateObject() do
            let bytes = Convert.FromBase64String(image.Value.GetString())

            if
                bytes.Length < 8
                || bytes[0..7] <> [| 137uy; 80uy; 78uy; 71uy; 13uy; 10uy; 26uy; 10uy |]
            then
                failwith "Invalid PNG"

            camera.GetProperty("exposure_times").GetProperty(image.Name).GetDouble()
            |> ignore

            count <- count + 1

    if count <> 4 then
        failwith "Missing native camera views"

    printfn "Received all four timestamped policy images"

let run () =
    let settings, secrets = SettingsRepository.Default().Load()

    let robot =
        SshRobotSession(
            { settings with Transport = transport },
            secrets,
            printfn "%s",
            backendSettings =
                { BackendSettings.load () with
                    JetsonMotion = true },
            readOnlyProbe = true
        )

    let session = robot :> IRobotSession
    let video = VideoRuntime()
    let retries = ConcurrentQueue<string>()
    let failures = ConcurrentQueue<string>()

    use subscription =
        video.Changed.Subscribe(fun state ->
            match state with
            | VideoStreaming feeds ->
                feeds
                |> Map.toSeq
                |> Seq.map (fun (_, feed) -> feed.Detail)
                |> Seq.distinct
                |> Seq.filter (fun detail -> detail.StartsWith("Reconnecting video", StringComparison.Ordinal))
                |> Seq.iter retries.Enqueue
            | VideoFailed error -> failures.Enqueue error
            | _ -> ())

    use startup = new CancellationTokenSource(TimeSpan.FromMinutes 5.)

    try
        session.StartAsync(startup.Token).GetAwaiter().GetResult() |> ignore

        let access =
            (robot :> ICameraSession).CameraAccess
            |> Option.defaultWith (fun () -> failwith "Camera endpoint unavailable")

        video.Start access
        let pending = System.Threading.Tasks.Task.Run(fun () -> preview robot)

        let capture =
            System.Threading.Tasks.Task.Run(fun () ->
                Thread.Sleep 5000
                snapshot robot)

        let timer = Stopwatch.StartNew()
        let gaps, ages = ResizeArray<float>(), ResizeArray<float>()
        let mutable last = None
        let mutable lastAt = 0.
        let mutable sets = 0

        while timer.Elapsed.TotalSeconds < float seconds
              && failures.IsEmpty
              && not session.Completion.IsCompleted do
            Thread.Sleep 35
            let views = video.PeekFrames()

            match Map.tryFind Head views with
            | Some frame when last <> Some(frame.SourceId, frame.Sequence) ->
                let at = timer.Elapsed.TotalMilliseconds

                if last.IsSome then
                    gaps.Add(at - lastAt)

                if views.Count = 3 then
                    sets <- sets + 1

                ages.Add(Stopwatch.GetElapsedTime(frame.ReceivedAt).TotalMilliseconds)
                lastAt <- at
                last <- Some(frame.SourceId, frame.Sequence)
            | _ -> ()

        printfn
            "Observed %.1f s, %d fresh head frames, %d samples with all three views, %d reconnect attempts"
            timer.Elapsed.TotalSeconds
            ages.Count
            sets
            retries.Count

        printfn
            "Frame gap p95 %.0f ms, max %.0f ms. Frame age p95 %.0f ms. Final silent interval %.0f ms."
            (percentile gaps 0.95)
            (percentile gaps 1.)
            (percentile ages 0.95)
            (timer.Elapsed.TotalMilliseconds - lastAt)

        if not failures.IsEmpty then
            failwith (String.concat "; " failures)

        if session.Completion.IsCompleted then
            failwith "Robot session ended during measurement"

        pending.GetAwaiter().GetResult()
        capture.GetAwaiter().GetResult()

        if sets = 0 then
            failwith "No fresh three-camera samples"
    finally
        try
            video.StopAsync().GetAwaiter().GetResult()
        finally
            session.StopAsync().GetAwaiter().GetResult()

run ()
