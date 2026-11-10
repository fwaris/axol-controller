open System
open System.Diagnostics
open System.Globalization
open System.IO
open System.Net
open System.Net.Sockets
open System.Text
open System.Text.Json
open System.Text.RegularExpressions

// Read-only local monitor. No training controls, container commands or robot API.
let argument name fallback =
    fsi.CommandLineArgs
    |> Array.pairwise
    |> Array.tryPick (fun (key, value) -> if key = name then Some value else None)
    |> Option.defaultValue fallback

let experimentRoot = argument "--root" @"D:\s\models\axol-cartesian-experiment"
let datasetRoot = argument "--data" @"D:\s\datasets\axol-cartesian-v1"

let downloadReport =
    argument "--download-report" @"D:\s\datasets\axol_pre_training-1c4ee360-download.json"

let port = argument "--port" "8765" |> int
let logs = Path.Combine(experimentRoot, "logs")

let tail maximumBytes path =
    try
        use stream =
            new FileStream(path, FileMode.Open, FileAccess.Read, FileShare.ReadWrite ||| FileShare.Delete)

        let skipped = max 0L (stream.Length - int64 maximumBytes)
        stream.Seek(skipped, SeekOrigin.Begin) |> ignore
        use reader = new StreamReader(stream, Encoding.UTF8)

        if skipped > 0L then
            reader.ReadLine() |> ignore

        reader.ReadToEnd()
    with :? IOException ->
        ""

let parseJson text =
    try
        use document = JsonDocument.Parse(text: string)
        Some(document.RootElement.Clone())
    with :? JsonException ->
        None

let property name (element: JsonElement) =
    if element.ValueKind <> JsonValueKind.Object then
        None
    else
        match element.TryGetProperty(name: string) with
        | true, value -> Some value
        | _ -> None

let number name element =
    property name element
    |> Option.bind (fun value ->
        if value.ValueKind <> JsonValueKind.Number then
            None
        else
            match value.TryGetDouble() with
            | true, value when Double.IsFinite value -> Some value
            | _ -> None)

let text name element =
    property name element
    |> Option.bind (fun value ->
        if value.ValueKind = JsonValueKind.String then
            Option.ofObj (value.GetString())
        else
            None)

let boolean name element =
    property name element
    |> Option.exists (fun value -> value.ValueKind = JsonValueKind.True)

let json path =
    tail (2 * 1024 * 1024) path |> parseJson

let nullable (value: float option) =
    value |> Option.map Nullable |> Option.defaultValue (Nullable())

let timestamp path =
    if File.Exists path then
        Some(File.GetLastWriteTimeUtc path)
    else
        None

let lines (value: string) =
    value.Split('\n') |> Array.map (fun line -> line.TrimEnd('\r'))

let finite (value: string) =
    match Double.TryParse(value, NumberStyles.Float, CultureInfo.InvariantCulture) with
    | true, n when Double.IsFinite n -> Some n
    | _ -> None

type Metric =
    { iteration: int
      split: string
      loss: float
      actionLoss: float
      samples: int }

let metrics input =
    input
    |> lines
    |> Array.choose (fun line ->
        parseJson line
        |> Option.bind (fun value ->
            match number "iteration" value, text "split" value, number "loss" value, number "action_loss" value with
            | Some step, Some split, Some loss, Some action when
                step >= 0. && (split = "train" || split = "validation")
                ->
                Some
                    { iteration = int step
                      split = split
                      loss = loss
                      actionLoss = action
                      samples = 1 }
            | _ -> None))
    |> Array.groupBy (fun point -> point.split, point.iteration)
    |> Array.map (fun ((split, step), points) ->
        { iteration = step
          split = split
          loss = Array.averageBy (fun p -> p.loss) points
          actionLoss = Array.averageBy (fun p -> p.actionLoss) points
          samples = points.Length })
    |> Array.sortBy (fun point -> point.iteration, point.split)

let speedPattern =
    Regex(
        @"(?:Iteration\s+(\d+):.*?Time:\s*([\d.]+)s|(\d+)\s*:\s*iter_speed\s+([\d.]+)\s+seconds)",
        RegexOptions.Compiled
    )

let ansi = Regex("\u001b\\[[0-9;]*[A-Za-z]", RegexOptions.Compiled)

let timings input =
    speedPattern.Matches(input)
    |> Seq.cast<Match>
    |> Seq.choose (fun hit ->
        let a, b = if hit.Groups[1].Success then 1, 2 else 3, 4

        match finite hit.Groups[a].Value, finite hit.Groups[b].Value with
        | Some step, Some seconds when seconds > 0. -> Some(int step, seconds)
        | _ -> None)
    |> Seq.toArray

let runState started finished exitCode stale =
    if not started then
        "queued"
    elif finished then
        if exitCode = Some 0. then "completed" else "failed"
    elif stale then
        "quiet"
    else
        "running"

let readRun name label =
    let launch = json (Path.Combine(logs, name + "-launch.json"))
    let logPath = Path.Combine(logs, name + ".log")
    let metricPath = Path.Combine(logs, name + "-metrics.jsonl")
    let log = tail (512 * 1024) logPath |> fun content -> ansi.Replace(content, "")
    let metricText = tail (2 * 1024 * 1024) metricPath
    let points = metricText |> metrics

    let memory =
        metricText
        |> lines
        |> Array.rev
        |> Array.choose parseJson
        |> Array.tryFind (fun item -> (number "host_rss_bytes" item).IsSome)

    let memoryValue field =
        memory |> Option.bind (number field) |> nullable

    let speeds = timings log

    let step =
        Array.append (points |> Array.map (fun p -> p.iteration)) (speeds |> Array.map fst)
        |> Array.fold max 0
        |> min 1000

    let updated =
        [ timestamp logPath; timestamp metricPath ]
        |> List.choose id
        |> List.sortDescending
        |> List.tryHead

    let age =
        updated |> Option.map (fun time -> max 0. (DateTime.UtcNow - time).TotalSeconds)

    let started = launch |> Option.bind (number "started")
    let finished = launch |> Option.bind (number "finished")
    let exitCode = launch |> Option.bind (number "exit_code")

    let recent =
        speeds
        |> Array.filter (fun (step, _) -> step > 3)
        |> Array.rev
        |> Array.truncate 20
        |> Array.map snd
        |> Array.sort

    let secondsPerStep =
        if recent.Length = 0 then
            None
        else
            Some recent[recent.Length / 2]

    let lastLines =
        log
        |> lines
        |> Array.filter (String.IsNullOrWhiteSpace >> not)
        |> Array.rev
        |> Array.truncate 45
        |> Array.rev

    let alerts =
        lastLines
        |> Array.filter (fun line -> Regex.IsMatch(line, @"(?i)\b(error|exception|traceback|warning|failed)\b"))
        |> Array.rev
        |> Array.truncate 6
        |> Array.rev

    let checkpoints =
        Path.Combine(experimentRoot, "outputs", "axol", "cartesian_v1", name, "checkpoints")

    let latestCheckpoint =
        if Directory.Exists checkpoints then
            Directory.GetDirectories(checkpoints, "iter_*")
            |> Array.filter (fun directory -> File.Exists(Path.Combine(directory, "model", ".metadata")))
            |> Array.map Path.GetFileName
            |> Array.sortDescending
            |> Array.tryHead
            |> Option.defaultValue ""
        else
            ""

    {| name = name
       label = label
       status = runState started.IsSome finished.IsSome exitCode (age |> Option.exists (fun n -> n > 120.))
       iteration = step
       target = 1000
       started = nullable started
       finished = nullable finished
       exitCode = nullable exitCode
       secondsPerUpdate = nullable secondsPerStep
       remainingUpdateSeconds = nullable (secondsPerStep |> Option.map (fun n -> n * float (1000 - step)))
       logAgeSeconds = nullable age
       metrics = points
       recentLog = lastLines
       alerts = alerts
       checkpoint = latestCheckpoint
       resumeIteration = launch |> Option.bind (number "resume_iteration") |> nullable
       hostRssBytes = memoryValue "host_rss_bytes"
       hostAvailableBytes = memoryValue "host_available_bytes"
       hostSwapBytes = memoryValue "host_swap_bytes"
       hostSampleIteration = memoryValue "iteration" |}

let gpuSnapshot () =
    try
        let start = ProcessStartInfo("nvidia-smi")
        start.UseShellExecute <- false
        start.CreateNoWindow <- true
        start.RedirectStandardOutput <- true
        start.RedirectStandardError <- true
        start.ArgumentList.Add "--query-gpu=name,utilization.gpu,memory.used,memory.total,temperature.gpu,power.draw"
        start.ArgumentList.Add "--format=csv,noheader,nounits"
        use child = Process.Start(start)
        let output = child.StandardOutput.ReadToEndAsync()
        let errors = child.StandardError.ReadToEndAsync()

        if not (child.WaitForExit 2500) then
            child.Kill()
            Error "GPU query timed out"
        elif child.ExitCode <> 0 then
            Error "GPU statistics unavailable"
        else
            let firstLine = output.GetAwaiter().GetResult().Split('\n') |> Array.head
            let row = firstLine.Split(',') |> Array.map (fun v -> v.Trim())

            if row.Length <> 6 then
                Error "GPU response unavailable"
            else
                Ok(row[0], row[1..] |> Array.map finite)
    with error ->
        Error error.Message

let snapshot () =
    let download = json downloadReport
    let audit = json (Path.Combine(datasetRoot, "audit.json"))
    let gpu = gpuSnapshot ()

    let gpuName, values, gpuIssue =
        match gpu with
        | Ok(name, values) -> name, values, ""
        | Error issue -> "GPU unavailable", Array.create 5 None, issue

    let read field document =
        document |> Option.bind (number field) |> nullable

    let sourceDirectory = downloadReport.Replace("-download.json", "")

    {| generatedAt = DateTimeOffset.UtcNow.ToUnixTimeMilliseconds()
       refreshSeconds = 5
       experimentRoot = experimentRoot
       sourceDirectory = sourceDirectory
       datasetRoot = datasetRoot
       download =
        {| complete = download |> Option.exists (boolean "video_complete")
           verified = read "verified" download
           downloaded = read "downloaded" download
           bytes = read "bytes" download
           revision = download |> Option.bind (text "revision") |> Option.defaultValue "" |}
       conversion =
        {| complete = audit.IsSome
           frames = read "frames" audit
           windows = read "training_windows" audit |}
       gpu =
        {| name = gpuName
           utilization = nullable values[0]
           usedMiB = nullable values[1]
           totalMiB = nullable values[2]
           temperatureC = nullable values[3]
           powerW = nullable values[4]
           issue = gpuIssue |}
       runs =
        [| readRun "cartesian-1000" "Cartesian policy"
           readRun "joint-control-1000" "Joint-policy comparison" |]
       campaign =
        tail (32 * 1024) (Path.Combine(logs, "paired-experiment.log"))
        |> lines
        |> Array.filter (String.IsNullOrWhiteSpace >> not)
        |> Array.rev
        |> Array.truncate 12
        |> Array.rev |}
    |> JsonSerializer.SerializeToUtf8Bytes

type SnapshotMessage =
    | Publish of byte array
    | Read of AsyncReplyChannel<byte array>

let serve () =
    if port < 1024 || port > 65535 then
        invalidArg "port" "Choose a port between 1024 and 65535"

    let listener = new TcpListener(IPAddress.Loopback, port)
    listener.Start(32)
    let initial = snapshot ()

    let state =
        MailboxProcessor.Start(fun inbox ->
            let rec loop current =
                async {
                    let! message = inbox.Receive()

                    match message with
                    | Publish next -> return! loop next
                    | Read reply ->
                        reply.Reply current
                        return! loop current
                }

            loop initial)

    Async.Start(
        async {
            while true do
                do! Async.Sleep 5000

                try
                    state.Post(Publish(snapshot ()))
                with error ->
                    eprintfn "Monitor sampling failed: %s" error.Message
        }
    )

    let assets =
        [ "/", ("text/html; charset=utf-8", "monitor.html")
          "/monitor.js", ("text/javascript; charset=utf-8", "monitor.js")
          "/monitor.css", ("text/css; charset=utf-8", "monitor.css") ]
        |> Map.ofList

    let handle (client: TcpClient) =
        async {
            use connection = client

            try
                use deadline = new Threading.CancellationTokenSource(3000)
                use stream = connection.GetStream()
                let header = Array.zeroCreate<byte> 8192
                let mutable count, complete = 0, false

                while not complete && count < header.Length do
                    let! received =
                        stream.ReadAsync(header.AsMemory(count), deadline.Token).AsTask()
                        |> Async.AwaitTask

                    if received = 0 then
                        raise (IOException "Request ended")

                    count <- count + received
                    complete <- Encoding.ASCII.GetString(header, 0, count).Contains("\r\n\r\n")

                let request = Encoding.ASCII.GetString(header, 0, count).Split("\r\n")
                let first = request[0].Split(' ')

                let hostOk =
                    request
                    |> Array.exists (fun line ->
                        line.Equals($"Host: 127.0.0.1:{port}", StringComparison.OrdinalIgnoreCase))

                let path = if first.Length = 3 then first[1].Split('?')[0] else ""

                let! status, contentType, body =
                    async {
                        if not complete || not hostOk then
                            return "400 Bad Request", "text/plain", Encoding.UTF8.GetBytes "Invalid request"
                        elif first[0] <> "GET" then
                            return "405 Method Not Allowed", "text/plain", Encoding.UTF8.GetBytes "Read-only monitor"
                        elif path = "/api/progress" then
                            let! data = state.PostAndAsyncReply Read
                            return "200 OK", "application/json", data
                        else
                            match Map.tryFind path assets with
                            | Some(contentType, file) ->
                                return
                                    "200 OK", contentType, File.ReadAllBytes(Path.Combine(__SOURCE_DIRECTORY__, file))
                            | None -> return "404 Not Found", "text/plain", Encoding.UTF8.GetBytes "Not found"
                    }

                let response =
                    $"HTTP/1.1 {status}\r\nContent-Type: {contentType}\r\nContent-Length: {body.Length}\r\nCache-Control: no-store\r\nX-Content-Type-Options: nosniff\r\nContent-Security-Policy: default-src 'self'; script-src 'self'; style-src 'self'; connect-src 'self'; img-src 'self' data:; object-src 'none'; base-uri 'none'\r\nConnection: close\r\n\r\n"

                do!
                    stream.WriteAsync(Encoding.ASCII.GetBytes(response).AsMemory(), deadline.Token).AsTask()
                    |> Async.AwaitTask

                do! stream.WriteAsync(body.AsMemory(), deadline.Token).AsTask() |> Async.AwaitTask
            with
            | :? IOException
            | :? OperationCanceledException
            | :? SocketException -> ()
        }

    printfn "Axol training monitor: http://127.0.0.1:%d/ (read-only, refresh 5 seconds)" port

    while true do
        let client = listener.AcceptTcpClient()
        Async.Start(handle client)

if fsi.CommandLineArgs |> Array.contains "--check" then
    let sample =
        "{\"split\":\"validation\",\"iteration\":100,\"loss\":4,\"action_loss\":2}\n{\"split\":\"validation\",\"iteration\":100,\"loss\":8,\"action_loss\":4}\n{partial"

    let result = metrics sample

    assert
        (result.Length = 1
         && result[0].samples = 2
         && result[0].loss = 6.
         && result[0].actionLoss = 3.)

    assert
        (timings
            "Iteration 49: Hit counter: 49/50 | Loss: 8.15 | Time: 2.07s\n52 : iter_speed 2.04 seconds per iteration" = [| 49,
                                                                                                                           2.07
                                                                                                                           52,
                                                                                                                           2.04 |])

    assert (runState false false None false = "queued")
    assert (runState true false None true = "quiet")
    assert (runState true true (Some 1.) false = "failed")
    assert (runState true true (Some 0.) false = "completed")
    printfn "Monitor parser and status checks passed; no server started."
elif fsi.CommandLineArgs |> Array.contains "--snapshot" then
    snapshot () |> Encoding.UTF8.GetString |> printfn "%s"
else
    serve ()
