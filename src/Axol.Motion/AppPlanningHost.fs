namespace Axol.Motion

open System
open System.Buffers.Binary
open System.Collections.Concurrent
open System.Diagnostics
open System.IO
open System.IO.Compression
open System.Net
open System.Net.Sockets
open System.Security.Cryptography
open System.Text
open System.Text.Json
open System.Threading
open System.Threading.Tasks

type PlanningUpdate =
    { Generation: Guid
      Epoch: int64
      Progress: PlanningProgress }

module PlanningWire =
    let magic = Encoding.ASCII.GetBytes "AXOLMOTION1\n"
    let maxCompressed = 16 * 1024 * 1024
    let maxDecoded = 32 * 1024 * 1024

    let pathEncoding = "f64le-delta3-byteplanes-v1"

    // Lossless integer differences of IEEE-754 bits. Long, smooth columns compress
    // well when bytes of equal significance are adjacent in the existing gzip frame.
    let packTablePath (plan: JsonElement) =
        let path = plan.GetProperty "path"
        let count = path.GetArrayLength()

        if count < 1024 || count > 72001 then
            MotionResult.raw plan
        else
            let bytes = Array.zeroCreate<byte> (14 * 8 * count)
            let previous = Array2D.zeroCreate<uint64> 14 3
            let mutable index = 0

            for row in path.EnumerateArray() do
                if row.GetArrayLength() <> 14 then
                    invalidOp "Expected fourteen trajectory joints"

                let mutable joint = 0

                for sample in row.EnumerateArray() do
                    let mutable bits = BitConverter.DoubleToUInt64Bits(sample.GetDouble())

                    for order in 0..2 do
                        let difference = bits - previous[joint, order]
                        previous[joint, order] <- bits
                        bits <- difference

                    for plane in 0..7 do
                        bytes[(8 * joint + plane) * count + index] <- byte (bits >>> (8 * plane))

                    joint <- joint + 1

                index <- index + 1

            let packed = MotionResult.objectOf []

            for field in plan.EnumerateObject() do
                if field.Name <> "path" then
                    packed[field.Name] <- System.Text.Json.Nodes.JsonNode.Parse(field.Value.GetRawText())

            packed["packed_path"] <-
                MotionResult.value
                    {| encoding = pathEncoding
                       rows = count
                       data = Convert.ToBase64String bytes |}

            packed :> System.Text.Json.Nodes.JsonNode

    let read (stream: Stream) (token: CancellationToken) =
        task {
            let header = Array.zeroCreate<byte> 4
            do! stream.ReadExactlyAsync(header.AsMemory(), token)
            let length = BinaryPrimitives.ReadInt32BigEndian header

            if length < 1 || length > maxCompressed then
                invalidOp "Planning frame exceeds its compressed size bound"

            let bytes = Array.zeroCreate<byte> length
            do! stream.ReadExactlyAsync(bytes.AsMemory(), token)
            use input = new MemoryStream(bytes, false)
            use compressed = new GZipStream(input, CompressionMode.Decompress)
            use output = new MemoryStream()
            let buffer = Array.zeroCreate<byte> 65536
            let mutable reading = true

            while reading do
                let! count = compressed.ReadAsync(buffer.AsMemory(), token)

                if count = 0 then
                    reading <- false
                else
                    if output.Length + int64 count > int64 maxDecoded then
                        invalidOp "Planning frame exceeds its decoded size bound"

                    output.Write(buffer, 0, count)

            return output.ToArray()
        }

    let write (stream: Stream) (bytes: byte array) (token: CancellationToken) =
        task {
            if bytes.Length > maxDecoded then
                invalidOp "Planning result exceeds its decoded size bound"

            use output = new MemoryStream()

            do!
                task {
                    use compressed = new GZipStream(output, CompressionLevel.Fastest, true)
                    do! compressed.WriteAsync(bytes.AsMemory(), token)
                }

            let payload = output.ToArray()

            if payload.Length > maxCompressed then
                invalidOp "Planning result exceeds its compressed size bound"

            let header = Array.zeroCreate<byte> 4
            BinaryPrimitives.WriteInt32BigEndian(header, payload.Length)
            do! stream.WriteAsync(header.AsMemory(), token)
            do! stream.WriteAsync(payload.AsMemory(), token)
            do! stream.FlushAsync(token)
        }

/// Loopback-only app service. The robot reaches it over a dedicated reverse SSH
/// forward; authentication and model caching stay at this resource boundary.
type AppPlanningHost(?options: PlanningOptions, ?cacheRoot: string, ?useRustIk: bool) =
    let options = defaultArg options MotionPlanning.defaults
    let mutable elbowSpeed = options.TableReadyElbowRadPerSec

    let cacheRoot =
        defaultArg
            cacheRoot
            (Path.Combine(
                Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData),
                "Axol.Controller",
                "motion-models"
            ))

    let shutdown = new CancellationTokenSource()
    let gate = new SemaphoreSlim(1, 1)
    let listener = new TcpListener(IPAddress.Loopback, 0)
    let secret = RandomNumberGenerator.GetBytes 32 |> Convert.ToHexStringLower

    let authentication =
        Array.append PlanningWire.magic (Encoding.ASCII.GetBytes secret)

    let clients = ConcurrentDictionary<Guid, TcpClient>()
    let progress = Event<PlanningUpdate>()
    let mutable models: Map<string, MotionModel> = Map.empty

    let serve (client: TcpClient) =
        task {
            use client = client
            let id = Guid.NewGuid()
            clients.TryAdd(id, client) |> ignore

            try
                use stream = client.GetStream()

                use authenticationBudget =
                    CancellationTokenSource.CreateLinkedTokenSource shutdown.Token

                authenticationBudget.CancelAfter(TimeSpan.FromSeconds 5.)
                let header = Array.zeroCreate<byte> authentication.Length
                do! stream.ReadExactlyAsync(header.AsMemory(), authenticationBudget.Token)

                if not (CryptographicOperations.FixedTimeEquals(header, authentication)) then
                    invalidOp "App planning authentication refused"

                do! stream.WriteAsync([| 1uy |].AsMemory(), authenticationBudget.Token)
                use operation = CancellationTokenSource.CreateLinkedTokenSource shutdown.Token
                operation.CancelAfter(TimeSpan.FromSeconds 300.)
                let! bytes = PlanningWire.read stream operation.Token
                use request = JsonDocument.Parse(bytes)
                let envelope = request.RootElement

                if envelope.GetProperty("version").GetInt32() <> 1 then
                    invalidOp "Unsupported app planning protocol"

                let modelData = envelope.GetProperty "model"

                let fingerprint = MotionJson.text (modelData.GetProperty "profile_id")
                let definition = MotionJson.text (modelData.GetProperty "definition")

                let text = MotionJson.text (envelope.GetProperty "request")
                let context = envelope.GetProperty "context"
                use requestDocument = JsonDocument.Parse text
                let binding = MotionJson.optional "execution_binding" requestDocument.RootElement

                let generation, epoch =
                    match binding with
                    | Some value ->
                        Guid.Parse(MotionJson.text (value.GetProperty "generation")),
                        value.GetProperty("epoch").GetInt64()
                    | None -> Guid.Empty, -1L

                let watch = Stopwatch.StartNew()
                let mutable lastStage = ""
                let mutable lastReport = 0L

                let report item =
                    let now = watch.ElapsedMilliseconds

                    if item.Stage <> lastStage || now - lastReport >= 200L then
                        lastStage <- item.Stage
                        lastReport <- now

                        progress.Trigger
                            { Generation = generation
                              Epoch = epoch
                              Progress = item }

                let observeDisconnect =
                    task {
                        try
                            let byte = Array.zeroCreate<byte> 1
                            let! _ = stream.ReadAsync(byte.AsMemory(), operation.Token)
                            operation.Cancel()
                        with _ ->
                            ()
                    }

                let! response =
                    task {
                        try
                            if modelData.GetProperty("version").GetInt32() <> 1 then
                                invalidOp "Unsupported collision profile version"

                            if MotionJson.digest (Encoding.UTF8.GetBytes definition) <> fingerprint then
                                invalidOp "Collision profile fingerprint mismatch"

                            do! gate.WaitAsync(operation.Token)

                            try
                                let model =
                                    match models.TryFind fingerprint with
                                    | Some model -> model
                                    | None ->
                                        let model =
                                            MotionModel.loadWithIk (defaultArg useRustIk false) cacheRoot modelData

                                        models <-
                                            Map.add fingerprint model (if models.Count >= 4 then Map.empty else models)

                                        model

                                if model.Simulation <> envelope.GetProperty("simulate").GetBoolean() then
                                    invalidOp "Planning session mode mismatch"

                                let compute = Stopwatch.StartNew()

                                let! plan =
                                    MotionPlanning.plan
                                        { options with
                                            TableReadyElbowRadPerSec = Volatile.Read(&elbowSpeed) }
                                        model
                                        text
                                        context
                                        report
                                        operation.Token
                                    |> fun work -> Async.StartAsTask(work, cancellationToken = operation.Token)

                                let plan = WorkstationPreflight.desktop model text context plan operation.Token
                                compute.Stop()

                                let kind =
                                    requestDocument.RootElement.GetProperty("action").GetProperty("kind").GetString()

                                let compact =
                                    (kind = "preparation_default_table" || kind = "preparation_default_table_splayed")
                                    && (MotionJson.optional "path_encoding" envelope
                                        |> Option.exists (fun value -> value.GetString() = PlanningWire.pathEncoding))

                                let payload =
                                    if compact then
                                        PlanningWire.packTablePath plan
                                    else
                                        MotionResult.raw plan

                                return
                                    MotionResult.objectOf
                                        [ "ok", MotionResult.value true
                                          "desktop_plan_seconds", MotionResult.value compute.Elapsed.TotalSeconds
                                          "plan", payload ]
                            finally
                                gate.Release() |> ignore
                        with
                        | :? OperationCanceledException ->
                            return
                                MotionResult.objectOf
                                    [ "ok", MotionResult.value false
                                      "error", MotionResult.value "App planning cancelled or timed out" ]
                        | error ->
                            return
                                MotionResult.objectOf
                                    [ "ok", MotionResult.value false
                                      "error", MotionResult.value (MotionGeometry.errorText error) ]
                    }

                if not operation.IsCancellationRequested then
                    do! PlanningWire.write stream (Encoding.UTF8.GetBytes(response.ToJsonString())) operation.Token

                operation.Cancel()

                try
                    do! observeDisconnect
                with _ ->
                    ()
            with
            | :? OperationCanceledException -> ()
            | :? IOException -> ()
            | :? SocketException -> ()
            | _ -> ()

            clients.TryRemove id |> ignore
        }

    do listener.Start(4)

    let serving =
        task {
            try
                while not shutdown.IsCancellationRequested do
                    let! client = listener.AcceptTcpClientAsync(shutdown.Token)
                    client.NoDelay <- true
                    Task.Run(fun () -> serve client :> Task) |> ignore
            with
            | :? OperationCanceledException -> ()
            | :? ObjectDisposedException -> ()
        }

    member _.ConfigureTableReadyElbowSpeed(value) =
        Volatile.Write(&elbowSpeed, TableReadyElbowSpeed.require value)

    member _.Port = (listener.LocalEndpoint :?> IPEndPoint).Port
    member _.Token = secret
    member _.Progress = progress.Publish

    member _.StopAsync() =
        task {
            if not shutdown.IsCancellationRequested then
                shutdown.Cancel()
                listener.Stop()

                for KeyValue(_, client) in clients do
                    client.Dispose()

            try
                do! serving
            with _ ->
                ()
        }

    interface IDisposable with
        member this.Dispose() =
            this.StopAsync().GetAwaiter().GetResult()
