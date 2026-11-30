namespace Axol.Client.Tests

open System
open System.Buffers.Binary
open System.Diagnostics
open System.IO
open System.Net
open System.Net.Sockets
open System.Text
open System.Threading.Tasks
open Axol.Client
open Xunit

type VideoSimulator(?requiresPipeline: bool, ?hevc: bool) =
    let root = Path.GetFullPath(Path.Combine(__SOURCE_DIRECTORY__, "../.."))

    let port =
        use listener = new TcpListener(IPAddress.Loopback, 0)
        listener.Start()
        (listener.LocalEndpoint :?> IPEndPoint).Port

    let start =
        ProcessStartInfo(
            Environment.GetEnvironmentVariable "AXOL_TEST_PYTHON"
            |> Option.ofObj
            |> Option.defaultValue (Path.Combine(root, ".venv/Scripts/python.exe"))
        )

    do
        if defaultArg hevc false then
            start.ArgumentList.Add(Path.Combine(root, "robot/tests/hevc_stream_fixture.py"))
        elif defaultArg requiresPipeline false then
            start.ArgumentList.Add(Path.Combine(root, "robot/tests/video_pipeline_fixture.py"))
        else
            start.ArgumentList.Add(Path.Combine(root, "robot/video_server.py"))
            start.ArgumentList.Add "--simulate"
            start.ArgumentList.Add "--port"

        start.ArgumentList.Add(string port)
        start.UseShellExecute <- false
        start.CreateNoWindow <- true
        start.RedirectStandardOutput <- true
        start.RedirectStandardError <- true
        start.Environment.Remove "AXOL_CONTROLLER_VIDEO_TOKEN" |> ignore

    let server =
        Process.Start start
        |> Option.ofObj
        |> Option.defaultWith (fun () -> failwith "Video simulator failed to start.")

    do
        let ready =
            server.StandardOutput.ReadLineAsync().WaitAsync(TimeSpan.FromSeconds 5.0).GetAwaiter().GetResult()

        if
            ready
            |> Option.ofObj
            |> Option.exists (fun text -> text.StartsWith "VIDEO_READY")
            |> not
        then
            failwith "Video simulator failed before readiness."

    member _.Access: CameraAccess =
        { Endpoint = Uri $"ws://127.0.0.1:{port}/video"
          Token = "simulation" }

    member _.Terminate() =
        if not server.HasExited then
            server.Kill true

        server.WaitForExit()

    interface IDisposable with
        member this.Dispose() =
            this.Terminate()
            server.Dispose()

[<CollectionDefinition("Video diagnostics environment", DisableParallelization = true)>]
type VideoDiagnosticsCollection() = class end

[<Collection("Video diagnostics environment")>]
module VideoTests =
    [<Fact>]
    let ``video pipelines exactly one bounded three-camera burst across network latency`` () =
        task {
            use simulator = new VideoSimulator(requiresPipeline = true)
            let video = VideoRuntime()

            try
                video.Start simulator.Access
                let deadline = DateTime.UtcNow.AddSeconds 5.

                while video.PeekFrames().Count < 3 && DateTime.UtcNow < deadline do
                    do! Task.Delay 20

                let first = video.PeekFrames()
                Assert.Equal(3, first.Count)
                do! Task.Delay 900
                let current = video.TakeFrames()
                Assert.Equal(3, current.Count)

                for slot in CameraSlot.all do
                    Assert.True(current[slot].Sequence > first[slot].Sequence)
                    Assert.True(VideoProtocol.isFresh current[slot])

                match snd video.Snapshot with
                | VideoStreaming _ -> ()
                | other -> failwithf "Bounded pipeline ended: %A" other
            finally
                video.StopAsync().GetAwaiter().GetResult()
        }

    [<Fact>]
    let ``Frame reads do not wait for a blocked lifecycle subscriber`` () =
        task {
            use simulator = new VideoSimulator(requiresPipeline = true)
            let video = VideoRuntime()
            use release = new Threading.ManualResetEventSlim(false)

            let entered =
                TaskCompletionSource<unit>(TaskCreationOptions.RunContinuationsAsynchronously)

            video.Changed.Add (function
                | VideoStreaming _ when entered.TrySetResult() -> release.Wait(TimeSpan.FromSeconds 2.) |> ignore
                | _ -> ())

            try
                video.Start simulator.Access
                do! entered.Task.WaitAsync(TimeSpan.FromSeconds 5.)
                let timer = Stopwatch.StartNew()
                let _, state = video.Snapshot
                video.TakeFrames() |> ignore
                video.PeekFrames() |> ignore
                Assert.True(timer.Elapsed.TotalMilliseconds < 100., $"Frame reads waited {timer.Elapsed}")

                match state with
                | VideoStreaming _ -> ()
                | other -> failwithf "Expected already-published state: %A" other
            finally
                release.Set()
                video.StopAsync().GetAwaiter().GetResult()
        }

    let private feeds =
        "\"feeds\":[{\"slot\":\"overhead\",\"serial\":\"1\",\"status\":\"live\",\"detail\":\"preview\"},{\"slot\":\"left_arm\",\"serial\":\"2\",\"status\":\"opening\",\"detail\":\"preview\"},{\"slot\":\"right_arm\",\"serial\":\"3\",\"status\":\"disabled\",\"detail\":\"preview\"}]"

    let private packet age =
        let header =
            Encoding.UTF8.GetBytes(
                "{\"version\":1,"
                + feeds
                + ",\"frame\":{\"slot\":\"overhead\",\"sequence\":1,\"width\":640,\"height\":400,\"age_ms\":"
                + string age
                + "}}"
            )

        let result = Array.zeroCreate<byte> (4 + header.Length + 4)
        BinaryPrimitives.WriteUInt32LittleEndian(result.AsSpan(0, 4), uint32 header.Length)
        header.CopyTo(result, 4)
        [| 0xFFuy; 0xD8uy; 0xFFuy; 0xD9uy |].CopyTo(result, 4 + header.Length)
        result

    [<Fact>]
    let ``protocol rejects oversized malformed and stale camera data`` () =
        Assert.Throws<InvalidDataException>(fun () -> VideoProtocol.parse Guid.Empty [| 0uy |] |> ignore)
        |> ignore

        let oversized = Array.zeroCreate<byte> (VideoProtocol.maxPacket + 1)

        Assert.Throws<InvalidDataException>(fun () -> VideoProtocol.parse Guid.Empty oversized |> ignore)
        |> ignore

        let stale = VideoProtocol.parse Guid.Empty (packet 701)
        Assert.True stale.Frame.IsNone
        let valid = VideoProtocol.parse Guid.Empty (packet 0)
        Assert.Equal(DisabledCamera, valid.Feeds[RightWrist].Condition)
        let corrupted = packet 0
        corrupted[corrupted.Length - 1] <- 0uy

        Assert.Throws<InvalidDataException>(fun () -> VideoProtocol.parse Guid.Empty corrupted |> ignore)
        |> ignore

        let old =
            { valid.Frame.Value with
                ReceivedAt = Stopwatch.GetTimestamp() - Stopwatch.Frequency }

        Assert.False(VideoProtocol.isFresh old)

    [<Fact>]
    let ``stream keeps latest frames reconnects with a new generation and clears on loss`` () =
        task {
            use simulator = new VideoSimulator()
            let video = VideoRuntime()
            let changes = System.Collections.Concurrent.ConcurrentQueue<VideoState>()
            video.Changed.Add changes.Enqueue

            let awaitFrames () =
                task {
                    let deadline = DateTime.UtcNow.AddSeconds 8.0
                    let mutable slots = Map.empty

                    while slots.Count < 3 && DateTime.UtcNow < deadline do
                        slots <- Map.fold (fun all slot frame -> Map.add slot frame all) slots (video.TakeFrames())
                        do! Task.Delay 50

                    Assert.Equal(3, slots.Count)
                    return slots
                }

            try
                video.Start(simulator.Access)
                let! first = awaitFrames ()
                let generation = first[Head].Session
                changes.Clear()
                do! Task.Delay 600
                let latest = video.TakeFrames()
                Assert.InRange(latest.Count, 1, 3)
                Assert.Empty changes

                for slot, frame in latest |> Map.toList do
                    Assert.True(frame.Sequence > first[slot].Sequence)

                do! video.StopAsync().WaitAsync(TimeSpan.FromSeconds 5.0)
                Assert.Empty(video.TakeFrames())
                Assert.Equal(VideoStopped, snd video.Snapshot)
                do! Task.Delay 300
                video.Start(simulator.Access)
                let! second = awaitFrames ()
                Assert.NotEqual(generation, second[Head].Session)
                simulator.Terminate()
                // Retries may retain a stale image; they cannot keep it inference-eligible.
                do! Task.Delay 1000
                Assert.Empty(video.PeekFrames())
                let deadline = DateTime.UtcNow.AddSeconds 12.0

                while (fst (video.Snapshot) |> Option.isSome) && DateTime.UtcNow < deadline do
                    do! Task.Delay 50

                match snd video.Snapshot with
                | VideoFailed _ -> ()
                | other -> failwithf "Expected isolated video fault, got %A" other

                Assert.Empty(video.TakeFrames())
            finally
                video.StopAsync().GetAwaiter().GetResult()
        }

    [<Fact>]
    let ``HEVC stream decodes once and inference selects a local fresh frame`` () =
        task {
            use simulator = new VideoSimulator(hevc = true)
            let video = VideoRuntime()

            try
                video.Start simulator.Access
                let deadline = DateTime.UtcNow.AddSeconds 8.

                while video.PeekFrames().Count < 3 && DateTime.UtcNow < deadline do
                    do! Task.Delay 20

                Assert.True(video.PeekFrames().Count = 3, sprintf "%A" video.Snapshot)

                let! first =
                    PolicyClient.captureWithCancellation (Some simulator.Access) false Threading.CancellationToken.None

                let raw = first |> Result.defaultWith failwith
                Assert.Contains("local_frame_id", raw)
                Assert.DoesNotContain("images", raw)
                let metadata = PolicyClient.cameraMetadata raw
                Assert.Contains("stream_generation", metadata)
                let images = TaskVision.images raw
                Assert.Equal(4, images.Length)

                let! second =
                    PolicyClient.captureWithCancellation (Some simulator.Access) false Threading.CancellationToken.None

                Assert.NotEqual<string>(raw, second |> Result.defaultWith failwith)

                for _, frame in video.PeekFrames() |> Map.toList do
                    Assert.True(frame.Bgra.IsSome)
                    Assert.Empty frame.Jpeg
            finally
                video.StopAsync().GetAwaiter().GetResult()
        }

    [<Fact>]
    let ``HEVC inspection retains frame one despite startup age while inference rejects it`` () =
        task {
            let directory =
                Path.Combine(Path.GetTempPath(), "axol-video-inspection-" + Guid.NewGuid().ToString("N"))

            let previous = Environment.GetEnvironmentVariable "AXOL_VIDEO_INSPECTION_PATH"
            Directory.CreateDirectory directory |> ignore
            Environment.SetEnvironmentVariable("AXOL_VIDEO_INSPECTION_PATH", directory)
            use simulator = new VideoSimulator(hevc = true)

            let access =
                { simulator.Access with
                    Token = "inspection_late_first" }

            let video = VideoRuntime()

            try
                video.Start access
                let deadline = DateTime.UtcNow.AddSeconds 8.

                let metadataPath =
                    Path.Combine(directory, "00000000000000000000000000000010-1", "frame.json")

                while not (File.Exists metadataPath) && DateTime.UtcNow < deadline do
                    do! Task.Delay 20

                Assert.True(File.Exists metadataPath, sprintf "%A" video.Snapshot)
                use metadata = System.Text.Json.JsonDocument.Parse(File.ReadAllText metadataPath)
                Assert.Equal(1L, metadata.RootElement.GetProperty("frame_id").GetInt64())
                Assert.Equal(4, Directory.GetFiles(directory, "*.png", SearchOption.AllDirectories).Length)

                let! observed =
                    PolicyClient.captureWithCancellation (Some access) false Threading.CancellationToken.None

                use observation =
                    System.Text.Json.JsonDocument.Parse(observed |> Result.defaultWith failwith)

                for camera in observation.RootElement.GetProperty("cameras").EnumerateArray() do
                    Assert.True(camera.GetProperty("frame_id").GetInt64() > 1L)
            finally
                video.StopAsync().GetAwaiter().GetResult()
                Environment.SetEnvironmentVariable("AXOL_VIDEO_INSPECTION_PATH", previous)
                Directory.Delete(directory, true)
        }

    [<Fact>]
    let ``HEVC reference gap recovers at the next keyframe`` () =
        task {
            use simulator = new VideoSimulator(hevc = true)
            let video = VideoRuntime()
            let access = { simulator.Access with Token = "skip" }

            try
                video.Start access
                let deadline = DateTime.UtcNow.AddSeconds 10.

                let recovered frames =
                    Map.count frames = 3
                    && Map.forall (fun _ (frame: CameraFrame) -> frame.Sequence >= 10L) frames

                let mutable frames = video.PeekFrames()

                while not (recovered frames) && DateTime.UtcNow < deadline do
                    do! Task.Delay 20
                    frames <- video.PeekFrames()

                Assert.True(recovered frames, sprintf "%A" video.Snapshot)
                Assert.All(frames.Values, fun frame -> Assert.True(frame.Sequence >= 10L))
            finally
                video.StopAsync().GetAwaiter().GetResult()
        }


module StreamClockTests =
    [<Fact>]
    let ``Clock observations expire and renewed bounds recover without making stale images fresh`` () =
        let initial = StreamClock.observe 0.2 0. 100. []
        Assert.Equal(Some 0.5, StreamClock.ageUpper 0.5 100.4 100. initial)
        Assert.Equal(None, StreamClock.ageUpper 6. 105.9 105.8 initial)
        let renewed = StreamClock.observe 6. 5.8 105.85 initial
        let age = StreamClock.ageUpper 6. 105.95 105.9 renewed |> Option.get
        Assert.InRange(age, 0.149999, 0.150001)
        Assert.True((StreamClock.ageUpper 6. 105.95 100. renewed |> Option.get) > 5.)

    [<Fact>]
    let ``A shifted handshake is not trusted and the next echoed probe reanchors the stream`` () =
        let old = StreamClock.observe 0.1 0. 100. []
        Assert.Equal(None, StreamClock.ageUpper 0.1 110.05 110. old)
        let clocks = StreamClock.observe 0.3 0.15 110.2 old
        Assert.InRange(StreamClock.ageUpper 0.3 110.3 110.2 clocks |> Option.get, 0.149999, 0.150001)

        Assert.Throws<ArgumentException>(fun () -> StreamClock.ageUpper 0.3 110.3 110.4 clocks |> ignore)
        |> ignore

        Assert.Throws<ArgumentException>(fun () -> StreamClock.observe 0.3 0.15 Double.NaN clocks |> ignore)
        |> ignore

    [<Fact>]
    let ``HEVC clock shift recovers and then supplies only a fresh synchronized observation`` () =
        task {
            use simulator = new VideoSimulator(hevc = true)
            let video = VideoRuntime()

            let access =
                { simulator.Access with
                    Token = "clock_drift" }

            try
                video.Start access
                let deadline = DateTime.UtcNow.AddSeconds 8.

                while video.PeekFrames().Count < 3 && DateTime.UtcNow < deadline do
                    do! Task.Delay 20

                Assert.Equal(3, video.PeekFrames().Count)

                let! captured =
                    PolicyClient.captureWithCancellation (Some access) false Threading.CancellationToken.None

                Assert.True(Result.isOk captured, sprintf "%A" video.Snapshot)
            finally
                video.StopAsync().GetAwaiter().GetResult()
        }


    [<Fact>]
    let ``HEVC transport reconnects without replacing the video job or granting motion`` () =
        task {
            use simulator = new VideoSimulator(hevc = true)
            let video = VideoRuntime()

            let access =
                { simulator.Access with
                    Token = "disconnect_once" }

            let failures = System.Collections.Concurrent.ConcurrentQueue<string>()

            video.Changed.Add (function
                | VideoFailed reason -> failures.Enqueue reason
                | _ -> ())

            try
                video.Start access
                let before = fst video.Snapshot
                let deadline = DateTime.UtcNow.AddSeconds 10.

                while (video.PeekFrames() |> Map.forall (fun _ frame -> frame.Sequence < 8L))
                      && DateTime.UtcNow < deadline do
                    do! Task.Delay 20

                Assert.True(video.PeekFrames().Count = 3, sprintf "%A; failures %A" video.Snapshot (failures.ToArray()))
                Assert.All(video.PeekFrames().Values, fun frame -> Assert.True(frame.Sequence >= 8L))
                Assert.Equal(before, fst video.Snapshot)
                Assert.Empty failures
            finally
                video.StopAsync().GetAwaiter().GetResult()
        }

    [<Fact>]
    let ``Healthy HEVC recovery resets the consecutive retry budget across five later hiccups`` () =
        task {
            use simulator = new VideoSimulator(hevc = true)
            let video = VideoRuntime()

            let access =
                { simulator.Access with
                    Token = "disconnect_repeated" }

            let failures = System.Collections.Concurrent.ConcurrentQueue<string>()

            video.Changed.Add (function
                | VideoFailed reason -> failures.Enqueue reason
                | _ -> ())

            try
                video.Start access
                let before = fst video.Snapshot
                let deadline = DateTime.UtcNow.AddSeconds 35.

                let allCamerasRecovered () =
                    let frames = video.PeekFrames()

                    frames.Count = 3
                    && (frames |> Map.forall (fun _ frame -> frame.Sequence >= 40L))

                while not (allCamerasRecovered ()) && DateTime.UtcNow < deadline && failures.IsEmpty do
                    do! Task.Delay 50

                Assert.Empty failures
                let current = video.PeekFrames()
                Assert.Equal(3, current.Count)
                Assert.All(current.Values, fun frame -> Assert.True(frame.Sequence >= 40L))
                Assert.Equal(before, fst video.Snapshot)
            finally
                video.StopAsync().GetAwaiter().GetResult()
        }

module QuicCameraTests =
    [<Fact>]
    let ``partial camera profile retains defaults and rejects invalid values`` () =
        let settings = QuicCamera.parse """{"retentionMs":650}"""

        Assert.Equal(
            { QuicCamera.defaults with
                RetentionMs = 650 },
            settings
        )

        for json in
            [ """{"staleAfterMs":11000}"""
              """{"retentionMs":0}"""
              """{"wrong":5}"""
              """{"admissionMs":1,"admissionMs":2}""" ] do
            Assert.ThrowsAny<Exception>(fun () -> QuicCamera.parse json |> ignore) |> ignore

    [<Fact>]
    let ``late camera frame returns on the original read after stale notification`` () =
        task {
            let mutable reads = 0

            let frame =
                TaskCompletionSource<int>(TaskCreationOptions.RunContinuationsAsynchronously)

            let receive _ =
                reads <- reads + 1
                frame.Task

            let! value =
                QuicCamera.readFrame
                    { QuicCamera.defaults with
                        StaleAfterMs = 10 }
                    (fun () -> frame.SetResult 42)
                    receive
                    System.Threading.CancellationToken.None

            Assert.Equal(42, value)
            Assert.Equal(1, reads)
        }

    [<Fact>]
    let ``a silent camera read is cancelled at its configured reconnect deadline`` () =
        task {
            let config =
                { QuicCamera.defaults with
                    StaleAfterMs = 5
                    ReconnectAfterMs = 35 }

            let receive (token: System.Threading.CancellationToken) =
                task { do! Task.Delay(System.Threading.Timeout.Infinite, token) }

            let! _ =
                Assert.ThrowsAnyAsync<OperationCanceledException>(fun () ->
                    QuicCamera.readFrame config ignore receive System.Threading.CancellationToken.None :> Task)

            return ()
        }
