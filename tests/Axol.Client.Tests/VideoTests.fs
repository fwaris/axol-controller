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

type VideoSimulator(?requiresPipeline: bool) =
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
        if defaultArg requiresPipeline false then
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
                let deadline = DateTime.UtcNow.AddSeconds 5.0

                while (fst (video.Snapshot) |> Option.isSome) && DateTime.UtcNow < deadline do
                    do! Task.Delay 50

                match snd video.Snapshot with
                | VideoFailed _ -> ()
                | other -> failwithf "Expected isolated video fault, got %A" other

                Assert.Empty(video.TakeFrames())
            finally
                video.StopAsync().GetAwaiter().GetResult()
        }
