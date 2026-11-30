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

let seconds =
    match fsi.CommandLineArgs |> Array.skip 1 with
    | [||] -> 90
    | [| value |] ->
        match Int32.TryParse value with
        | true, n when n > 0 -> n
        | _ -> invalidArg "seconds" "Expected a positive whole number"
    | _ -> invalidArg "args" "Usage: dotnet fsi scripts/Test-QuicCameras.fsx [seconds]"

let percentile (samples: ResizeArray<float>) fraction =
    if samples.Count = 0 then
        Double.NaN
    else
        let sorted = samples |> Seq.sort |> Seq.toArray
        sorted[int (ceil (float sorted.Length * fraction)) - 1]

let run () =
    let profile = QuicCamera.load QuicCamera.directory
    printfn "Effective QUIC camera settings %A" profile
    let settings, secrets = SettingsRepository.Default().Load()

    let robot =
        SshRobotSession({ settings with Transport = TmoQuic }, secrets, printfn "%s")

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

        if sets = 0 then
            failwith "No fresh three-camera samples"
    finally
        try
            video.StopAsync().GetAwaiter().GetResult()
        finally
            session.StopAsync().GetAwaiter().GetResult()

run ()
