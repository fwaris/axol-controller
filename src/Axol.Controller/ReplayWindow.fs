namespace Axol.Controller

open System
open System.Diagnostics
open System.IO.Pipes
open System.IO
open System.Text.Json
open System.Threading
open Avalonia.Controls
open Avalonia.FuncUI.Hosts
open Avalonia

/// Offline observation preview has no controller session or motion authority.
module ReplayWindow =
    let create mode directory =
        let window =
            HostWindow(Title = "Recorded Cartesian preview", Width = 650., Height = 330.)

        let label =
            TextBlock(Margin = Thickness(20.), TextWrapping = Avalonia.Media.TextWrapping.Wrap)

        window.Content <- label
        let show (message: string) = label.Text <- message
        let lifetime = new CancellationTokenSource()
        window.Closed.Add(fun _ -> lifetime.Cancel())
        show "Loading recorded observation…"

        window.Opened.Add(fun _ ->
            task {
                try
                    let info =
                        ProcessStartInfo(Path.Combine(AppContext.BaseDirectory, "axol-backend.exe"))

                    info.UseShellExecute <- false
                    info.CreateNoWindow <- true
                    info.RedirectStandardOutput <- true
                    info.RedirectStandardError <- true

                    let session = Guid.NewGuid().ToString("N")

                    use pipe =
                        new NamedPipeServerStream(
                            "axol-backend-" + session,
                            PipeDirection.InOut,
                            1,
                            PipeTransmissionMode.Byte,
                            PipeOptions.Asynchronous ||| PipeOptions.CurrentUserOnly
                        )

                    info.ArgumentList.Add "serve"
                    info.ArgumentList.Add session

                    use child =
                        Process.Start info
                        |> Option.ofObj
                        |> Option.defaultWith (fun () -> invalidOp "Rust backend did not start")

                    use registration =
                        lifetime.Token.Register(fun () ->
                            try
                                if not child.HasExited then
                                    child.Kill(true)
                            with :? InvalidOperationException ->
                                ())

                    let errors = child.StandardError.ReadToEndAsync()
                    use budget = CancellationTokenSource.CreateLinkedTokenSource(lifetime.Token)
                    let settings = Axol.Client.BackendSettings.load ()

                    budget.CancelAfter(
                        TimeSpan.FromMilliseconds(float settings.InferenceTimeoutMs)
                        + TimeSpan.FromSeconds 10.
                    )

                    try
                        do! pipe.WaitForConnectionAsync(budget.Token)
                        use writer = new StreamWriter(pipe, System.Text.UTF8Encoding(false), 4096, true)
                        use reader = new StreamReader(pipe, System.Text.Encoding.UTF8, false, 4096, true)

                        let _, policy =
                            Axol.Client.TaskWorkspaceStore.loadFrom (Axol.Client.TaskWorkspaceStore.path ())

                        let request =
                            JsonSerializer.Serialize
                                {| version = 1
                                   id = 1
                                   endpoint = policy.Endpoint
                                   planner = settings
                                   command = mode
                                   timeout_ms = settings.InferenceTimeoutMs
                                   poll_ms = settings.PollIntervalMs
                                   directory = directory
                                   model = settings.ReplayModelPath |}

                        do! writer.WriteLineAsync(request)
                        do! writer.FlushAsync()
                        let! line = reader.ReadLineAsync(budget.Token)

                        use result =
                            JsonDocument.Parse(
                                line
                                |> Option.ofObj
                                |> Option.defaultWith (fun () -> invalidOp "Backend disconnected")
                            )

                        let reply = result.RootElement

                        if
                            reply.GetProperty("id").GetInt32() <> 1
                            || reply.GetProperty("version").GetInt32() <> 1
                        then
                            invalidOp "Invalid backend reply"

                        match reply.TryGetProperty "error" with
                        | true, error ->
                            invalidOp (
                                error.GetString()
                                |> Option.ofObj
                                |> Option.defaultValue "Backend request failed"
                            )
                        | _ -> ()

                        let value = reply.GetProperty("result")
                        let number (name: string) = value.GetProperty(name).GetDouble()

                        show (
                            sprintf
                                "%s\n\nObservation %s\nPolicy source   %s\nPolicy or recording read   %.2f ms\nCartesian planning   %.3f ms\nTrajectory   %d samples over %.3f s"
                                (value.GetProperty("preview").GetString())
                                (value.GetProperty("observation_id").GetString())
                                (value.GetProperty("policy_source").GetString())
                                (number "policy_ms")
                                (number "planning_ms")
                                (value.GetProperty("sample_count").GetInt32())
                                (number "duration_s")
                        )
                    finally
                        pipe.Dispose()

                        if not child.HasExited && not (child.WaitForExit(100)) then
                            child.Kill(true)

                    let! detail = errors

                    if child.ExitCode <> 0 then
                        invalidOp detail
                with
                | :? OperationCanceledException when lifetime.IsCancellationRequested -> ()
                | :? OperationCanceledException -> show "Backend preview timed out"
                | error -> show error.Message
            }
            |> ignore)

        window
