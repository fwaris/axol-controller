namespace Axol.Client

open System
open System.Collections.Concurrent
open System.Diagnostics
open System.IO
open System.IO.Pipes
open System.Text
open System.Text.Json
open System.Threading
open System.Threading.Tasks

/// A worker can be reused only after a complete correlated response. Cancellation
/// closes that worker, keeping late predictions out of subsequent observations.
module internal RustPolicy =
    type private Worker =
        { Pipe: NamedPipeServerStream
          Process: Process
          Reader: StreamReader }

    let private idle = ConcurrentBag<Worker>()
    let mutable private sequence = 0L

    let private close (worker: Worker) =
        worker.Pipe.Dispose()
        worker.Reader.Dispose()

        try
            if not worker.Process.HasExited then
                worker.Process.Kill(true)
        finally
            worker.Process.Dispose()

    let private start (token: CancellationToken) =
        task {
            let key = Guid.NewGuid().ToString("N")

            let pipe =
                new NamedPipeServerStream(
                    "axol-backend-" + key,
                    PipeDirection.InOut,
                    1,
                    PipeTransmissionMode.Byte,
                    PipeOptions.Asynchronous ||| PipeOptions.CurrentUserOnly
                )

            let info =
                ProcessStartInfo(
                    Path.Combine(AppContext.BaseDirectory, "axol-backend.exe"),
                    UseShellExecute = false,
                    CreateNoWindow = true
                )

            info.ArgumentList.Add "serve"
            info.ArgumentList.Add key
            let child = new Process(StartInfo = info)

            let worker =
                { Pipe = pipe
                  Process = child
                  Reader = new StreamReader(pipe, Encoding.UTF8, false, 4096, true) }

            try
                if not (child.Start()) then
                    invalidOp "Could not start Rust policy backend"

                use linked = CancellationTokenSource.CreateLinkedTokenSource(token)
                let exited = child.WaitForExitAsync(linked.Token)
                let connected = pipe.WaitForConnectionAsync(linked.Token)
                let! first = Task.WhenAny(exited, connected)

                if first = exited then
                    invalidOp "Rust policy backend exited during startup"

                do! connected
                linked.Cancel()
                return worker
            with error ->
                pipe.Dispose()
                worker.Reader.Dispose()

                try
                    if not child.HasExited then
                        child.Kill(true)
                with :? InvalidOperationException ->
                    ()

                child.Dispose()
                return raise error
        }

    let predict
        (settings: BackendSettings)
        (endpoint: string)
        (model: string)
        (contract: JsonElement option)
        (extra: string)
        (prompt: string)
        (png: ReadOnlyMemory<byte>)
        (token: CancellationToken)
        =
        task {
            token.ThrowIfCancellationRequested()

            let! worker =
                match idle.TryTake() with
                | true, worker when not worker.Process.HasExited -> Task.FromResult worker
                | true, worker ->
                    close worker
                    start token
                | _ -> start token

            try
                let id = Interlocked.Increment &sequence
                use parameters = JsonDocument.Parse extra

                let header =
                    JsonSerializer.Serialize
                        {| version = 1
                           id = id
                           command = "predict"
                           timeout_ms = settings.InferenceTimeoutMs
                           poll_ms = settings.PollIntervalMs
                           frames = 33
                           fps = 15
                           size = "320x192"
                           endpoint = endpoint
                           png_bytes = png.Length
                           serving =
                            {| model = model
                               prompt = prompt
                               extra_params = parameters.RootElement
                               contract = contract |} |}

                let bytes = Encoding.UTF8.GetBytes(header + "\n")

                if bytes.Length > 65536 || png.Length > 1048576 then
                    invalidOp "Policy request exceeds backend limits"

                do! worker.Pipe.WriteAsync(bytes.AsMemory(), token)
                do! worker.Pipe.WriteAsync(png, token)
                do! worker.Pipe.FlushAsync(token)
                let! reply = worker.Reader.ReadLineAsync(token)

                use document =
                    JsonDocument.Parse(
                        reply
                        |> Option.ofObj
                        |> Option.defaultWith (fun () -> invalidOp "Rust policy backend disconnected")
                    )

                let value = document.RootElement

                if
                    value.GetProperty("version").GetInt32() <> 1
                    || value.GetProperty("id").GetInt64() <> id
                then
                    invalidOp "Mismatched Rust policy response"

                match value.TryGetProperty "error" with
                | true, error ->
                    invalidOp (error.GetString() |> Option.ofObj |> Option.defaultValue "Rust inference failed")
                | _ -> ()

                let rows =
                    value.GetProperty("result").EnumerateArray()
                    |> Seq.map (fun r -> r.EnumerateArray() |> Seq.map _.GetDouble() |> Seq.toList)
                    |> Seq.toList

                if idle.Count < 2 then idle.Add worker else close worker
                return rows
            with error ->
                close worker
                return raise error
        }
