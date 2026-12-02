namespace Axol.Client

open System
open System.IO
open System.Text.Json
open System.Threading
open System.Threading.Tasks

module QuicCamera =
    type Settings =
        { AdmissionMs: int
          RetentionMs: int
          PartialTimeoutMs: int
          KeepAliveMs: int
          StaleAfterMs: int
          ReconnectAfterMs: int }

    let defaults =
        { AdmissionMs = 150
          RetentionMs = 400
          PartialTimeoutMs = 400
          KeepAliveMs = 1000
          StaleAfterMs = 3000
          ReconnectAfterMs = 10000 }

    let directory =
        Path.Combine(
            Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData),
            "Axol.Controller",
            "quic"
        )

    let parse (json: string) =
        use doc = JsonDocument.Parse json
        let mutable seen = Set.empty
        let mutable result = defaults

        for property in doc.RootElement.EnumerateObject() do
            let key = property.Name

            if Set.contains key seen then
                invalidOp $"Duplicate camera setting {key}"

            seen <- Set.add key seen
            let value = property.Value.GetInt32()

            if value < 1 || value > 60000 then
                invalidOp $"{key} must be between 1 and 60000 ms"

            result <-
                match key with
                | "admissionMs" -> { result with AdmissionMs = value }
                | "retentionMs" -> { result with RetentionMs = value }
                | "partialTimeoutMs" -> { result with PartialTimeoutMs = value }
                | "keepAliveMs" when value >= 100 && value <= 4000 -> { result with KeepAliveMs = value }
                | "keepAliveMs" -> invalidOp "keepAliveMs must be between 100 and 4000 ms"
                | "staleAfterMs" -> { result with StaleAfterMs = value }
                | "reconnectAfterMs" -> { result with ReconnectAfterMs = value }
                | _ -> invalidOp $"Unknown camera setting {key}"

        if result.StaleAfterMs > result.ReconnectAfterMs then
            invalidOp "staleAfterMs must be <= reconnectAfterMs"

        result

    let load root =
        let custom =
            Environment.GetEnvironmentVariable "AXOL_QUIC_CAMERA_CONFIG"
            |> Option.ofObj
            |> Option.filter (String.IsNullOrWhiteSpace >> not)

        let appPath = Path.Combine(root, "camera.json")
        let useDefaultPath = File.Exists(appPath) || custom.IsNone

        let path = if useDefaultPath then appPath else Option.get custom

        try
            File.ReadAllText(path) |> parse
        with
        | :? FileNotFoundException
        | :? DirectoryNotFoundException when useDefaultPath -> defaults
        | error -> raise (InvalidDataException($"Invalid QUIC camera settings in {path}: {error.Message}", error))

    let save root settings =
        let json =
            JsonSerializer.Serialize
                {| admissionMs = settings.AdmissionMs
                   retentionMs = settings.RetentionMs
                   partialTimeoutMs = settings.PartialTimeoutMs
                   keepAliveMs = settings.KeepAliveMs
                   staleAfterMs = settings.StaleAfterMs
                   reconnectAfterMs = settings.ReconnectAfterMs |}

        parse json |> ignore
        Directory.CreateDirectory root |> ignore
        let path = Path.Combine(root, "camera.json")
        let temporary = path + "." + Guid.NewGuid().ToString("N") + ".tmp"

        try
            File.WriteAllText(temporary, json)
            File.Move(temporary, path, true)
        finally
            if File.Exists temporary then
                File.Delete temporary

    let channelJson settings =
        JsonSerializer.Serialize
            {| admissionMs = settings.AdmissionMs
               retentionMs = settings.RetentionMs
               partialTimeoutMs = settings.PartialTimeoutMs
               keepAliveMs = settings.KeepAliveMs |}

    let readFrame settings markStale (receive: CancellationToken -> Task<'frame>) token =
        task {
            use budget =
                CancellationTokenSource.CreateLinkedTokenSource(token: CancellationToken)

            budget.CancelAfter(settings.ReconnectAfterMs)
            let pending = receive budget.Token

            try
                return! pending.WaitAsync(TimeSpan.FromMilliseconds(float settings.StaleAfterMs), budget.Token)
            with :? TimeoutException when not pending.IsFaulted ->
                markStale ()
                return! pending
        }
