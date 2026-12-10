namespace Axol.Controller

open System
open System.Diagnostics
open System.IO
open System.Text.Json
open System.Text.RegularExpressions
open System.Threading
open System.Threading.Channels
open Axol.Client

type private DesktopLogEntry =
    { At: DateTimeOffset
      MonotonicTicks: int64
      Level: string
      Category: string
      Event: string
      Fields: obj | null }

/// One asynchronous writer with a fixed number of byte-bounded files.
type DesktopLog(directory: string, ?fileBytes: int, ?fileCount: int) =
    let fileBytes = defaultArg fileBytes (4 * 1024 * 1024)
    let fileCount = defaultArg fileCount 8

    let options =
        BoundedChannelOptions(512, SingleReader = true, FullMode = BoundedChannelFullMode.Wait)

    let queue = Channel.CreateBounded<DesktopLogEntry>(options)
    let mutable level = LogInformation
    let mutable dropped = 0
    let session = Guid.NewGuid()

    let json =
        JsonSerializerOptions(PropertyNamingPolicy = JsonNamingPolicy.SnakeCaseLower)

    let newline = [| 10uy |]

    let path slot =
        Path.Combine(
            directory,
            if slot = 0 then
                "desktop.jsonl"
            else
                $"desktop.jsonl.{slot}"
        )

    let entry severity category event fields =
        { At = DateTimeOffset.UtcNow
          MonotonicTicks = Stopwatch.GetTimestamp()
          Level = DiagnosticVerbosity.name severity
          Category = category
          Event = event
          Fields = fields }

    let worker =
        task {
            try
                let! available = queue.Reader.WaitToReadAsync().AsTask()

                if available then
                    Directory.CreateDirectory directory |> ignore

                    use owner =
                        new FileStream(
                            Path.Combine(directory, ".writer"),
                            FileMode.OpenOrCreate,
                            FileAccess.Write,
                            FileShare.None
                        )

                    let openCurrent () =
                        new FileStream(path 0, FileMode.Append, FileAccess.Write, FileShare.Read)

                    let mutable stream = openCurrent ()

                    let rotate () =
                        stream.Dispose()

                        for slot in fileCount - 1 .. -1 .. 1 do
                            if File.Exists(path (slot - 1)) then
                                File.Move(path (slot - 1), path slot, true)

                        stream <- new FileStream(path 0, FileMode.Create, FileAccess.Write, FileShare.Read)

                    let write item =
                        let bytes =
                            try
                                JsonSerializer.SerializeToUtf8Bytes(
                                    {| session = session
                                       entry =
                                        {| at = item.At
                                           monotonic_ticks = item.MonotonicTicks
                                           level = item.Level
                                           category = item.Category
                                           event = item.Event
                                           fields = item.Fields |} |},
                                    json
                                )
                            with
                            | :? ArgumentException
                            | :? NotSupportedException
                            | :? JsonException -> Array.empty

                        if bytes.Length > 0 && bytes.Length <= min 16384 (fileBytes - 1) then
                            if stream.Length + int64 bytes.Length + 1L > int64 fileBytes then
                                rotate ()

                            stream.Write bytes
                            stream.Write newline

                    try
                        let mutable reading = true

                        while reading do
                            let mutable item = Unchecked.defaultof<DesktopLogEntry>

                            while queue.Reader.TryRead(&item) do
                                write item

                            let missed = Interlocked.Exchange(&dropped, 0)

                            if missed > 0 then
                                write (entry LogWarning "logging" "queue_dropped" (box {| count = missed |}))

                            stream.Flush()
                            let! more = queue.Reader.WaitToReadAsync().AsTask()
                            reading <- more
                    finally
                        stream.Dispose()
            with
            | :? IOException
            | :? UnauthorizedAccessException ->
                // A missing/unavailable disk or second app instance cannot block robot control.
                queue.Writer.TryComplete() |> ignore
        }

    member _.Level
        with get () = Volatile.Read(&level)
        and set value = Volatile.Write(&level, value)

    member this.Enabled severity =
        severity <> LogOff && this.Level >= severity

    member this.Write(severity, category, event, fields: obj | null) =
        if
            this.Enabled severity
            && not (queue.Writer.TryWrite(entry severity category event fields))
        then
            Interlocked.Increment(&dropped) |> ignore

    member _.CloseAsync() =
        queue.Writer.TryComplete() |> ignore
        worker

module DesktopDiagnostics =
    let private shortName =
        Regex("^[a-zA-Z0-9_ -]{1,64}$", RegexOptions.CultureInvariant)

    let robotReason (value: string) =
        let supported =
            [ "Task joint tracking"
              "Task gripper tracking"
              "Motion paused"
              "Stopped"
              "Target reached"
              "Gripper surface clearance"
              "Scene height clearance"
              "Elbow splay"
              "Recovery blocked"
              "Upward recovery"
              "Raised ready"
              "Depth return"
              "Pose failed"
              "Desktop task "
              "Remote movement authority"
              "UI authority"
              "Task application heartbeat expired"
              "Enabled, fault-free arms with fresh feedback required"
              "Preparation joint tracking"
              "SDK fault"
              "Arm connection ended: Arm acknowledgement timed out"
              "Remote arm authority channel ended" ]

        if String.IsNullOrWhiteSpace value then
            null
        elif
            supported
            |> List.exists (fun prefix ->
                value.StartsWith(prefix, StringComparison.Ordinal)
                || value.StartsWith("Command rejected: " + prefix, StringComparison.Ordinal))
        then
            let bounded = value.Substring(0, min 512 value.Length)

            if Regex.IsMatch(bounded, @"(?i)(https?://|wss?://|password|authorization|bearer|secret|token\s*[=:])") then
                "[details in Axol]"
            else
                bounded
        else
            "[details in Axol]"

    let private get name (root: JsonElement) =
        match root.TryGetProperty(name: string) with
        | true, value -> Some value
        | _ -> None

    let private name name root =
        get name root
        |> Option.filter (fun value -> value.ValueKind = JsonValueKind.String)
        |> Option.bind (fun value -> value.GetString() |> Option.ofObj)
        |> Option.filter shortName.IsMatch

    let private details root =
        let idFields =
            [ "request_id"; "run_id"; "plan_id"; "parent_plan_id"; "observation_id" ]
            |> List.choose (fun key ->
                match get key root with
                | Some value when value.ValueKind = JsonValueKind.String ->
                    match value.TryGetGuid() with
                    | true, id -> Some(key, box id)
                    | _ -> None
                | _ -> None)

        let numbers =
            [ "at"
              "seconds"
              "exposure_at"
              "latest_handoff_at"
              "baseline_lead_s"
              "shadow_lead_s"
              "shadow_request_at"
              "actual_request_at"
              "rtc_rows"
              "received_at"
              "accepted_at"
              "exposure_to_accept_s"
              "handoff_at"
              "handoff_margin_s"
              "validation_s"
              "inference_s"
              "exposure_to_handoff_s"
              "handoff_lateness_s"
              "solved_rows"
              "predicted_rows"
              "accepted_rows"
              "first_source_index"
              "executed_rows"
              "worker_seconds"
              "wire_decode_seconds"
              "inference_seconds"
              "jetson_planning_ms"
              "jetson_validation_ms"
              "worker_ms"
              "wire_decode_ms"
              "observation_to_accept_ms"
              "jetson_plan_seconds"
              "observation_to_accept_s"
              "observation_age_ms"
              "age_ms"
              "elapsed_s"
              "measured_height_m"
              "target_height_m"
              "measured_deg"
              "target_deg"
              "error_deg"
              "previous_target_deg"
              "sdk_target_deg"
              "target_velocity_deg_s"
              "feedback_age_ms"
              "ui_age_ms"
              "sequence"
              "deadline_remaining_ms"
              "last_renewal_age_ms"
              "sender_unix_ms"
              "bridge_received_s"
              "rust_received_s"
              "rust_checked_s"
              "loop_gap_ms"
              "receive_gap_ms"
              "budget_seconds"
              "sample_gap_ms"
              "before_exposure_ms"
              "after_exposure_ms"
              "nearest_sample_ms"
              "capture_age_ms"
              "before_start_ms"
              "history_count"
              "budget_ms"
              "robot_model_seconds"
              "desktop_plan_seconds"
              "app_roundtrip_seconds"
              "robot_validation_seconds"
              "sample_count"
              "elapsed_seconds"
              "measured_displacement_deg"
              "requested_displacement_deg"
              "endpoint_error_deg"
              "binding_and_path_read_seconds"
              "surface_seconds"
              "arm_dynamics_and_tip_fk_seconds"
              "channels_and_workspace_clearance_seconds"
              "action_and_trajectory_checks_seconds"
              "sdk_collision_seconds"
              "progress_seconds"
              "sender_gap_ms"
              "robot_checker_warmup_seconds" ]

        let numericFields value =
            numbers
            |> List.choose (fun key ->
                match get key value with
                | Some v when v.ValueKind = JsonValueKind.Number ->
                    match v.TryGetDouble() with
                    | true, number when Double.IsFinite number -> Some(key, box number)
                    | _ -> None
                | _ -> None)

        let stageFields =
            [ "stage"
              "outcome"
              "renewal_source"
              "joint"
              "measured_part"
              "target_part"
              "code" ]
            |> List.choose (fun key -> name key root |> Option.map (fun v -> key, box v))

        let timingFields =
            match get "stages" root with
            | Some value when value.ValueKind = JsonValueKind.Object ->
                let validation =
                    match get "validation_stages" value with
                    | Some stages when stages.ValueKind = JsonValueKind.Object -> numericFields stages
                    | _ -> []

                numericFields value @ validation
            | _ -> []

        let reason =
            match get "reason" root with
            | Some value when value.ValueKind = JsonValueKind.String ->
                [ "reason", box (robotReason (value.GetString() |> Option.ofObj |> Option.defaultValue "")) ]
            | _ -> []

        Map.ofList (idFields @ numericFields root @ stageFields @ timingFields @ reason)

    /// Receipts contain bounded structured timings. Keep a cursor so status polling
    /// does not write the same robot trace repeatedly.
    let robotPolicy (log: DesktopLog) =
        let mutable last = Guid.Empty, Double.NegativeInfinity
        let mutable lastIndex = 0L

        fun (status: ArmTelemetry) (raw: string) ->
            if log.Enabled LogError && raw.Length <= 64 * 1024 then
                try
                    use document = JsonDocument.Parse raw
                    let root = document.RootElement

                    if root.ValueKind = JsonValueKind.Object then
                        match name "kind" root with
                        | Some kind when kind.StartsWith("task_", StringComparison.Ordinal) && kind <> "task_feedback" ->
                            let severity =
                                if
                                    kind.EndsWith("_failed", StringComparison.Ordinal)
                                    || name "stage" root = Some "failed"
                                then
                                    LogError
                                elif
                                    kind = "task_operator"
                                    || kind = "task_observation_retry"
                                    || kind = "task_motion_diagnostics"
                                    || kind = "task_replaced"
                                then
                                    LogInformation
                                else
                                    LogDebug

                            if log.Enabled severity then
                                log.Write(
                                    severity,
                                    "robot.reply",
                                    kind,
                                    box
                                        {| generation = status.Generation
                                           epoch = status.Epoch
                                           details = details root |}
                                )
                        | _ -> ()

                        if fst last <> status.Generation then
                            last <- status.Generation, Double.NegativeInfinity
                            lastIndex <- 0L

                        match get "diagnostics" root with
                        | Some trace when trace.ValueKind = JsonValueKind.Array && trace.GetArrayLength() <= 32 ->
                            for item in trace.EnumerateArray() do
                                if item.ValueKind = JsonValueKind.Object then
                                    match get "at" item, name "kind" item with
                                    | Some at, Some kind when
                                        at.ValueKind = JsonValueKind.Number
                                        && Double.IsFinite(at.GetDouble())
                                        && (match get "trace_index" item with
                                            | Some index when index.ValueKind = JsonValueKind.Number ->
                                                index.GetInt64() > lastIndex
                                            | _ -> at.GetDouble() > snd last)
                                        ->
                                        last <- status.Generation, at.GetDouble()

                                        match get "trace_index" item with
                                        | Some index when index.ValueKind = JsonValueKind.Number ->
                                            lastIndex <- index.GetInt64()
                                        | _ -> ()

                                        let severity =
                                            match kind with
                                            | "joint_tracking_failure"
                                            | "authority_deadline_missed"
                                            | "authority_packet"
                                            | "authority_channel_lost"
                                            | "planner_warmup_failed"
                                            | "pose_plan_failed"
                                            | "tip_height_violation" -> LogError
                                            | "stop" -> LogWarning
                                            | "desktop_exchange_failed" -> LogWarning
                                            | "planner_warmed"
                                            | "desktop_exchange" -> LogInformation
                                            | "handoff"
                                            | "validated"
                                            | "successor_capture"
                                            | "successor_accept"
                                            | "source_progress"
                                            | "buffer_underrun" -> LogInformation
                                            | _ -> LogDebug

                                        if log.Enabled severity then
                                            log.Write(
                                                severity,
                                                "robot.trace",
                                                kind,
                                                box
                                                    {| generation = status.Generation
                                                       epoch = status.Epoch
                                                       details = details item |}
                                            )
                                    | _ -> ()
                        | _ -> ()
                with
                | :? JsonException
                | :? FormatException
                | :? InvalidOperationException -> ()
