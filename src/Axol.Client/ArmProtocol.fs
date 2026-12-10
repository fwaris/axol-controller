namespace Axol.Client

open System
open System.Diagnostics
open System.IO
open System.Text.Json

type ArmReply =
    { Kind: string
      Sequence: int64
      Accepted: bool
      Error: string option
      Status: ArmTelemetry
      Policy: string option
      ControlClock: float option
      RenewedControl: bool
      RemoteAuthorityVersion: int option }

module ArmProtocol =
    exception private ArmConnectionRefused of string

    let private text name (value: JsonElement) =
        value.GetProperty(name: string).GetString()
        |> Option.ofObj
        |> Option.defaultWith (fun () -> raise (InvalidDataException "Null arm text."))

    let private optionalText name (value: JsonElement) =
        let item = value.GetProperty(name: string)

        if item.ValueKind = JsonValueKind.Null then
            None
        else
            Some(text name value)

    let private number (value: JsonElement) =
        let result = value.GetDouble()

        if not (Double.IsFinite result) then
            raise (InvalidDataException "Non-finite arm value.")

        result

    let private pose (value: JsonElement) =
        value.EnumerateArray() |> Seq.map number |> ArmPose.ofValues

    let private lowestParts (status: JsonElement) =
        let read side (value: JsonElement) =
            match value.TryGetProperty(side: string) with
            | true, part when part.ValueKind = JsonValueKind.Object ->
                match part.TryGetProperty "part", part.TryGetProperty "height_m" with
                | (true, name), (true, height) when
                    name.ValueKind = JsonValueKind.String && height.ValueKind = JsonValueKind.Number
                    ->
                    match Option.ofObj (name.GetString()), height.TryGetDouble() with
                    | Some name, (true, z) when
                        name.Length <= 40
                        && name.StartsWith(side + "_", StringComparison.Ordinal)
                        && Double.IsFinite z
                        ->
                        Some { Part = name; HeightMetres = z }
                    | _ -> None
                | _ -> None
            | _ -> None

        match status.TryGetProperty "lowest_arm_parts" with
        | true, value when value.ValueKind = JsonValueKind.Object ->
            match read "left" value, read "right" value with
            | Some left, Some right -> Some(left, right)
            | _ -> None
        | _ -> None

    let private points (value: JsonElement) =
        let result =
            value.EnumerateArray()
            |> Seq.map (fun point ->
                let xyz = point.EnumerateArray() |> Seq.map number |> Seq.toList

                match xyz with
                | [ x; y; z ] when xyz |> List.forall (fun x -> abs x < 3.0) -> { Forward = x; Left = y; Up = z }
                | _ -> raise (InvalidDataException "Invalid gripper-tip coordinates."))
            |> Seq.toList

        if result.Length <> 2 then
            raise (InvalidDataException "Two tip poses required.")

        result

    let private preview (value: JsonElement) =
        let duration = number (value.GetProperty "duration")

        let maximum =
            match value.TryGetProperty "preparation_profile" with
            | true, item when
                item.GetString() = "preparation_raise"
                || item.GetString() = "preparation_unfold"
                || (Axol.Motion.DefaultPose.parse (item.GetString() |> Option.ofObj |> Option.defaultValue "")).IsSome
                ->
                600.
            | _ -> 150.

        if duration < 0.0 || duration > maximum then
            raise (InvalidDataException "Invalid arm plan duration.")

        { Id = Guid.Parse(text "id" value)
          Epoch = value.GetProperty("epoch").GetInt64()
          ModelId = text "model_id" value
          Planner =
            match value.TryGetProperty "planner" with
            | false, _ -> SdkPlanner
            | true, item when item.GetString() = "sdk" -> SdkPlanner
            | true, item when item.GetString() = "mathnet" -> MathNetPlanner
            | true, item when item.GetString() = "fsharp" -> AppFSharpPlanner
            | true, item when item.GetString() = "axol_jetson" -> AxolJetsonPlanner
            | _ -> raise (InvalidDataException "Unknown arm plan solver.")
          Start = pose (value.GetProperty "start")
          Target = pose (value.GetProperty "target")
          Duration = TimeSpan.FromSeconds duration
          TipStart = points (value.GetProperty "tip_start")
          ElapsedSeconds =
            match value.TryGetProperty "elapsed_seconds" with
            | true, item -> Some(number item)
            | _ -> None
          TipTarget = points (value.GetProperty "tip_target") }

    let tryStartupInspection (bytes: byte array) =
        try
            use document = JsonDocument.Parse(ReadOnlyMemory bytes)
            let root = document.RootElement
            let sample = root.GetProperty "startup_inspection"

            let angles name count =
                let values =
                    (sample.GetProperty(name: string)).EnumerateArray()
                    |> Seq.map number
                    |> Seq.toList

                if values.Length <> count || values |> List.exists (fun q -> abs q > 2. * Math.PI) then
                    invalidOp "Invalid startup snapshot"

                values

            if
                root.GetProperty("version").GetInt32() = 1
                && text "kind" root = "hello"
                && not (root.GetProperty("ok").GetBoolean())
                && sample.GetProperty("version").GetInt32() = 1
                && text "missing_joint" sample = "wrist_3"
            then
                let side =
                    match text "active_side" sample with
                    | "left" -> LeftArm
                    | "right" -> RightArm
                    | _ -> invalidOp "Invalid arm side"

                Some
                    { ActiveSide = side
                      Active = angles "active" 7
                      PassiveProximal = angles "passive_proximal" 6 }
            else
                None
        with _ ->
            None

    let decode (bytes: byte array) =
        try
            use document = JsonDocument.Parse(ReadOnlyMemory bytes)
            let root = document.RootElement

            if root.GetProperty("version").GetInt32() <> 1 then
                raise (InvalidDataException "Unsupported arm protocol.")

            if text "kind" root = "hello" && not (root.GetProperty("ok").GetBoolean()) then
                // A failed SDK startup can have no measured pose. Preserve the
                // robot's refusal instead of replacing it with a joint-count error.
                raise (ArmConnectionRefused(optionalText "error" root |> Option.defaultValue "Arm connection refused."))

            let value = root.GetProperty "status"

            let phase =
                match text "phase" value with
                | "readonly" -> ReadOnlyArms
                | "enabling" -> EnablingArms
                | "holding" -> HoldingArms
                | "navigation" -> NavigationHoldingArms
                | "operator_wheels" -> OperatorWheelHold
                | "positioning" -> PositioningHoldingArms
                | "planning" -> PlanningArms
                | "ready" -> ReadyArmPlan
                | "moving" -> MovingArms
                | "faulted" -> FaultedArms
                | _ -> raise (InvalidDataException "Unknown arm phase.")

            let expected =
                [ for side in [ "left"; "right" ] do
                      for name in ArmPose.jointNames do
                          $"{side}_{name}" ]

            let names =
                value.GetProperty("joint_names").EnumerateArray()
                |> Seq.map (fun item -> item.GetString())
                |> Seq.toList

            if names <> expected then
                raise (InvalidDataException "Arm joint ordering does not match Axol.")

            let age = number (value.GetProperty "age_ms")

            if age < 0.0 then
                raise (InvalidDataException "Invalid telemetry age.")

            let plan = value.GetProperty "plan"
            let generation = Guid.Parse(text "generation" value)
            let epoch = value.GetProperty("epoch").GetInt64()

            let parsed =
                if plan.ValueKind = JsonValueKind.Null then
                    None
                else
                    Some(preview plan)

            if parsed |> Option.exists (fun plan -> plan.Epoch <> epoch) then
                raise (InvalidDataException "Stale arm plan epoch.")

            let modelId = text "model_id" value

            if modelId.Length <> 64 then
                raise (InvalidDataException "Invalid arm model identity.")

            if parsed |> Option.exists (fun plan -> plan.ModelId <> modelId) then
                raise (InvalidDataException "Arm plan belongs to a different model.")

            Ok
                { Kind = text "kind" root
                  Sequence = root.GetProperty("sequence").GetInt64()
                  Accepted = root.GetProperty("ok").GetBoolean()
                  Error = optionalText "error" root
                  Policy =
                    match root.TryGetProperty "policy" with
                    | true, item when item.ValueKind = JsonValueKind.Object -> Some(item.GetRawText())
                    | _ -> None
                  ControlClock =
                    match root.TryGetProperty "server_time" with
                    | true, value when value.ValueKind = JsonValueKind.Number ->
                        match value.TryGetDouble() with
                        | true, v when Double.IsFinite v && v >= 0. -> Some v
                        | _ -> None
                    | _ -> None
                  RenewedControl =
                    match root.TryGetProperty "renewed_control" with
                    | true, value -> value.ValueKind = JsonValueKind.True
                    | _ -> false
                  RemoteAuthorityVersion =
                    match root.TryGetProperty "remote_authority" with
                    | true, value when
                        RemoteLinkTimeout.create (value.GetProperty("budget_ms").GetInt32())
                        |> Result.isOk
                        ->
                        Some(value.GetProperty("version").GetInt32())
                    | _ -> None
                  Status =
                    { Generation = generation
                      Epoch = epoch
                      Phase = phase
                      Enabled = value.GetProperty("enabled").GetBoolean()
                      ModeActive = value.GetProperty("mode_active").GetBoolean()
                      Measured = pose (value.GetProperty "measured")
                      Target = pose (value.GetProperty "target")
                      LowestParts = lowestParts value
                      CapturedAt =
                        Stopwatch.GetTimestamp()
                        - int64 (min age 60000.0 / 1000.0 * float Stopwatch.Frequency)
                      ModelId = modelId
                      Simulation = value.GetProperty("simulation").GetBoolean()
                      Plan = parsed
                      Fault = optionalText "fault" value
                      Reason = text "reason" value
                      MaxErrorRadians = number (value.GetProperty "error_rad") } }
        with
        | ArmConnectionRefused reason -> Error("Arm connection refused: " + reason)
        | error -> Error("Invalid arm reply: " + error.Message)

    let encodeWithGuards
        (guards: ConnectionSettings option)
        (renewal: (ArmRemoteGrant * float) option)
        (remote: ArmRemoteGrant option)
        (status: ArmTelemetry)
        (sequence: int64)
        authority
        command
        =
        use stream = new MemoryStream()
        use writer = new Utf8JsonWriter(stream)
        writer.WriteStartObject()
        writer.WriteNumber("version", 1)

        match remote with
        | Some grant ->
            writer.WriteString("authority_id", string grant.Id)
            writer.WriteNumber("authority_epoch", grant.Epoch)
            writer.WriteNumber("authority_deadline", grant.Deadline)
        | None -> ()

        writer.WriteString("generation", status.Generation.ToString())
        writer.WriteNumber("sequence", sequence)
        writer.WriteNumber("epoch", status.Epoch)

        let kind =
            match command with
            | TaskCommand(operation, _) ->
                if not (operation.StartsWith("task_", StringComparison.Ordinal)) then
                    invalidArg "operation" "Unknown task command"

                operation
            | PolicyCommand operation ->
                match operation with
                | InitializePolicy -> "policy_initialize"
                | ObservePolicy _ -> "policy_observe"
                | ReviewPolicy _ -> "policy_review"
                | ConfirmPolicyPreview _ -> "policy_previewed"
                | ExecutePolicySegment _ -> "start"
            | EnableArmJoints -> "enable"
            | EnterNavigationHold _ -> "navigation_hold"
            | ExitNavigationHold -> "exit_navigation"
            | PlanArmAction _
            | PlanOperatorAction _ -> "plan"
            | PlanMathNetTranslation _ -> "plan"
            | PlanMathNetTranslationWithChecks _ -> "plan"
            | StartArmPlan _ -> "start"
            | StopArmMovement -> "stop"
            | ArmStatus -> "status"
            | ArmPulse -> "pulse"

        match guards, kind with
        | Some settings,
          ("plan" | "start" | "task_begin" | "task_return" | "policy_review" | "task_operator_preview" | "task_operator_pose" | "task_operator_stereo_review" | "task_operator_stereo_move" | "task_operator_splay_move" | "task_preparation_start") ->
            writer.WriteString("kind", "guarded_" + kind)
            writer.WriteNumber("tracking_tenths", settings.LiveTrackingTenths)
            writer.WriteNumber("endpoint_degrees", settings.EndpointJointToleranceDegrees)
            writer.WriteNumber("elbow_speed", settings.TableReadyElbowRadPerSec)
        | _ -> writer.WriteString("kind", kind)

        match command with
        | TaskCommand(_, payload) ->
            use document = JsonDocument.Parse payload

            for property in document.RootElement.EnumerateObject() do
                if
                    set
                        [ "version"
                          "generation"
                          "epoch"
                          "sequence"
                          "kind"
                          "can_move"
                          "age_ms"
                          "tracking_tenths"
                          "endpoint_degrees"
                          "elbow_speed"
                          "authority_id"
                          "lease_renewal"
                          "authority_epoch"
                          "authority_deadline" ]
                    |> Set.contains property.Name
                then
                    invalidArg "payload" "Reserved transport field"

                property.WriteTo writer
        | PolicyCommand operation ->
            match operation with
            | InitializePolicy -> ()
            | ObservePolicy cameras ->
                writer.WritePropertyName "cameras"
                writer.WriteRawValue(cameras, false)
            | ReviewPolicy(id, task, state, actions, workspace) ->
                writer.WriteString("observation_id", string id)
                writer.WriteString("task", task)
                writer.WritePropertyName "state"
                JsonSerializer.Serialize(writer, state)
                writer.WritePropertyName "actions"
                JsonSerializer.Serialize(writer, actions)
                writer.WritePropertyName "workspace"

                JsonSerializer.Serialize(
                    writer,
                    {| height = workspace.Height
                       near = workspace.Near
                       far = workspace.Far
                       right = workspace.Right
                       left = workspace.Left |}
                )
            | ConfirmPolicyPreview(id, digest)
            | ExecutePolicySegment(id, digest) ->
                writer.WriteString("plan_id", string id)
                writer.WriteString("digest", digest)

                match operation with
                | ExecutePolicySegment _ -> writer.WriteBoolean("scene_clear", true)
                | _ -> ()
        | EnterNavigationHold pose ->
            writer.WriteString("pose_id", string pose.Id)
            writer.WriteString("model_id", pose.ModelId)
            writer.WritePropertyName "target"
            writer.WriteStartArray()

            for angle in ArmPose.values pose.Pose do
                writer.WriteNumberValue angle

            writer.WriteEndArray()
        | StartArmPlan id -> writer.WriteString("plan_id", id.ToString())
        | _ -> ()

        let actionCommand =
            match command with
            | PlanOperatorAction request ->
                writer.WriteBoolean("operator_direct", true)
                writer.WriteString("operator_token", string request.Token)

                match request.MinimumTipHeight with
                | Some height ->
                    writer.WriteNumber("minimum_tip_height", height)
                    writer.WriteNumber("tip_height_version", Axol.Motion.SurfacePolicy.Version)
                    writer.WriteNumber("gripper_surface_margin", Axol.Motion.SurfacePolicy.Margin)
                    writer.WriteString("gripper_surface_geometry", Axol.Motion.SurfacePolicy.GeometryId)
                | None -> ()

                writer.WriteString("table_mode", if request.Workspace.IsSome then "measured" else "model_led")
                writer.WriteString("planner", if request.Planner = SdkPlanner then "sdk" else "mathnet")
                writer.WriteBoolean("extra_checks", request.Checks = FullChecks)

                request.Workspace
                |> Option.iter (fun table ->
                    writer.WritePropertyName "workspace"

                    JsonSerializer.Serialize(
                        writer,
                        {| height = table.Height
                           near = table.Near
                           far = table.Far
                           right = table.Right
                           left = table.Left |}
                    ))

                PlanArmAction request.Action
            | PlanMathNetTranslationWithChecks(side, delta, checks) ->
                writer.WriteString("planner", "mathnet")
                writer.WriteBoolean("extra_checks", (checks = FullChecks))
                PlanArmAction(TranslateHand(side, delta))
            | PlanMathNetTranslation(side, delta) ->
                writer.WriteString("planner", "mathnet")
                PlanArmAction(TranslateHand(side, delta))
            | _ -> command

        match actionCommand with
        | TaskCommand _
        | PolicyCommand(ExecutePolicySegment _)
        | StartArmPlan _
        | ArmPulse ->
            let now = Stopwatch.GetTimestamp()
            writer.WriteBoolean("can_move", ArmAuthority.fresh now authority)
            writer.WriteNumber("age_ms", min 60000.0 (ArmAuthority.age now authority))
        | PlanArmAction action ->
            writer.WritePropertyName "action"
            writer.WriteStartObject()

            match action with
            | HoldCurrent -> writer.WriteString("kind", "hold")
            | AdjustJoint(side, joint, delta) ->
                writer.WriteString("kind", "joint")
                writer.WriteString("side", if side = LeftArm then "left" else "right")
                writer.WriteString("joint", ArmJoint.name joint)
                writer.WriteNumber("delta_rad", delta)
            | MoveToSavedPose pose ->
                writer.WriteString("kind", "saved")
                writer.WriteString("model_id", pose.ModelId)
                writer.WritePropertyName "target"
                writer.WriteStartArray()

                for value in ArmPose.values pose.Pose do
                    writer.WriteNumberValue value

                writer.WriteEndArray()
            | TranslateHand(side, delta) ->
                writer.WriteString("kind", "translate")
                writer.WriteString("side", if side = LeftArm then "left" else "right")
                writer.WritePropertyName "delta"
                writer.WriteStartArray()

                for value in [ delta.Forward; delta.Left; delta.Up ] do
                    writer.WriteNumberValue value

                writer.WriteEndArray()

            writer.WriteEndObject()
        | _ -> ()

        match renewal with
        | Some(value, age) ->
            writer.WritePropertyName "lease_renewal"
            writer.WriteStartObject()
            writer.WriteString("authority_id", value.Id)
            writer.WriteNumber("authority_epoch", value.Epoch)
            writer.WriteNumber("authority_deadline", value.Deadline)
            writer.WriteNumber("age_ms", age)
            writer.WriteBoolean("can_move", true)
            writer.WriteEndObject()
        | None -> ()

        writer.WriteEndObject()
        writer.Flush()
        stream.ToArray()

    let encode status sequence authority command =
        encodeWithGuards None None None status sequence authority command

    let encodeRemote grant status sequence authority command =
        encodeWithGuards None None (Some grant) status sequence authority command

    let encodeRenewal grant age status sequence authority command =
        encodeWithGuards None (Some(grant, age)) None status sequence authority command
