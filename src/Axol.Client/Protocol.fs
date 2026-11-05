namespace Axol.Client

open System
open System.IO
open System.Text.Json

type RobotReply =
    { Kind: string
      Sequence: int64
      Accepted: bool
      Error: string option
      ServerTime: float option
      OperatorModesVersion: int option
      RemoteTimeout: RemoteLinkTimeout option
      Status: RobotStatus }

module Protocol =
    let private encodeWithDeadline
        deadline
        (status: RobotStatus)
        (sequence: int64)
        (command: ControlCommand)
        : byte array =
        use stream = new MemoryStream()
        use writer = new Utf8JsonWriter(stream)
        writer.WriteStartObject()
        writer.WriteNumber("version", 1)
        writer.WriteString("generation", status.Generation.ToString())
        writer.WriteNumber("sequence", sequence)
        writer.WriteNumber("epoch", status.Epoch)

        let positioning (binding: PositioningBinding) =
            writer.WriteString("carry_policy", Axol.Motion.CarryPolicy.identifier binding.CarryPolicy)
            writer.WriteString("plan_id", string binding.PlanId)
            writer.WriteString("token", string binding.Token)
            writer.WriteString("arm_generation", string binding.ArmGeneration)
            writer.WriteNumber("arm_epoch", binding.ArmEpoch)
            writer.WriteString("model_id", binding.ModelId)
            writer.WriteString("pose_digest", binding.PoseDigest)

        let held (binding: HeldPoseBinding) =
            writer.WriteString("token", string binding.Token)
            writer.WriteString("arm_generation", string binding.ArmGeneration)
            writer.WriteNumber("arm_epoch", binding.ArmEpoch)
            writer.WriteString("model_id", binding.ModelId)
            writer.WriteString("pose_digest", binding.PoseDigest)

        let sample (kind: string) (scale: float) (input: InputSnapshot) =
            deadline
            |> Option.iter (fun (value: float) -> writer.WriteNumber("input_deadline", value))

            let motion = InputSnapshot.motion input
            writer.WriteString("kind", kind)
            writer.WriteBoolean("deadman", input.CanDrive && Set.contains DriveKey.Deadman input.Keys)
            writer.WriteNumber("forward", scale * motion.Forward)
            writer.WriteNumber("left", scale * motion.Left)
            writer.WriteNumber("counterclockwise", scale * motion.Counterclockwise)

        match command with
        | ControlCommand.LiftPrepare binding ->
            writer.WriteString("kind", "lift_prepare")
            held binding
        | ControlCommand.LiftSample(binding, input) ->
            writer.WriteString("kind", "lift_sample")
            held binding

            deadline
            |> Option.iter (fun (d: float) -> writer.WriteNumber("input_deadline", d))

            writer.WriteBoolean("held", input.CanDrive && input.Keys.Contains DriveKey.Deadman)
        | ControlCommand.OperatorPrepare binding ->
            writer.WriteString("kind", "operator_prepare")
            held binding
        | ControlCommand.OperatorArm binding ->
            writer.WriteString("kind", "operator_arm")
            writer.WriteBoolean("neutral", true)
            held binding
        | ControlCommand.OperatorSample(binding, input) ->
            held binding
            sample "operator_sample" 0.25 input
        | ControlCommand.PositioningPrepare binding ->
            writer.WriteString("kind", "positioning_prepare")
            positioning binding
        | ControlCommand.PositioningArm binding ->
            writer.WriteString("kind", "positioning_arm")
            writer.WriteBoolean("neutral", true)
            positioning binding
        | ControlCommand.PositioningSample(binding, input) ->
            positioning binding
            sample "positioning_sample" 0.25 input
        | ControlCommand.Arm ->
            writer.WriteString("kind", "arm")
            writer.WriteBoolean("neutral", true)
        | ControlCommand.Stop -> writer.WriteString("kind", "stop")
        | ControlCommand.NavigationStart(step, input) ->
            writer.WriteString("kind", "navigation_start")
            writer.WriteString("proposal_id", string step.ProposalId)
            writer.WriteString("arm_generation", string step.ArmGeneration)
            writer.WriteString("pose_id", string step.PoseId)
            writer.WriteString("camera_source", string step.CameraSource)
            writer.WriteNumber("camera_sequence", step.CameraSequence)

            writer.WriteString(
                "action",
                match step.Direction with
                | ForwardStep -> "forward"
                | TurnLeftStep -> "turn_left"
                | TurnRightStep -> "turn_right"
            )

            writer.WriteBoolean(
                "can_move",
                input.CanDrive
                && InputSnapshot.isFresh (Diagnostics.Stopwatch.GetTimestamp()) input
            )

            writer.WriteNumber(
                "age_ms",
                min 60000. (Diagnostics.Stopwatch.GetElapsedTime(input.CapturedAt).TotalMilliseconds)
            )
        | ControlCommand.NavigationPrepare(generation, pose) ->
            writer.WriteString("kind", "navigation_prepare")
            writer.WriteString("arm_generation", string generation)
            writer.WriteString("pose_id", string pose)
        | ControlCommand.NavigationFinish id ->
            writer.WriteString("kind", "navigation_finish")
            writer.WriteString("proposal_id", string id)
        | ControlCommand.NavigationPulse(id, input) ->
            writer.WriteString("kind", "navigation_pulse")
            writer.WriteString("proposal_id", string id)

            writer.WriteBoolean(
                "can_move",
                input.CanDrive
                && InputSnapshot.isFresh (Diagnostics.Stopwatch.GetTimestamp()) input
            )

            writer.WriteNumber(
                "age_ms",
                min 60000. (Diagnostics.Stopwatch.GetElapsedTime(input.CapturedAt).TotalMilliseconds)
            )
        | ControlCommand.Status -> writer.WriteString("kind", "status")
        | ControlCommand.Sample input ->
            deadline
            |> Option.iter (fun (value: float) -> writer.WriteNumber("input_deadline", value))

            let motion = InputSnapshot.motion input
            writer.WriteString("kind", "sample")
            writer.WriteBoolean("deadman", input.CanDrive && Set.contains DriveKey.Deadman input.Keys)
            writer.WriteNumber("forward", motion.Forward)
            writer.WriteNumber("left", motion.Left)
            writer.WriteNumber("counterclockwise", motion.Counterclockwise)

        writer.WriteEndObject()
        writer.Flush()
        stream.ToArray()

    let encode (status: RobotStatus) (sequence: int64) (command: ControlCommand) : byte array =
        encodeWithDeadline None status sequence command

    let encodeTimedSample
        (deadline: float)
        (status: RobotStatus)
        (sequence: int64)
        (input: InputSnapshot)
        : byte array =
        encodeWithDeadline (Some deadline) status sequence (ControlCommand.Sample input)

    let encodeTimedLiftSample deadline status sequence binding input =
        encodeWithDeadline (Some deadline) status sequence (ControlCommand.LiftSample(binding, input))

    let encodeTimedOperatorSample deadline status sequence binding input =
        encodeWithDeadline (Some deadline) status sequence (ControlCommand.OperatorSample(binding, input))

    let encodeTimedPositioningSample deadline status sequence binding input =
        encodeWithDeadline (Some deadline) status sequence (ControlCommand.PositioningSample(binding, input))

    let decode (bytes: byte array) : Result<RobotReply, string> =
        try
            use document = JsonDocument.Parse(ReadOnlyMemory bytes)
            let root = document.RootElement

            let text (element: JsonElement) name =
                element.GetProperty(name: string).GetString()
                |> Option.ofObj
                |> Option.defaultWith (fun () -> raise (FormatException $"Missing {name}"))

            let optionalText (element: JsonElement) name =
                let value = element.GetProperty(name: string)

                if value.ValueKind = JsonValueKind.Null then
                    None
                else
                    Some(text element name)

            let serverTime =
                match root.TryGetProperty "server_time" with
                | true, value ->
                    let seconds = value.GetDouble()

                    if not (Double.IsFinite seconds) || seconds < 0. then
                        raise (FormatException "Invalid robot clock")

                    Some seconds
                | _ -> None

            let status = root.GetProperty("status")
            let requested = status.GetProperty "requested"

            let number name =
                let value = requested.GetProperty(name: string).GetDouble()

                if not (Double.IsFinite value) then
                    raise (FormatException "Non-finite motion")

                value

            if root.GetProperty("version").GetInt32() <> 1 then
                raise (FormatException "Unsupported protocol version")

            Ok
                { Kind = text root "kind"
                  Sequence = root.GetProperty("sequence").GetInt64()
                  Accepted = root.GetProperty("ok").GetBoolean()
                  Error = optionalText root "error"
                  ServerTime = serverTime
                  RemoteTimeout =
                    (match root.TryGetProperty "remote_timeout_ms" with
                     | false, _ -> None
                     | true, value ->
                         if root.GetProperty("remote_timeout_version").GetInt32() <> 1 then
                             raise (FormatException "Unsupported remote link timeout negotiation")

                         match RemoteLinkTimeout.create (value.GetInt32()) with
                         | Ok timeout -> Some timeout
                         | Error reason -> raise (FormatException reason))
                  OperatorModesVersion =
                    (match status.TryGetProperty "operator_modes_version" with
                     | true, value when value.ValueKind = JsonValueKind.Number -> Some(value.GetInt32())
                     | _ -> None)
                  Status =
                    { Generation = Guid.Parse(text status "generation")
                      Epoch = status.GetProperty("epoch").GetInt64()
                      Armed = status.GetProperty("armed").GetBoolean()
                      Enabled = status.GetProperty("enabled").GetBoolean()
                      Requested =
                        { Forward = number "forward"
                          Left = number "left"
                          Counterclockwise = number "counterclockwise" }
                      Lift =
                        match status.TryGetProperty "lift" with
                        | true, lift when lift.GetProperty("version").GetInt32() = 1 ->
                            let guid name =
                                optionalText lift name |> Option.map Guid.Parse

                            let p = lift.GetProperty("percent")

                            Some
                                { MaximumHoldSeconds =
                                    match lift.TryGetProperty "hold_seconds" with
                                    | true, value when value.ValueKind = JsonValueKind.Number ->
                                        let seconds = value.GetDouble()

                                        if not (Double.IsFinite seconds) || seconds <= 0. || seconds > 3. then
                                            raise (FormatException "Invalid lift hold limit")

                                        seconds
                                    | _ -> 3.
                                  Percent =
                                    if p.ValueKind = JsonValueKind.Number then
                                        Some(p.GetDouble())
                                    else
                                        None
                                  Issue = optionalText lift "issue"
                                  Moving = lift.GetProperty("moving").GetBoolean()
                                  Commanded =
                                    match lift.TryGetProperty "commanded" with
                                    | true, value -> value.GetBoolean()
                                    | _ -> false
                                  Neutral = lift.GetProperty("neutral").GetBoolean()
                                  Token = guid "token"
                                  IdleEnd = guid "idle_end"
                                  LastRaise = guid "last_raise"
                                  LastAttempt =
                                    match lift.TryGetProperty "last_attempt" with
                                    | true, record when record.ValueKind = JsonValueKind.Object ->
                                        Some
                                            { Token = record.GetProperty("token").GetGuid()
                                              Summary = text record "summary" }
                                    | _ -> None
                                  Frame = lift.GetProperty("frame").GetInt64() }
                        | _ -> None
                      Parked = status.GetProperty("parked").GetBoolean()
                      Fault = optionalText status "fault"
                      Simulation = status.GetProperty("simulation").GetBoolean()
                      Reason = text status "reason" } }
        with
        | :? JsonException as error -> Error error.Message
        | :? FormatException as error -> Error error.Message
        | :? InvalidOperationException as error -> Error error.Message
        | :? System.Collections.Generic.KeyNotFoundException as error -> Error error.Message
