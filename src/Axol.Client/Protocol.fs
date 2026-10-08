namespace Axol.Client

open System
open System.IO
open System.Text.Json

type RobotReply =
    { Kind: string
      Sequence: int64
      Accepted: bool
      Error: string option
      Status: RobotStatus }

module Protocol =
    let encode (status: RobotStatus) (sequence: int64) (command: ControlCommand) : byte array =
        use stream = new MemoryStream()
        use writer = new Utf8JsonWriter(stream)
        writer.WriteStartObject()
        writer.WriteNumber("version", 1)
        writer.WriteString("generation", status.Generation.ToString())
        writer.WriteNumber("sequence", sequence)
        writer.WriteNumber("epoch", status.Epoch)

        match command with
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
            let motion = InputSnapshot.motion input
            writer.WriteString("kind", "sample")
            writer.WriteBoolean("deadman", input.CanDrive && Set.contains DriveKey.Deadman input.Keys)
            writer.WriteNumber("forward", motion.Forward)
            writer.WriteNumber("left", motion.Left)
            writer.WriteNumber("counterclockwise", motion.Counterclockwise)

        writer.WriteEndObject()
        writer.Flush()
        stream.ToArray()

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

            let status = root.GetProperty "status"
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
                  Status =
                    { Generation = Guid.Parse(text status "generation")
                      Epoch = status.GetProperty("epoch").GetInt64()
                      Armed = status.GetProperty("armed").GetBoolean()
                      Enabled = status.GetProperty("enabled").GetBoolean()
                      Requested =
                        { Forward = number "forward"
                          Left = number "left"
                          Counterclockwise = number "counterclockwise" }
                      Parked = status.GetProperty("parked").GetBoolean()
                      Fault = optionalText status "fault"
                      Simulation = status.GetProperty("simulation").GetBoolean()
                      Reason = text status "reason" } }
        with
        | :? JsonException as error -> Error error.Message
        | :? FormatException as error -> Error error.Message
        | :? InvalidOperationException as error -> Error error.Message
        | :? System.Collections.Generic.KeyNotFoundException as error -> Error error.Message
