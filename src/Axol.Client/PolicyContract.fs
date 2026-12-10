namespace Axol.Client

open System
open System.IO
open System.Text.Json
open System.Xml.Linq
open Axol.Motion
open FsIK

type PolicyRepresentation =
    | NativeJointActions
    | AnchoredToolActions

type PolicyExecution =
    | PreviewOnly
    | SingleChunk
    | ContinuousChunks

type ServedPolicyContract =
    { ServedModel: string
      Id: string
      GeometryId: string
      Representation: PolicyRepresentation
      Channels: int
      SupportsCartesianRtc: bool
      Execution: PolicyExecution
      Json: JsonElement }

/// Raw prediction and its fixed measured observation binding; never authority.
type PolicyPreviewPrediction =
    { InputState: float list
      Actions: float list list
      Cartesian: JsonElement option }

module PolicyContract =
    let parse (value: JsonElement) : ServedPolicyContract =
        let contract = value.GetProperty "contract"

        let text (name: string) =
            MotionJson.text (contract.GetProperty name)

        let representation, channels =
            match text "representation" with
            | "axol_cartesian_tools_v1" -> AnchoredToolActions, 20
            | "axol_joint_positions_v1" -> NativeJointActions, 16
            | _ -> invalidOp "Unsupported Axol policy representation"

        let model = MotionJson.text (value.GetProperty "model")
        let id = text "contract_id"

        let execution =
            match MotionJson.text (value.GetProperty "execution") with
            | "preview_only" -> PreviewOnly
            | "single_chunk_v1" when representation = AnchoredToolActions -> SingleChunk
            | "continuous_v1" when representation = AnchoredToolActions -> ContinuousChunks
            | _ -> invalidOp "Unsupported policy execution contract"

        let geometry =
            contract.GetProperty("geometry").GetProperty("model_id") |> MotionJson.text

        let frames =
            contract.GetProperty("tool_frames").EnumerateArray()
            |> Seq.map MotionJson.text
            |> Seq.toList

        if
            value.GetProperty("version").GetInt32() <> 1
            || id.Length <> 64
            || geometry.Length <> 64
            || not (Seq.forall Char.IsAsciiHexDigit (id + geometry))
            || not (model.StartsWith("axol-", StringComparison.Ordinal))
            || not (model.Contains(id.Substring(0, 12), StringComparison.Ordinal))
            || contract.GetProperty("raw_action_dim").GetInt32() <> channels
            || contract.GetProperty("action_chunk_size").GetInt32() <> 32
            || contract.GetProperty("fps").GetDouble() <> 15.
            || frames <> [ "left_gripper"; "right_gripper" ]
            || text "root_frame" <> "root"
            || text "gripper" <> "0_closed_1_open"
            || text "position_unit" <> "metre"
            || text "image_preprocessing" <> "native_mosaic_bicubic_307x192_reflect_320x192_v1"
            || contract.GetProperty("action_start_offset_seconds").GetDouble() <> 0.
            || text "action_frame"
               <> (if channels = 20 then
                       "observation_tool_anchored"
                   else
                       "native_absolute")
            || text "state_frame"
               <> (if channels = 20 then
                       "robot_root_absolute"
                   else
                       "native_absolute")
            || text "rotation"
               <> (if channels = 20 then
                       "rot6d_columns"
                   else
                       "native_joint_radians")
        then
            invalidOp "Incompatible Axol inference contract"

        for name in [ "state"; "action" ] do
            let stats = contract.GetProperty("normalization").GetProperty name
            MotionJson.numbers channels (stats.GetProperty "mean") |> ignore
            let scale = MotionJson.numbers channels (stats.GetProperty "scale")

            if List.exists (fun x -> x <= 0.) scale then
                invalidOp "Invalid policy normalization"

        { ServedModel = model
          Id = id
          GeometryId = geometry
          Representation = representation
          Channels = channels
          SupportsCartesianRtc =
            MotionJson.optional "cartesian_rtc_version" value
            |> Option.exists (fun v -> v.GetInt32() = 2)
          Execution = execution
          Json = contract.Clone() }

    let private recordingModel =
        lazy
            (let path =
                Path.Combine(AppContext.BaseDirectory, "policy", "axol-recording-v1.urdf")

             let bytes = File.ReadAllBytes path
             let id = MotionJson.digest bytes

             let runtime =
                 Path.Combine(AppContext.BaseDirectory, "policy", "axol-runtime-sdk-0.2.37.urdf")

             let runtimeId = MotionJson.digest (File.ReadAllBytes runtime)

             let joints file =
                 let root =
                     XDocument.Load(file: string).Root
                     |> Option.ofObj
                     |> Option.defaultWith (fun () -> invalidOp "Missing archived URDF root")

                 root.Elements(XName.Get "joint")
                 |> Seq.map (fun joint -> joint.ToString(SaveOptions.DisableFormatting))
                 |> Seq.toList

             if
                 id <> "9451ddfb18721f2027b77430fcbc8935d4928d989e2faba21741cf7fed792664"
                 || runtimeId <> "9372aebf549b8b54e6bdc24646a9b972f0b09507fcde9be1dc86be4dd26e1a0a"
                 || joints path <> joints runtime
             then
                 invalidOp "Archived recording/runtime joint geometry differs; re-audit before Cartesian Preview"

             id, runtimeId, Geometry.load path "root" "left_gripper", Geometry.load path "root" "right_gripper")

    let toolState geometry (state: float list) : float list =
        if state.Length <> 16 || not (List.forall Double.IsFinite state) then
            invalidArg "state" "Sixteen measured native channels required"

        let id, _, left, right = recordingModel.Value

        if geometry <> id then
            invalidOp "Policy recording geometry does not match the robot observation"

        CartesianActions.encode
            { Left =
                { Pose = Geometry.forward left state[0..6]
                  Jaw = state[7] }
              Right =
                { Pose = Geometry.forward right state[8..14]
                  Jaw = state[15] } }

    let binding (contract: ServedPolicyContract) (observation: JsonElement) =
        let geometry = MotionJson.text (observation.GetProperty "model_id")
        let id = MotionJson.text (observation.GetProperty "id")
        let seen = MotionJson.number (observation.GetProperty "seen")

        let recording, runtime, _, _ = recordingModel.Value

        let compatible =
            contract.GeometryId = recording && (geometry = recording || geometry = runtime)

        if not compatible || String.IsNullOrWhiteSpace id || seen <= 0. then
            invalidOp "Policy observation geometry, identity or timestamp mismatch"

        id, seen

    /// Convert the robot-clock samples of the admitted parent into this capture's tool frame.
    let successorReference (contract: ServedPolicyContract) (observation: JsonElement) (anchor: float list) =
        match observation.TryGetProperty "committed_reference" with
        | false, _ -> None
        | true, _ when not contract.SupportsCartesianRtc -> None
        | true, reference ->
            let id, exposure = binding contract observation
            let text (key: string) (v: JsonElement) = MotionJson.text (v.GetProperty key)
            let num (key: string) (v: JsonElement) = MotionJson.number (v.GetProperty key)

            if
                contract.Execution <> ContinuousChunks
                || contract.Representation <> AnchoredToolActions
                || text "observation_id" reference <> id
                || text "parent_plan_id" reference <> text "parent_plan_id" observation
                || text "generation" reference <> text "generation" observation
                || text "run_id" reference <> text "run_id" observation
                || num "capture_time_s" reference <> exposure
            then
                invalidOp "RTC parent, observation or policy binding differs"

            let values = reference.GetProperty("samples").EnumerateArray() |> Seq.toList
            let n = reference.GetProperty("committed_steps").GetInt32()
            let handoff = num "start_at" reference

            let expected =
                values
                |> List.indexed
                |> List.filter (fun (i, _) -> exposure + float i / 15. < handoff)
                |> List.length

            if values.Length > 32 || n < 1 || n >= values.Length || n <> expected then
                invalidOp "Invalid committed RTC window"

            let decode row =
                CartesianActions.decode row |> Result.defaultWith invalidOp

            let origin = decode anchor

            let rows =
                values
                |> List.map (
                    MotionJson.numbers 16
                    >> toolState contract.GeometryId
                    >> decode
                    >> CartesianActions.relative origin
                    >> CartesianActions.encode
                )

            Some(
                JsonSerializer.SerializeToNode
                    {| version = 2
                       contract_id = contract.Id
                       committed_steps = n
                       reference = rows |}
            )
