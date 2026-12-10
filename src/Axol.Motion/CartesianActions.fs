namespace Axol.Motion

open System
open FsIK

/// A tool action contains a pose, never an alternative set of joint angles.
type ToolAction = { Pose: Pose; Jaw: float }

type DualToolAction = { Left: ToolAction; Right: ToolAction }

type CartesianObservation =
    { ObservationId: string
      CapturedAt: int64
      GeometryId: string
      Tools: DualToolAction }

type CartesianChunk =
    { ContractId: string
      Anchor: CartesianObservation
      RelativeActions: DualToolAction list }

/// Serialization and fixed-observation frame algebra. No IK or movement authority.
module CartesianActions =
    [<Literal>]
    let Contract = "axol_cartesian_tools_v1"

    [<System.Runtime.InteropServices.DllImport("axol_camera",
                                               CallingConvention =
                                                   System.Runtime.InteropServices.CallingConvention.Cdecl)>]
    extern int private axol_decode_tools(float[] row, [<System.Runtime.InteropServices.Out>] float[] output)

    [<System.Runtime.InteropServices.DllImport("axol_camera",
                                               CallingConvention =
                                                   System.Runtime.InteropServices.CallingConvention.Cdecl)>]
    extern int private axol_encode_tools(float[] row, [<System.Runtime.InteropServices.Out>] float[] output)

    [<System.Runtime.InteropServices.DllImport("axol_camera",
                                               CallingConvention =
                                                   System.Runtime.InteropServices.CallingConvention.Cdecl)>]
    extern int private axol_compose_tools(
        float[] anchor,
        float[] target,
        int relative,
        [<System.Runtime.InteropServices.Out>] float[] output
    )

    let internal pack (value: DualToolAction) =
        [| for tool in [ value.Left; value.Right ] do
               let p, q = tool.Pose.Position, tool.Pose.Orientation
               yield! [| p.X; p.Y; p.Z; q.W; q.X; q.Y; q.Z; tool.Jaw |] |]

    let private unpack (v: float array) =
        let tool i =
            { Pose =
                { Position = Geometry.v v[i] v[i + 1] v[i + 2]
                  Orientation =
                    { W = v[i + 3]
                      X = v[i + 4]
                      Y = v[i + 5]
                      Z = v[i + 6] } }
              Jaw = v[i + 7] }

        { Left = tool 0; Right = tool 8 }

    [<System.Runtime.InteropServices.DllImport("axol_camera",
                                               CallingConvention =
                                                   System.Runtime.InteropServices.CallingConvention.Cdecl)>]
    extern int private axol_task_targets(
        float[] anchor,
        float[] rows,
        [<System.Runtime.InteropServices.Out>] float[] output,
        int& failed
    )

    let internal taskTargets anchor (source: System.Text.Json.JsonElement) =
        if source.GetArrayLength() <> 32 then
            invalidOp "Expected 32 Cartesian source rows"

        let rows =
            source.EnumerateArray() |> Seq.collect (MotionJson.numbers 20) |> Seq.toArray

        let output = Array.zeroCreate<float> (32 * 16)
        let mutable failed = 0

        match axol_task_targets (pack anchor, rows, output, &failed) with
        | 0 -> output
        | 1 -> invalidOp $"Cosmos row {failed}: Degenerate rotation column (Parameter 'rotation')"
        | _ -> invalidOp $"Cosmos row {failed}: Invalid Cartesian tool action"

    let decode (values: float list) : Result<DualToolAction, string> =
        if values.Length <> 20 then
            Error "Cartesian action requires twenty finite values"
        else
            let output = Array.zeroCreate<float> 16

            match axol_decode_tools (List.toArray values, output) with
            | 0 -> Ok(unpack output)
            | 1 -> Error "Degenerate rotation column (Parameter 'rotation')"
            | _ -> Error "Cartesian action requires twenty finite values"

    let encode value =
        let output = Array.zeroCreate<float> 20

        if axol_encode_tools (pack value, output) <> 0 then
            invalidArg "value" "Invalid Cartesian tool pose"

        Array.toList output

    let private compose relative anchor target =
        let output = Array.zeroCreate<float> 16

        if axol_compose_tools (pack anchor, pack target, relative, output) <> 0 then
            invalidArg "target" "Invalid Cartesian tool pose"

        unpack output

    let relative anchor target = compose 1 anchor target
    let absolute anchor target = compose 0 anchor target

    let measured (model: MotionModel) (native: float list) : Result<DualToolAction, string> =
        if native.Length <> 16 || not (List.forall Double.IsFinite native) then
            Error "Measured tool conditioning requires sixteen native joint and jaw values"
        else
            let joints = native[0..6] @ native[8..14]
            let frames = MotionModel.frames model joints

            Ok
                { Left =
                    { Pose = frames["left_gripper"]
                      Jaw = native[7] }
                  Right =
                    { Pose = frames["right_gripper"]
                      Jaw = native[15] } }

    /// RTC references come from the committed, retimed trajectory at acknowledged
    /// times. The caller supplies those samples, never raw prediction-row progress.
    let committedPrefix
        (model: MotionModel)
        (anchor: CartesianObservation)
        (samples: (float * float list) list)
        : Result<float list list, string> =
        if anchor.GeometryId <> model.Id then
            Error "Cartesian RTC geometry differs from its observation anchor"
        elif String.IsNullOrWhiteSpace anchor.ObservationId || anchor.CapturedAt <= 0L then
            Error "Cartesian RTC needs a measured observation anchor"
        elif samples.Length < 2 || samples.Length > 32 then
            Error "Cartesian RTC requires two to thirty-two committed samples"
        elif
            samples
            |> List.exists (fun (time, _) -> not (Double.IsFinite time) || time < 0.)
        then
            Error "Invalid acknowledged trajectory time"
        elif samples |> List.pairwise |> List.exists (fun ((a, _), (b, _)) -> b <= a) then
            Error "Committed sample times must increase"
        else
            samples
            |> List.fold
                (fun result (_, sample) ->
                    result
                    |> Result.bind (fun rows ->
                        measured model sample
                        |> Result.map (relative anchor.Tools >> encode >> (fun row -> row :: rows))))
                (Ok [])
            |> Result.map List.rev

    /// Record each decreasing jaw command in its observation frame. Execution is
    /// joined later using the Jetson's first source index and consumed row count.
    let closingRows (model: MotionModel) state (binding: System.Text.Json.JsonElement) (accepted: float list list) =
        let read name =
            MotionJson.numbers 20 (binding.GetProperty(name: string))

        let decodeTool row =
            decode row |> Result.defaultWith invalidOp

        let anchor = read "anchor" |> decodeTool
        let actions = binding.GetProperty("actions").EnumerateArray() |> Seq.toArray
        let previous = state :: accepted

        [ for index, row in List.indexed accepted do
              let target = MotionJson.numbers 20 actions[index] |> decodeTool |> absolute anchor
              let actual = measured model row |> Result.defaultWith invalidOp

              for side, slot, wanted, reached in
                  [ "left", 7, target.Left, actual.Left; "right", 15, target.Right, actual.Right ] do
                  if reached.Jaw < previous[index][slot] then
                      yield
                          {| source_index = index
                             arm = side
                             requested_pose = wanted.Pose
                             accepted_pose = reached.Pose
                             prior_jaw = previous[index][slot]
                             accepted_jaw = reached.Jaw
                             vertical_correction_mm = 1000. * (reached.Pose.Position.Z - wanted.Pose.Position.Z) |} ]
