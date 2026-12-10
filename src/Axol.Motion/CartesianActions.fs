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

    let private unit name value =
        let magnitude = Geometry.norm value

        if magnitude < 1e-8 || not (Double.IsFinite magnitude) then
            invalidArg name "Degenerate rotation column"

        Geometry.scale (1. / magnitude) value

    let private rotation (values: float list) : Quaternion =
        let x = unit "rotation" (Geometry.v values[0] values[1] values[2])
        let rawY = Geometry.v values[3] values[4] values[5]
        let dot = x.X * rawY.X + x.Y * rawY.Y + x.Z * rawY.Z
        let y = unit "rotation" (Geometry.subtract rawY (Geometry.scale dot x))
        let z = Geometry.cross x y
        // Stable matrix-to-quaternion conversion; the 6D values are columns.
        let w, a, b, c =
            if x.X + y.Y + z.Z > 0. then
                let s = 2. * sqrt (1. + x.X + y.Y + z.Z)
                s / 4., (y.Z - z.Y) / s, (z.X - x.Z) / s, (x.Y - y.X) / s
            elif x.X > y.Y && x.X > z.Z then
                let s = 2. * sqrt (1. + x.X - y.Y - z.Z)
                (y.Z - z.Y) / s, s / 4., (y.X + x.Y) / s, (z.X + x.Z) / s
            elif y.Y > z.Z then
                let s = 2. * sqrt (1. + y.Y - x.X - z.Z)
                (z.X - x.Z) / s, (y.X + x.Y) / s, s / 4., (z.Y + y.Z) / s
            else
                let s = 2. * sqrt (1. + z.Z - x.X - y.Y)
                (x.Y - y.X) / s, (z.X + x.Z) / s, (z.Y + y.Z) / s, s / 4.

        let length = sqrt (w * w + a * a + b * b + c * c)

        { W = w / length
          X = a / length
          Y = b / length
          Z = c / length }

    let private readTool (values: float list) : ToolAction =
        { Pose =
            { Position = Geometry.v values[0] values[1] values[2]
              Orientation = rotation values[3..8] }
          Jaw = values[9] }

    let decode (values: float list) : Result<DualToolAction, string> =
        if values.Length <> 20 || not (List.forall Double.IsFinite values) then
            Error "Cartesian action requires twenty finite values"
        else
            try
                Ok
                    { Left = readTool values[0..9]
                      Right = readTool values[10..19] }
            with :? ArgumentException as error ->
                Error error.Message

    let private writeTool (value: ToolAction) =
        let p = value.Pose.Position
        let x = Geometry.rotate value.Pose.Orientation (Geometry.v 1. 0. 0.)
        let y = Geometry.rotate value.Pose.Orientation (Geometry.v 0. 1. 0.)
        [ p.X; p.Y; p.Z; x.X; x.Y; x.Z; y.X; y.Y; y.Z; value.Jaw ]

    let encode (value: DualToolAction) : float list =
        writeTool value.Left @ writeTool value.Right

    let private inverse (pose: Pose) : Pose =
        let orientation = Geometry.conjugate pose.Orientation

        { Orientation = orientation
          Position = Geometry.rotate orientation (Geometry.scale -1. pose.Position) }

    let relative (anchor: DualToolAction) (target: DualToolAction) : DualToolAction =
        { Left =
            { target.Left with
                Pose = Geometry.compose (inverse anchor.Left.Pose) target.Left.Pose }
          Right =
            { target.Right with
                Pose = Geometry.compose (inverse anchor.Right.Pose) target.Right.Pose } }

    let absolute (anchor: DualToolAction) (target: DualToolAction) : DualToolAction =
        { Left =
            { target.Left with
                Pose = Geometry.compose anchor.Left.Pose target.Left.Pose }
          Right =
            { target.Right with
                Pose = Geometry.compose anchor.Right.Pose target.Right.Pose } }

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
