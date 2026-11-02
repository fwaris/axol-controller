namespace Axol.Motion

open System
open FsIK

type CarryPolicy = ForwardFoldV1

type CarryPostureFailure =
    | HandBehindTorso of string
    | GripperFacesAway of string
    | ForearmFacesAway of string
    | HandOnWrongSide of string
    | CarryHandTooLow of string
    | CarryElbowTooLow of string

module CarryPolicy =
    let identifier ForwardFoldV1 = "forward_fold_v1"

    let parse value : Result<CarryPolicy, string> =
        if value = identifier ForwardFoldV1 then
            Ok ForwardFoldV1
        else
            Error "Forward-fold carry support required; update matching app and adapters."

    let describe failure =
        let side, reason =
            match failure with
            | HandBehindTorso side -> side, "open-gripper envelope must be 20 mm ahead of the torso"
            | GripperFacesAway side -> side, "gripper must point within 45 degrees of robot front (+X)"
            | ForearmFacesAway side -> side, "wrist must be at least 20 mm forward of the elbow"
            | HandOnWrongSide side -> side, "hand must remain on its own side of the robot"
            | CarryHandTooLow side -> side, "hand tip must reach 0.67 m"
            | CarryElbowTooLow side -> side, "elbow must reach 0.65 m"

        $"Forward carry: {side} {reason}."

    /// Endpoint semantics only. Complete trajectory geometry is checked separately.
    let validate (model: MotionModel) (q: float list) : Result<unit, CarryPostureFailure> =
        let frames = MotionModel.frames model q
        let boxes = MotionGeometry.boxesFromFrames model frames |> Map.ofList
        let front = boxes["base"] @ boxes["s1"] |> List.map _.X |> List.max
        let tips = MotionGeometry.tipsFromFrames frames

        [ for side, index, sign in [ "left", 0, 1.; "right", 1, -1. ] do
              let hand = boxes[side + "_gripper"]
              let elbow = frames[side + "_e2"].Position
              let wrist = frames[side + "_w0"].Position

              let direction =
                  Geometry.rotate frames[side + "_gripper"].Orientation (Geometry.v 0. 0. -1.)

              if hand |> List.exists (fun p -> p.X < front + 0.02 - 1e-9) then
                  yield HandBehindTorso side

              if direction.X < cos (Math.PI / 4.) - 1e-9 then
                  yield GripperFacesAway side

              if wrist.X - elbow.X < 0.02 - 1e-9 then
                  yield ForearmFacesAway side

              if hand |> List.exists (fun p -> sign * p.Y < -1e-9) then
                  yield HandOnWrongSide side

              if tips[index].Z < 0.67 - 1e-9 then
                  yield CarryHandTooLow side

              if elbow.Z < 0.65 - 1e-9 then
                  yield CarryElbowTooLow side ]
        |> List.tryHead
        |> Option.map Error
        |> Option.defaultValue (Ok())

    let candidates (model: MotionModel) : float list list =
        [ for shoulder in [ -75.; -60.; -45.; -30.; 0. ] do
              for outward in [ -70.; -55.; -40.; -25. ] do
                  for plane in [ -90.; -60.; -30.; 0.; 30.; 60.; 90. ] do
                      for fold in [ 100.; 120.; 140. ] do
                          let left =
                              [ shoulder; outward; plane; fold; 0.; 0.; 0. ]
                              |> List.map (fun d -> d * Math.PI / 180.)

                          let q = left @ List.map (~-) left

                          if validate model q = Ok() then
                              yield q ]

    /// The forward allowance is relative to the best member of this validated set.
    let rank (bounds: 'a -> SweepBounds) (duration: 'a -> float) (values: 'a list) : 'a list =
        match values with
        | [] -> []
        | _ ->
            let minimum = values |> List.map (bounds >> _.Forward) |> List.min

            let near, further =
                values
                |> List.partition (fun value -> (bounds value).Forward <= minimum + 0.05 + 1e-9)

            let tucked value =
                let b = bounds value
                b.Width, b.Rear, duration value, b.Forward

            (near |> List.sortBy tucked)
            @ (further |> List.sortBy (fun value -> (bounds value).Forward, tucked value))
