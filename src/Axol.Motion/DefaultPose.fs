namespace Axol.Motion

open System
open System.Text.Json

type DefaultPose =
    | VrReady
    | TableReady
    | TableReadySplayed

module DefaultPose =
    let policy = "compact_defaults_v1"

    let name =
        function
        | VrReady -> "VR ready"
        | TableReady -> "Table ready"
        | TableReadySplayed -> "Table ready (splayed elbows)"

    let profile =
        function
        | VrReady -> "preparation_default_vr"
        | TableReady -> "preparation_default_table"
        | TableReadySplayed -> "preparation_default_table_splayed"

    let parse =
        function
        | "preparation_default_vr" -> Some VrReady
        | "preparation_default_table" -> Some TableReady
        | "preparation_default_table_splayed" -> Some TableReadySplayed
        | _ -> None

    let destination =
        function
        | VrReady -> "vr_ready"
        | TableReady -> "table_ready"
        | TableReadySplayed -> "table_ready_splayed"

    let fromDestination =
        function
        | "vr_ready" -> Some VrReady
        | "table_ready" -> Some TableReady
        | "table_ready_splayed" -> Some TableReadySplayed
        | _ -> None

    let isTable =
        function
        | TableReady
        | TableReadySplayed -> true
        | VrReady -> false

    let target (model: MotionModel) =
        function
        | TableReady ->
            model.TableReady
            |> Option.defaultWith (fun () ->
                invalidOp "Raised Table ready calibration missing. Update the robot adapter and reconnect.")
        | TableReadySplayed ->
            model.TableReadySplayed
            |> Option.defaultWith (fun () -> invalidOp "Splayed Table ready calibration missing for this arm model.")
        | VrReady ->
            let left =
                [ -9.; -5.; 0.; 18.; 0.; 0.; -9. ]
                |> List.map (fun angle -> angle * Math.PI / 180.)

            left @ List.map (~-) left

    /// Use the normal tabletop setting for settling clearance even when an explicit
    /// one-use review permits a smaller margin on the way to the destination.
    let targetForAction (model: MotionModel) (action: JsonElement) pose =
        let baseline = target model pose

        match MotionJson.optional "table_ready_goal_height" action with
        | None -> baseline
        | Some value ->
            let tabletop = MotionJson.number value

            if
                pose <> TableReadySplayed
                || (MotionJson.optional "operator_direct" action |> Option.map _.ValueKind)
                   <> Some JsonValueKind.True
                || (model.MinimumTipHeight
                    |> Option.forall (fun effective ->
                        let offset = tabletop - effective
                        abs offset > 1e-9 && abs (offset - 0.008) > 1e-9))
            then
                invalidArg "table_ready_goal_height" "Invalid tabletop binding for splayed Table ready"

            let settledFloor = tabletop + SurfacePolicy.Margin + 0.008

            baseline :: model.TableReadySplayedLevels
            |> List.tryFind (fun q -> snd (SurfaceClearance.lowest model (MotionModel.frames model q)) >= settledFloor)
            |> Option.defaultWith (fun () ->
                invalidOp
                    $"No calibrated splayed Table ready posture clears {settledFloor:F3} m with settling reserve.")
