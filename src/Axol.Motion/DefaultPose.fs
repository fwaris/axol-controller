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

            let explicitOverride =
                MotionJson.optional "pose_scene_override_policy" action
                |> Option.exists (fun value -> MotionJson.text value = "set_pose_scene_override_v3")

            let heightBound =
                match model.MinimumTipHeight with
                | None -> explicitOverride
                | Some effective ->
                    let offset = tabletop - effective
                    abs offset <= 1e-9 || abs (offset - 0.008) <= 1e-9

            if
                not (isTable pose)
                || (MotionJson.optional "operator_direct" action |> Option.map _.ValueKind)
                   <> Some JsonValueKind.True
                || not (Double.IsFinite tabletop && tabletop > -1. && tabletop < 2.)
                || not heightBound
            then
                invalidArg "table_ready_goal_height" "Invalid tabletop binding for splayed Table ready"

            // Leave room for measured settling and the task planner's 5 mm path reserve.
            let settledFloor = tabletop + SurfacePolicy.Margin + 0.015

            // The separately reviewed upward recovery has a fixed monotonic route.
            let recovery = MotionJson.optional "raised_ready_policy" action |> Option.isSome

            let levels, lowest =
                if recovery then
                    model.TableReadySplayedLevels, SurfaceClearance.lowest
                else
                    model.FullArmTableLevels |> Map.tryFind (profile pose) |> Option.defaultValue [],
                    SurfaceClearance.fullArmLowest

            baseline :: levels
            |> List.tryFind (fun q -> snd (lowest model (MotionModel.frames model q)) >= settledFloor)
            |> Option.defaultWith (fun () ->
                invalidOp $"No calibrated Table ready posture clears {settledFloor:F3} m with settling reserve.")

    let transferRoute model start pose goal =
        model.VrTableRoute
        |> Option.bind (fun route ->
            let rows name =
                (route.GetProperty(name: string)).EnumerateArray()
                |> Seq.map (MotionJson.numbers 14)
                |> Seq.toList

            let near setting a b =
                let tolerance =
                    MotionJson.number (route.GetProperty(setting: string)) * Math.PI / 180.

                List.forall2 (fun x y -> abs (x - y) <= tolerance) a b

            let vr = target model VrReady
            let endpoints = rows "table_endpoints"
            let via = rows "waypoints"

            if isTable pose && List.contains goal endpoints && near "near_vr_degrees" start vr then
                Some([ start ] @ (if start = vr then [] else [ vr ]) @ via @ [ goal ])
            elif pose = VrReady && List.exists (near "near_table_degrees" start) endpoints then
                Some([ start ] @ List.rev via @ [ vr ])
            else
                None)
