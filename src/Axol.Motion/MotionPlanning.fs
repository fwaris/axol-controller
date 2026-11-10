namespace Axol.Motion

open System
open System.Text.Json
open System.Threading

module MotionPlanning =
    let defaults =
        { Workers = max 1 (min 8 (Environment.ProcessorCount - 2))
          MaxSearchSeconds = 120. }

    /// Pure numerical dispatch shared by real and simulation sessions. The
    /// caller owns networking and cancellation; no branch can enable motors.
    let plan
        (options: PlanningOptions)
        (model: MotionModel)
        (request: string)
        (context: JsonElement)
        (report: PlanningProgress -> unit)
        (token: CancellationToken)
        =
        async {
            do! Async.SwitchToThreadPool()
            token.ThrowIfCancellationRequested()

            if request.Length > 1024 * 1024 then
                invalidArg "request" "Planning request exceeds its bounded size"

            use document = JsonDocument.Parse(request: string)
            let input = document.RootElement
            let action = input.GetProperty "action"
            let kind = MotionJson.text (action.GetProperty "kind")
            PoseSceneOverride.enabled action |> ignore

            let minimum =
                MotionJson.optional "minimum_tip_height" action |> Option.map MotionJson.number

            match minimum with
            | Some height ->
                if
                    height <= -1.
                    || height >= 2.
                    || (MotionJson.optional "gripper_surface_margin" action
                        |> Option.map MotionJson.number)
                       <> Some SurfacePolicy.Margin
                    || (MotionJson.optional "gripper_surface_geometry" action
                        |> Option.map MotionJson.text)
                       <> Some SurfacePolicy.GeometryId
                    || (MotionJson.optional "tip_height_version" action |> Option.map _.GetInt32())
                       <> Some SurfacePolicy.Version
                then
                    invalidArg
                        "minimum_tip_height"
                        "A finite tabletop estimate between -1 and 2 m and matching scene height clearance support are required."
            | None -> ()

            let depth =
                MotionJson.optional "pose_depth_grid" action
                |> Option.map (fun data ->
                    if not (DefaultPose.parse kind |> Option.exists DefaultPose.isTable) then
                        invalidArg "depth" "Depth scene is only supported for Table ready"

                    let grid = PoseDepthGrid.Read(action.GetProperty("request_id").GetGuid(), data)

                    let boxes =
                        model.Envelope
                        |> List.filter (fun b -> b.Link.StartsWith("left_") || b.Link.StartsWith("right_"))
                        |> List.map (fun b ->
                            let hulls =
                                model.Surfaces
                                |> List.filter (fun s -> s.Link = b.Link)
                                |> List.collect _.Vertices

                            if hulls.IsEmpty then
                                b
                            else
                                let points = hulls @ b.Corners

                                let ends axis =
                                    [ List.map axis points |> List.min; List.map axis points |> List.max ]

                                { b with
                                    Corners =
                                        [ for x in ends _.X do
                                              for y in ends _.Y do
                                                  for z in ends _.Z do
                                                      yield FsIK.Geometry.v x y z ] })

                    grid, boxes)

            let model =
                { model with
                    MinimumTipHeight = minimum
                    DepthScene = depth }

            report
                { RequestId = kind
                  Stage = "Calculating " + kind
                  Completed = 0
                  Total = 1 }

            match kind with
            | "surface_recovery" -> return RecoveryPlanner.plan model request input context token
            | "preparation_default_table"
            | "preparation_default_table_splayed" ->
                return! PosePlanner.plan options model request input context report token
            | "preparation_raise"
            | "preparation_unfold"
            | "preparation_default_vr" ->
                return! PreparationPlanner.plan options model request input context report token
            | "task_policy" when MotionJson.optional "cartesian" action |> Option.isSome ->
                return CartesianPlanner.plan model request input token
            | "task_policy"
            | "task_return" -> return TaskPlanner.plan model request input token
            | "policy" -> return TaskPlanner.policyPrefix model request input token
            | "task_visualization" when MotionJson.optional "cartesian" action |> Option.isSome ->
                return CartesianPlanner.preview model input token
            | "task_visualization" -> return SurfacePreview.create model input token
            | "hold"
            | "rest"
            | "saved"
            | "joint"
            | "translate" -> return BasicPlanner.plan model request input context token
            | _ -> return invalidArg "kind" "Unsupported arm planning operation"
        }
