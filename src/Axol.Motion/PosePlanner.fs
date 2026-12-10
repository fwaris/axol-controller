namespace Axol.Motion

open System
open System.Text.Json
open System.Threading

module PosePlanner =
    let private raisedPlan
        elbowSpeed
        (model: MotionModel)
        request
        (input: JsonElement)
        (context: JsonElement)
        (token: CancellationToken)
        =
        let action = input.GetProperty "action"
        let start = MotionJson.numbers 14 (input.GetProperty "start")
        RaisedReady.entry model start |> ignore
        let goal = DefaultPose.targetForAction model action TableReadySplayed

        let timed =
            BasicPlanner.tableReadyTrackingTiming elbowSpeed model [ start; goal ] 60. token

        RaisedReady.checkPath model action timed.Positions token

        let table =
            MotionJson.optional "workspace" action |> Option.map MotionGeometry.table

        let geometryModel = { model with MinimumTipHeight = None }

        let bounds =
            MotionGeometry.checkPath geometryModel timed.Positions None None table token

        MotionGeometry.checkDepthSweep model timed.Positions token

        let forward =
            max (MotionGeometry.bounds model start).Forward (MotionGeometry.bounds model goal).Forward
            + 0.02

        if
            bounds.Forward > forward
            || bounds.Left > 0.98
            || bounds.Right > 0.98
            || bounds.Rear > 0.88
        then
            invalidOp "Raised ready recovery exceeds the preparation corridor"

        let threshold = MotionJson.number (context.GetProperty "default_contact_threshold")

        if threshold <= 0. then
            invalidOp "Positive SDK contact threshold required"

        let samples = List.toArray timed.Positions

        let floor =
            MotionGeometry.boxesFromFrames model (MotionModel.frames model start)
            |> List.find (fun (name, _) -> name = "base")
            |> snd
            |> List.minBy _.Z
            |> _.Z

        let limits =
            { Forward = forward
              Side = 0.98
              Rear = 0.88
              Floor = floor }

        let binding = action.GetProperty "preparation_binding"

        let preview =
            MotionResult.objectOf
                [ "carry_policy", MotionResult.value "forward_fold_v1"
                  "default_pose_policy", MotionResult.value DefaultPose.policy
                  "profile", MotionResult.value (DefaultPose.profile TableReadySplayed)
                  "raised_ready_policy", MotionResult.value RaisedReady.policy
                  "model_id", MotionResult.value model.Id
                  "start", MotionResult.value start
                  "target", MotionResult.value goal
                  "duration", MotionResult.value timed.Duration
                  "stages", MotionResult.value [ timed.Duration ]
                  "bounds", MotionResult.value bounds
                  "limits", MotionResult.value limits
                  "table_ready_surface", MotionResult.value (List.min (RaisedReady.heights model goal))
                  "links",
                  MotionResult.value
                      [ for i in 0..32 ->
                            MotionGeometry.links
                                model
                                samples[int (Math.Round(float i * float (samples.Length - 1) / 32.))] ]
                  "preparation_binding", MotionResult.raw binding ]

        if table.IsSome then
            preview["workspace"] <- MotionResult.raw (action.GetProperty "workspace")

        MotionResult.create
            model
            request
            timed.Positions
            []
            [ "carry_policy", MotionResult.value "forward_fold_v1"
              "default_pose_policy", MotionResult.value DefaultPose.policy
              "preparation_profile", MotionResult.value (DefaultPose.profile TableReadySplayed)
              "raised_ready_policy", MotionResult.value RaisedReady.policy
              "request_id", MotionResult.raw (action.GetProperty "request_id")
              "preparation_binding", MotionResult.raw binding
              "preparation_preview", preview
              "rest_contact_threshold", MotionResult.value threshold ]



    let private planRoute
        options
        (model: MotionModel)
        request
        (input: JsonElement)
        context
        report
        (token: CancellationToken)
        =
        async {
            let action = input.GetProperty "action"
            let start = MotionJson.numbers 14 (input.GetProperty "start")

            let transfer =
                DefaultPose.parse (MotionJson.text (action.GetProperty "kind"))
                |> Option.bind (fun pose ->
                    DefaultPose.transferRoute model start pose (DefaultPose.targetForAction model action pose))

            let needsLift =
                match model.MinimumTipHeight with
                | None -> false
                | Some table ->
                    SurfaceRecovery.heights model start
                    |> List.exists (fun h -> h < table + SurfacePolicy.Margin)

            if (MotionJson.optional "raised_ready_policy" action).IsSome then
                return raisedPlan options.TableReadyElbowRadPerSec model request input context token
            elif not needsLift || transfer.IsSome then
                return! PreparationPlanner.plan options model request input context report token
            else
                if
                    MotionJson.optional "pose_retraction_policy" action
                    |> Option.map MotionJson.text
                    <> Some SurfaceRecovery.retractionPolicy
                then
                    invalidOp "Reconnect matching app and adapter for lift-first Table ready planning"

                let goal = SurfaceRecovery.targetFor TableRetraction model start token

                let prefix =
                    BasicPlanner.tableReadyTrackingTiming
                        options.TableReadyElbowRadPerSec
                        model
                        [ start; goal ]
                        10.
                        token

                MotionGeometry.checkDepthSweep model prefix.Positions token
                SurfaceRecovery.checkPathFor TableRetraction model prefix.Positions token

                let table =
                    MotionJson.optional "workspace" action |> Option.map MotionGeometry.table

                let prefixBounds =
                    MotionGeometry.checkPath
                        { model with MinimumTipHeight = None }
                        prefix.Positions
                        None
                        None
                        table
                        token

                let tailInput = MotionResult.raw input
                tailInput["start"] <- MotionResult.value goal
                let tailRequest = tailInput.ToJsonString()

                let! tail =
                    PreparationPlanner.plan
                        options
                        model
                        tailRequest
                        (MotionResult.element tailInput)
                        context
                        report
                        token

                let path =
                    prefix.Positions
                    @ (tail.GetProperty("path").EnumerateArray()
                       |> Seq.skip 1
                       |> Seq.map (MotionJson.numbers 14)
                       |> Seq.toList)

                if path.Length > 72001 then
                    invalidOp "Lift-first retraction exceeds the 600-second preparation bound"

                let preview = MotionResult.raw (tail.GetProperty "preparation_preview")
                let oldBounds = tail.GetProperty("preparation_preview").GetProperty "bounds"

                let bounds: SweepBounds =
                    { Forward = MotionJson.number (oldBounds.GetProperty "forward")
                      Rear = MotionJson.number (oldBounds.GetProperty "rear")
                      Left = MotionJson.number (oldBounds.GetProperty "left")
                      Right = MotionJson.number (oldBounds.GetProperty "right")
                      Width = MotionJson.number (oldBounds.GetProperty "width")
                      MinimumZ = MotionJson.number (oldBounds.GetProperty "minimum_z") }
                    |> MotionGeometry.merge prefixBounds

                let limits = tail.GetProperty("preparation_preview").GetProperty "limits"
                let forward = MotionJson.number (limits.GetProperty "forward")
                let side = MotionJson.number (limits.GetProperty "side")
                let rear = MotionJson.number (limits.GetProperty "rear")

                if
                    prefixBounds.Forward > forward
                    || prefixBounds.Left > side
                    || prefixBounds.Right > side
                    || prefixBounds.Rear > rear
                then
                    invalidOp "Lift-first entry exceeds the validated pose corridor"

                let metadata =
                    MotionResult.objectOf
                        [ "version", MotionResult.value 1
                          "policy", MotionResult.value SurfaceRecovery.retractionPolicy
                          "prefix_samples", MotionResult.value prefix.Positions.Length
                          "prefix_duration", MotionResult.value prefix.Duration ]

                let stages =
                    prefix.Duration
                    :: (tail.GetProperty("preparation_preview").GetProperty("stages").EnumerateArray()
                        |> Seq.map (fun v -> prefix.Duration + MotionJson.number v)
                        |> Seq.toList)

                let samples = List.toArray path
                preview["start"] <- MotionResult.value start
                preview["duration"] <- MotionResult.value (float (path.Length - 1) / 120.)
                preview["stages"] <- MotionResult.value stages
                preview["bounds"] <- MotionResult.value bounds

                preview["links"] <-
                    MotionResult.value
                        [ for i in 0..32 ->
                              MotionGeometry.links
                                  model
                                  samples[int (Math.Round(float i * float (samples.Length - 1) / 32.))] ]

                preview["pose_retraction"] <- metadata.DeepClone()
                let threshold = MotionJson.number (context.GetProperty "default_contact_threshold")

                if threshold <= 0. then
                    invalidOp "Positive SDK contact threshold required"

                let extras =
                    [ for property in tail.EnumerateObject() do
                          if
                              List.contains
                                  property.Name
                                  [ "carry_policy"
                                    "default_pose_policy"
                                    "preparation_profile"
                                    "request_id"
                                    "preparation_binding" ]
                          then
                              yield property.Name, MotionResult.raw property.Value ]

                return
                    MotionResult.create
                        model
                        request
                        path
                        []
                        (extras
                         @ [ "preparation_preview", preview
                             "pose_retraction", metadata
                             "rest_contact_threshold", MotionResult.value threshold ])
        }

    /// A scene override removes estimated-scene enforcement, not the preference
    /// for a route that clears the operator's tabletop. Keep the original request
    /// and override binding; never grant task authority through this preference.
    let plan options (model: MotionModel) request (input: JsonElement) context report (token: CancellationToken) =
        async {
            let action = input.GetProperty "action"

            let preferredHeight =
                if
                    PoseSceneOverride.enabled action
                    && MotionJson.text (action.GetProperty "kind") = DefaultPose.profile TableReadySplayed
                then
                    MotionJson.optional "table_ready_goal_height" action
                    |> Option.map MotionJson.number
                else
                    None

            let! preferred =
                async {
                    match preferredHeight with
                    | None -> return None
                    | Some height ->
                        let guardedInput = MotionResult.raw input
                        let guardedAction = (nonNull guardedInput["action"]).AsObject()
                        guardedAction.Remove "pose_scene_override_policy" |> ignore
                        guardedAction["minimum_tip_height"] <- MotionResult.value height
                        guardedAction["pose_retraction_policy"] <- MotionResult.value SurfaceRecovery.retractionPolicy
                        guardedAction["tip_height_version"] <- MotionResult.value SurfacePolicy.Version
                        guardedAction["gripper_surface_margin"] <- MotionResult.value SurfacePolicy.Margin
                        guardedAction["gripper_surface_geometry"] <- MotionResult.value SurfacePolicy.GeometryId

                        let guardedModel =
                            { model with
                                MinimumTipHeight = Some height
                                DepthScene = None }

                        try
                            let! route =
                                planRoute
                                    options
                                    guardedModel
                                    (guardedInput.ToJsonString())
                                    (MotionResult.element guardedInput)
                                    context
                                    report
                                    token

                            token.ThrowIfCancellationRequested()
                            let result = MotionResult.raw route
                            let preview = (nonNull result["preparation_preview"]).AsObject()

                            // The public plan still describes the explicitly selected
                            // override. Internal recovery metadata must not masquerade
                            // as runtime height enforcement under that override.
                            for name in
                                [ "minimum_tip_height"
                                  "tip_height_version"
                                  "gripper_surface_margin"
                                  "gripper_surface_geometry"
                                  "pose_retraction" ] do
                                result.AsObject().Remove name |> ignore

                            preview.Remove "pose_retraction" |> ignore
                            result["pose_scene_override_policy"] <- MotionResult.value PoseSceneOverride.policy
                            preview["pose_scene_override_policy"] <- MotionResult.value PoseSceneOverride.policy
                            result["preferred_scene_height"] <- MotionResult.value height
                            let threshold = MotionJson.number (context.GetProperty "default_contact_threshold")

                            if threshold <= 0. then
                                invalidOp "Positive SDK contact threshold required"

                            result["rest_contact_threshold"] <- MotionResult.value threshold

                            let path =
                                route.GetProperty("path").EnumerateArray()
                                |> Seq.map (MotionJson.numbers 14)
                                |> Seq.toList

                            let digest = MotionResult.digest request model.ProfileId [ path ]
                            result["digest"] <- MotionResult.value digest
                            preview["digest"] <- MotionResult.value digest
                            return Some(MotionResult.element result)
                        with
                        | :? InvalidOperationException
                        | SurfaceRejected _
                        | SurfaceReserveRejected _ ->
                            // Preserve the existing explicit override when no
                            // height-constrained route is feasible. Robot constraints
                            // and independent acceptance still apply to that route.
                            return None
                }

            match preferred with
            | Some route -> return route
            | None -> return! planRoute options model request input context report token
        }
