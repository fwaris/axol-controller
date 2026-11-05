namespace Axol.Motion

open System
open System.Text.Json
open System.Threading

module PosePlanner =
    let plan options (model: MotionModel) request (input: JsonElement) context report (token: CancellationToken) =
        async {
            let action = input.GetProperty "action"
            let start = MotionJson.numbers 14 (input.GetProperty "start")

            let needsLift =
                match model.MinimumTipHeight with
                | None -> false
                | Some table ->
                    SurfaceRecovery.heights model start
                    |> List.exists (fun h -> h < table + SurfacePolicy.Margin)

            if not needsLift then
                return! PreparationPlanner.plan options model request input context report token
            else
                if
                    MotionJson.optional "pose_retraction_policy" action
                    |> Option.map MotionJson.text
                    <> Some SurfaceRecovery.retractionPolicy
                then
                    invalidOp "Reconnect matching app and adapter for lift-first Table ready planning"

                let goal = SurfaceRecovery.targetFor TableRetraction model start token
                let prefix = BasicPlanner.tableReadyTiming model [ start; goal ] 10. token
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
