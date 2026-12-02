namespace Axol.Motion

open System
open System.Text.Json
open System.Threading
open FsIK
open FsMotion

module BasicPlanner =
    let private require =
        function
        | Ok value -> value
        | Error error -> invalidOp error

    let private timingAtScale scale velocities (model: MotionModel) (points: float list list) maximum cancellation =
        let limits =
            { Rate = 120
              Velocity = velocities
              Acceleration = List.replicate 14 (0.2 * scale * scale)
              TipSpeed = 0.02 * scale
              MaxSegmentSeconds = 150.
              MaxTotalSeconds = maximum }

        CoordinatedTiming.retime limits (MotionGeometry.tips model) points cancellation
        |> require

    let timing (model: MotionModel) (points: float list list) maximum cancellation =
        timingAtScale 1. (List.replicate 14 0.1) model points maximum cancellation

    /// Table-ready moves allow extra settling time for the compliant SDK controller.
    /// Retiming changes the validated schedule; it never relaxes tracking limits.
    let tableReadyTiming (model: MotionModel) (points: float list list) maximum cancellation =
        timingAtScale 0.5 (List.replicate 14 0.05) model points maximum cancellation

    /// Preparation routes can subdivide long stages while preserving their limits.
    let tableReadyTrackingTiming elbowRadPerSec (model: MotionModel) (points: float list list) maximum cancellation =
        // The live right elbow accumulated two degrees of lag during the
        // previous 0.05 rad/s route. Retime both elbows more slowly; retain
        // the same path, hard tracking stop and all other motion ceilings.
        let elbowLimit = TableReadyElbowSpeed.require elbowRadPerSec

        let velocities =
            List.init 14 (fun index -> if index % 7 = 3 then elbowLimit else 0.05)

        timingAtScale 0.5 velocities model points maximum cancellation

    let private allowedTarget (model: MotionModel) (target: float list) =
        if target.Length <> 14 || not (List.forall Double.IsFinite target) then
            invalidArg "target" "Fourteen target joints required"

        List.iter2
            (fun bound value ->
                if value < bound.Lower || value > bound.Upper then
                    invalidArg "target" "Target exceeds joint limits")
            model.Limits
            target

    let private route (model: MotionModel) (start: float list) (goal: float list) (cancellation: CancellationToken) =
        MotionGeometry.check model start None None None |> ignore
        MotionGeometry.check model goal None None None |> ignore

        let direct () =
            let result = timing model [ start; goal ] 150. cancellation

            MotionGeometry.checkPath model result.Positions None None None cancellation
            |> ignore

            result

        let search () =
            let options =
                { Planner.defaults with
                    Margin = 0.
                    MaxSeconds = 20.
                    MaxNodes = 8000 }

            let points =
                if model.RustNumerics then
                    NativeRoute.plan model options start goal cancellation
                else
                    let path =
                        Planner.plan
                            options
                            model.Robot
                            model.ProfileId
                            model.Collision
                            model.NativeJoints
                            (MotionModel.configuration model start)
                            (MotionModel.configuration model goal)
                            cancellation
                        |> Result.mapError (fun error -> $"Collision-aware route rejected: {error}")
                        |> require

                    path.Configurations
                    |> List.map (fun q -> model.NativeJoints |> List.map (fun name -> q[name]))

            let result = timing model points 150. cancellation

            MotionGeometry.checkPath model result.Positions None None None cancellation
            |> ignore

            result

        if
            model.RustNumerics
            && (not model.PairRules.IsEmpty || not model.BoxRules.IsEmpty)
        then
            search ()
        else
            try
                direct ()
            with :? MotionGeometryRejected ->
                search ()

    let plan
        (model: MotionModel)
        (request: string)
        (input: JsonElement)
        (context: JsonElement)
        (cancellation: CancellationToken)
        =
        let action = input.GetProperty "action"
        let kind = MotionJson.text (action.GetProperty "kind")
        let measured = MotionJson.numbers 14 (input.GetProperty "start")
        let start, adjustments = MotionGeometry.normalize model "start" measured
        let extra name value = name, MotionResult.value value

        let additional, path, adjustments =
            match kind with
            | "hold" -> [], [ start; start ], adjustments
            | "joint" ->
                let side = MotionJson.text (action.GetProperty "side")
                let joint = MotionJson.text (action.GetProperty "joint")
                let delta = MotionJson.number (action.GetProperty "delta_rad")

                let names =
                    [ "shoulder_1"
                      "shoulder_2"
                      "shoulder_3"
                      "elbow"
                      "wrist_1"
                      "wrist_2"
                      "wrist_3" ]

                if
                    not (List.contains side [ "left"; "right" ])
                    || not (List.contains joint names)
                    || abs delta <= 0.
                    || abs delta > Math.PI / 36.
                then
                    invalidArg "action" "Invalid supervised joint step"

                let index = (if side = "left" then 0 else 7) + List.findIndex ((=) joint) names
                let goal = start |> List.mapi (fun i q -> if i = index then q + delta else q)
                allowedTarget model goal
                let result = timing model [ start; goal ] 150. cancellation

                MotionGeometry.checkPath model result.Positions None None None cancellation
                |> ignore

                [], result.Positions, adjustments
            | "saved" ->
                if MotionJson.text (action.GetProperty "model_id") <> model.Id then
                    invalidArg "action" "Saved pose belongs to another model"

                let target, corrections =
                    MotionGeometry.normalize model "saved target" (MotionJson.numbers 14 (action.GetProperty "target"))

                [], (route model start target cancellation).Positions, adjustments @ corrections
            | "rest" ->
                let target, corrections =
                    MotionGeometry.normalize
                        model
                        "rest target"
                        (MotionJson.numbers 14 (context.GetProperty "rest_target"))

                allowedTarget model target
                let threshold = MotionJson.number (context.GetProperty "rest_contact_threshold")

                if threshold <= 0. then
                    invalidArg "context" "Positive reset contact guard required"

                let frames = MotionModel.frames model start

                let distances = MotionModel.collisionMeasurements model frames
                let capsules, boxes = List.splitAt model.PairRules.Length distances

                let allowEntry rules initial =
                    List.map2
                        (fun rule struct (_, _, distance, _) ->
                            { rule with
                                MinimumDistance = min rule.MinimumDistance (distance - 1e-6) })
                        rules
                        initial

                let recovery =
                    MotionModel.withCollisionRules
                        model
                        (allowEntry model.PairRules capsules)
                        (allowEntry model.BoxRules boxes)

                let result = route recovery start target cancellation
                MotionGeometry.collisionAtFrames model (MotionModel.frames model target)

                let native =
                    MotionJson.optional "native_reset" context |> Option.exists _.GetBoolean()

                if native && result.Duration > 30. then
                    invalidOp "F# reset cannot meet the guarded 30-second playback limit"

                [ extra "baseline" "vr_settled_rest"
                  extra "rest_contact_threshold" threshold
                  extra "native_reset" native ]
                @ (MotionJson.optional "reset_profile" context
                   |> Option.map (fun profile -> [ "reset_profile", MotionResult.raw profile ])
                   |> Option.defaultValue []),
                result.Positions,
                adjustments @ corrections
            | "translate" ->
                let side = MotionJson.text (action.GetProperty "side")

                if not (List.contains side [ "left"; "right" ]) then
                    invalidArg "side" "Choose a valid arm"

                let delta = MotionJson.vector (action.GetProperty "delta")

                if Geometry.norm delta <= 0. || Geometry.norm delta > 0.100001 then
                    invalidArg "delta" "Hand translation must be at most 10 cm"

                let offset = if side = "left" then 0 else 7
                let chain = if side = "left" then model.Left else model.Right
                let seed = start |> List.skip offset |> List.take 7
                let result = Translation.planContinuous chain seed delta |> require
                cancellation.ThrowIfCancellationRequested()

                let rows =
                    result.Samples
                    |> List.map (fun arm ->
                        if offset = 0 then
                            arm @ (start |> List.skip 7)
                        else
                            (start |> List.take 7) @ arm)

                MotionGeometry.checkPath model rows None None None cancellation |> ignore
                [], rows, adjustments
            | _ -> invalidArg "kind" "Unsupported app arm planner request"

        let table =
            MotionJson.optional "workspace" action |> Option.map MotionGeometry.table

        if table.IsSome then
            MotionGeometry.checkPath model path None None table cancellation |> ignore

        let environment =
            [ for name in [ "operator_environment"; "workspace" ] do
                  match MotionJson.optional name action with
                  | Some value -> yield name, MotionResult.raw value
                  | None -> () ]

        MotionResult.create model request path adjustments (additional @ environment)

    let visualization (model: MotionModel) (input: JsonElement) =
        let action = input.GetProperty "action"

        let rows =
            let start = MotionJson.numbers 16 (action.GetProperty "state")

            let actions =
                action.GetProperty("actions").EnumerateArray()
                |> Seq.map (MotionJson.numbers 16)
                |> Seq.toList

            if actions.Length <> 32 then
                invalidArg "actions" "Expected 32 native action rows"

            start :: actions

        let links =
            rows
            |> List.map (fun row ->
                if row |> List.exists (fun q -> abs q > 100.) then
                    invalidArg "actions" "Display value exceeds resource bounds"

                let q = List.take 7 row @ (row |> List.skip 8 |> List.take 7)
                let points = MotionGeometry.links model q

                if
                    points
                    |> List.collect id
                    |> List.exists (fun value -> not (Double.IsFinite value) || abs value > 3.)
                then
                    invalidOp "Invalid display geometry"

                points)

        MotionResult.objectOf
            [ "visualization_only", MotionResult.value true
              "model_id", MotionResult.value model.Id
              "duration", MotionResult.value 4.
              "links", MotionResult.value links ]
        |> MotionResult.element
