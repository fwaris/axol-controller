namespace Axol.Motion

open System.Text.Json
open System.Threading

module RecoveryPlanner =
    let plan (model: MotionModel) request (input: JsonElement) (context: JsonElement) (token: CancellationToken) =
        let action = input.GetProperty "action"

        if
            MotionJson.text (action.GetProperty "surface_recovery_policy")
            <> SurfaceRecovery.policy
        then
            invalidArg "action" "Matching upward recovery support required"

        let start = MotionJson.numbers 14 (input.GetProperty "start")
        let goal = SurfaceRecovery.target model start token
        let timed = BasicPlanner.tableReadyTiming model [ start; goal ] 10. token
        SurfaceRecovery.checkPath model timed.Positions token

        let table =
            MotionJson.optional "workspace" action |> Option.map MotionGeometry.table
        // This specialized route is certified above its initial envelope separately.
        // Retain every ordinary body, joint, cross-arm and measured-table check.
        let bounds =
            MotionGeometry.checkPath { model with MinimumTipHeight = None } timed.Positions None None table token

        if bounds.Left > 0.98 || bounds.Right > 0.98 || bounds.Rear > 0.88 then
            invalidOp "Recovery exceeds the preparation corridor"

        let threshold = MotionJson.number (context.GetProperty "default_contact_threshold")

        if threshold <= 0. then
            invalidOp "Positive SDK contact threshold required"

        let limits =
            { Forward = bounds.Forward + 0.000001
              Side = 0.98
              Rear = 0.88
              Floor = 0. }

        let samples = List.toArray timed.Positions

        let preview =
            MotionResult.objectOf
                [ "carry_policy", MotionResult.value "forward_fold_v1"
                  "surface_recovery_policy", MotionResult.value SurfaceRecovery.policy
                  "profile", MotionResult.value "surface_recovery"
                  "model_id", MotionResult.value model.Id
                  "start", MotionResult.value start
                  "target", MotionResult.value goal
                  "duration", MotionResult.value timed.Duration
                  "stages", MotionResult.value timed.Stages
                  "bounds", MotionResult.value bounds
                  "limits", MotionResult.value limits
                  "links",
                  MotionResult.value
                      [ for i in 0..32 ->
                            MotionGeometry.links
                                model
                                samples[int (System.Math.Round(float i * float (samples.Length - 1) / 32.))] ]
                  "preparation_binding", MotionResult.raw (action.GetProperty "preparation_binding") ]

        if table.IsSome then
            preview["workspace"] <- MotionResult.raw (action.GetProperty "workspace")

        MotionResult.create
            model
            request
            timed.Positions
            []
            [ "surface_recovery_policy", MotionResult.value SurfaceRecovery.policy
              "carry_policy", MotionResult.value "forward_fold_v1"
              "preparation_profile", MotionResult.value "surface_recovery"
              "preparation_binding", MotionResult.raw (action.GetProperty "preparation_binding")
              "preparation_preview", preview
              "request_id", MotionResult.raw (action.GetProperty "request_id")
              "rest_contact_threshold", MotionResult.value threshold ]
