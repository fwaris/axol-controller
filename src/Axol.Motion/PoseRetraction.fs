namespace Axol.Motion

open System
open System.Text.Json
open System.Threading

/// A stopped upward entry followed by an ordinary, strictly guarded pose route.
/// Metadata may only be used for the exact Table ready destination.
module PoseRetraction =
    let checkPath (model: MotionModel) (action: JsonElement) (metadata: JsonElement) (path: float list list) token =
        let destination = MotionJson.text (action.GetProperty "kind") |> DefaultPose.parse

        if
            not (destination |> Option.exists DefaultPose.isTable)
            || MotionJson.text (action.GetProperty "pose_retraction_policy")
               <> SurfaceRecovery.retractionPolicy
            || MotionJson.text (metadata.GetProperty "policy")
               <> SurfaceRecovery.retractionPolicy
            || metadata.GetProperty("version").GetInt32() <> 1
        then
            invalidArg "action" "Matching lift-first Table ready support required"

        let count = metadata.GetProperty("prefix_samples").GetInt32()

        if count < 2 || count >= path.Length || count > 1201 then
            invalidArg "metadata" "Invalid lift-first prefix"

        let duration = float (count - 1) / 120.

        if abs (MotionJson.number (metadata.GetProperty "prefix_duration") - duration) > 1e-9 then
            invalidArg "metadata" "Lift-first timing mismatch"

        SurfaceRecovery.checkPathFor TableRetraction model (List.take count path) token
        SurfaceClearance.checkPath model (List.skip (count - 1) path) token

        if
            List.map2
                (fun a b -> abs (a - b))
                (List.last path)
                (DefaultPose.targetForAction model action destination.Value)
            |> List.exists (fun d -> d > 1e-10)
        then
            invalidOp "Lift-first retraction must finish at the calibrated Table ready pose"
