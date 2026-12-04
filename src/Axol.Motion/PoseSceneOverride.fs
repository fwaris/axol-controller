namespace Axol.Motion

open System.Text.Json

/// Explicit Set pose exception for estimated surroundings; never task authority.
module PoseSceneOverride =
    let policy = "set_pose_scene_override_v3"

    let enabled (action: JsonElement) : bool =
        match MotionJson.optional "pose_scene_override_policy" action with
        | None -> false
        | Some value ->
            let direct =
                MotionJson.optional "operator_direct" action
                |> Option.exists (fun v -> v.ValueKind = JsonValueKind.True)

            let destination = MotionJson.text (action.GetProperty "kind") |> DefaultPose.parse

            let conflicting =
                [ "minimum_tip_height"
                  "workspace"
                  "pose_depth_grid"
                  "pose_retraction_policy"
                  "raised_ready_policy" ]
                |> List.exists (fun name -> (MotionJson.optional name action).IsSome)

            if
                MotionJson.text value <> policy
                || not direct
                || destination.IsNone
                || conflicting
                || ((MotionJson.optional "table_ready_goal_height" action).IsSome
                    && destination <> Some TableReadySplayed
                    && destination <> Some TableReady)
            then
                invalidOp "Scene override requires an explicit default pose with no estimated-scene constraints"

            true
