namespace Axol.Motion

open System
open System.Text.Json
open System.Threading

/// Inspection only. No returned plan, token, or digest can authorize execution.
module SurfacePreview =
    let create (model: MotionModel) (input: JsonElement) (token: CancellationToken) =
        let basic = BasicPlanner.visualization model input

        match SurfaceClearance.minimum model with
        | None -> basic
        | Some floor ->
            let action = input.GetProperty "action"

            let rows =
                action.GetProperty("actions").EnumerateArray()
                |> Seq.map (MotionJson.numbers 16)
                |> Seq.toList

            let start = MotionJson.numbers 16 (action.GetProperty "state")

            let heights =
                (start :: rows)
                |> List.mapi (fun index row ->
                    let part, height =
                        SurfaceClearance.lowest model (MotionModel.frames model (TaskPlanner.arms row))

                    {| step = index - 1
                       part = part
                       height = height |})

            let first = heights |> List.tryFind (fun value -> value.height < floor)
            let lowest = heights |> List.minBy _.height

            let route, status =
                try
                    SurfaceClearance.checkPose model (TaskPlanner.arms start)
                    // These empty identities exist only inside a numerical calculation.
                    // They are never transmitted or installed as movement authority.
                    let numerical =
                        [ for property in action.EnumerateObject() do
                              if
                                  property.Name <> "kind"
                                  && property.Name <> "surface_retarget_policy"
                                  && property.Name <> "table_mode"
                              then
                                  yield property.Name, MotionResult.raw property.Value ]
                        @ [ "kind", MotionResult.value "task_policy"
                            "surface_retarget_policy", MotionResult.value TaskSurfaceRetarget.policy
                            "operator_direct", MotionResult.value true
                            "operator_token", MotionResult.value (string Guid.Empty)
                            "run_id", MotionResult.value (string Guid.Empty)
                            "observation_id", MotionResult.value (string Guid.Empty)
                            "task_execution_policy", MotionResult.value "bounded_prefix_v1"
                            "joint_target_policy", MotionResult.value "range_margin_10pct_v1"
                            "table_mode",
                            MotionResult.value (
                                MotionJson.optional "table_mode" action
                                |> Option.map MotionJson.text
                                |> Option.defaultValue "model_led"
                            )
                            "latency_budget", MotionResult.value 1.
                            "continuity_version", MotionResult.value 1
                            "observation_budget",
                            MotionResult.value
                                {| version = 1
                                   age_seconds = 0.
                                   force_prefix = false |} ]
                        |> MotionResult.objectOf
                        |> MotionResult.element

                    let request =
                        MotionResult.objectOf
                            [ "start", MotionResult.value (TaskPlanner.arms start)
                              "action", MotionResult.raw numerical ]
                        |> MotionResult.element

                    let planned = TaskPlanner.plan model (request.GetRawText()) request token

                    Some(planned.GetProperty "links"),
                    "Height-checked elbows-up route shown in blue; raw prediction retains its original timing. Start plans again from fresh measurements."
                with
                | :? OperationCanceledException -> reraise ()
                | error -> None, ("No corrected route: " + MotionGeometry.errorText error)

            [ for property in basic.EnumerateObject() -> property.Name, MotionResult.raw property.Value ]
            @ [ "surface_audit",
                MotionResult.value
                    {| first_step = first |> Option.map _.step
                       part = first |> Option.map _.part |> Option.defaultValue lowest.part
                       height = first |> Option.map _.height |> Option.defaultValue lowest.height
                       minimum = floor
                       table_height = model.MinimumTipHeight.Value
                       margin = SurfacePolicy.Margin
                       status = status
                       samples = heights |} ]
            @ (route
               |> Option.map (fun value -> [ "corrected_links", MotionResult.raw value ])
               |> Option.defaultValue [])
            |> MotionResult.objectOf
            |> MotionResult.element
