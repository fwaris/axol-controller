namespace Axol.Controller

open System
open System.Diagnostics
open System.Text.Json
open Axol.Client

module PreparationState =
    let private now () = Stopwatch.GetTimestamp()

    let private set (preparation: Axol.Client.PreparationState) (model: Model) =
        { model with
            PosePanel =
                { model.PosePanel with
                    PreparationPlanId =
                        preparation.Plan
                        |> Option.orElse model.Workspace.Preparation.Plan
                        |> Option.map _.Id
                        |> Option.orElse model.PosePanel.PreparationPlanId }
            Workspace =
                { model.Workspace with
                    Preparation = preparation
                    Notice = preparation.Notice } }

    let private notice text (model: Model) =
        set
            { model.Workspace.Preparation with
                Failure = Some text
                Notice = text }
            model,
        []

    let private command kind payload =
        let fields =
            (JsonSerializer.SerializeToElement payload).EnumerateObject()
            |> Seq.map (fun property -> property.Name, property.Value)
            |> Map.ofSeq
            |> Map.add
                "carry_policy"
                (JsonSerializer.SerializeToElement(Axol.Motion.CarryPolicy.identifier Axol.Motion.ForwardFoldV1))

        SendTaskCommand(Guid.Empty, "task_preparation_" + kind, JsonSerializer.Serialize fields)

    let private change stage text (model: Model) =
        { model.Workspace.Preparation with
            Stage = stage
            Notice = text
            ChangedAt = now ()
            Failure = None
            EnvelopeClear = false }

    let private ready (model: Model) =
        model.Session.Stage = Ready
        && model.ClearWorkspace
        && model.Workspace.Run.IsNone
        && (model.Arms.Telemetry
            |> Option.exists (fun arm ->
                arm.Enabled
                && arm.Fault.IsNone
                && JointControl.canPlan arm
                && Stopwatch.GetElapsedTime(arm.CapturedAt).TotalMilliseconds < 500.))

    let private clearTable (model: Model) =
        { model with
            Policy =
                { model.Policy with
                    TableHeight = PolicyTrial.tableHeightOrDefault model.Policy.TableHeight
                    TableFootprint = "" } }

    let update message (model: Model) : Model * WorkspaceEffect list =
        let prep = model.Workspace.Preparation

        let sending stage text kind payload =
            set (change stage text model) model, [ command kind payload ]

        match message with
        | CheckPreparationSupport when model.Session.Stage = Ready ->
            match model.Arms.Telemetry with
            | Some arm ->
                let next =
                    { prep with
                        Support = SupportChecking(arm.Generation, now ())
                        Failure = None
                        Generation = Some arm.Generation }

                { model with
                    Workspace =
                        { model.Workspace with
                            Preparation = next } },
                [ command "capabilities" {| |} ]
            | None -> model, []
        | ConfirmPreparationEnvelope(id, value) ->
            set
                { prep with
                    EnvelopeClear =
                        value
                        && prep.Stage = ReviewingPreparation
                        && (prep.Plan |> Option.exists (fun plan -> plan.Id = id)) }
                model,
            []
        | ConfirmParkedGeometry value ->
            match value, prep.Stage, PolicyTrial.workspace model.Policy with
            | true, ConfirmPreparationGeometry(generation, epoch), Ok table ->
                let id = Guid.NewGuid()

                set
                    { prep with
                        GeometryConfirmed = false
                        GeometryId = Some id
                        ConfirmedTable = Some table
                        Notice = "Confirming the new parked-frame table geometry…" }
                    model,
                [ command
                      "confirm_geometry"
                      {| confirmed = true
                         geometry_id = string id
                         base_generation = string generation
                         base_epoch = (model.Runtime.Robot |> Option.map _.Epoch |> Option.defaultValue epoch)
                         workspace =
                          {| height = table.Height
                             near = table.Near
                             far = table.Far
                             right = table.Right
                             left = table.Left |} |} ]
            | false, _, _ ->
                set
                    { prep with
                        Stage =
                            (prep.ParkedFrame
                             |> Option.map ConfirmPreparationGeometry
                             |> Option.defaultValue prep.Stage)
                        GeometryConfirmed = false
                        GeometryId = None
                        ConfirmedTable = None }
                    model,
                [ command "forget_geometry" {| |} ]
            | _, _, Error error -> notice error model
            | _ -> notice "Park the base before confirming table geometry." model
        | ConfirmDefaultLocation location ->
            match model.Runtime.Robot with
            | Some robot when
                (model.Arms.Telemetry
                 |> Option.exists (fun arm -> List.contains arm.Phase [ ReadOnlyArms; HoldingArms; ReadyArmPlan ]))
                && not robot.Armed
                && (not robot.Enabled || robot.Parked)
                && robot.Fault.IsNone
                ->
                let table =
                    if location = DefaultAtTable then
                        PolicyTrial.workspace model.Policy |> Result.map Some
                    else
                        Ok None

                match table with
                | Error error -> notice error model
                | Ok value ->
                    let discard =
                        prep.Plan
                        |> Option.exists (fun plan ->
                            match plan.Kind with
                            | MoveToDefault _ -> true
                            | _ -> false)

                    set
                        { prep with
                            Plan = if discard then None else prep.Plan
                            Stage = if discard then PreparationIdle else prep.Stage
                            EnvelopeClear = false
                            DefaultContext =
                                Some
                                    { BaseGeneration = robot.Generation
                                      BaseEpoch = robot.Epoch
                                      Table = value }
                            Notice = "Default-pose workspace confirmed in the current stationary robot frame." }
                        model,
                    (if discard then [ command "cancel" {| |} ] else [])
            | _ -> notice "Stop and park the base before confirming the default-pose workspace." model
        | PlanDefaultPose target ->
            let model =
                { model with
                    Workspace =
                        { model.Workspace with
                            Page = model.Workspace.Page } }

            match prep.DefaultContext, model.Runtime.Robot with
            | Some scene, Some robot when
                ready model
                && prep.DefaultsSupported
                && List.contains model.Policy.Stage [ PolicyDisconnected; PolicyIdle ]
                && scene.BaseGeneration = robot.Generation
                && scene.BaseEpoch = robot.Epoch
                && (scene.Table.IsNone || PolicyTrial.workspace model.Policy = Ok scene.Table.Value)
                ->
                let id = Guid.NewGuid()

                let fields =
                    (JsonSerializer.SerializeToElement
                        {| request_id = string id
                           profile = Axol.Motion.DefaultPose.profile target
                           default_pose_policy = Axol.Motion.DefaultPose.policy
                           location = (if scene.Table.IsSome then "at_table" else "away_from_table")
                           scene_confirmed = true
                           base_generation = string scene.BaseGeneration
                           base_epoch = scene.BaseEpoch |})
                        .EnumerateObject()
                    |> Seq.map (fun p -> p.Name, p.Value)
                    |> Map.ofSeq

                let fields =
                    match scene.Table with
                    | None -> fields
                    | Some table ->
                        fields
                        |> Map.add
                            "workspace"
                            (JsonSerializer.SerializeToElement
                                {| height = table.Height
                                   near = table.Near
                                   far = table.Far
                                   left = table.Left
                                   right = table.Right |})

                set
                    { change
                          (PlanningPreparation(MoveToDefault target))
                          ("Planning compact route to " + Axol.Motion.DefaultPose.name target + "…")
                          model with
                        RequestId = Some id
                        Generation = model.Arms.Telemetry |> Option.map _.Generation
                        Plan = None
                        HasCarry = false
                        GeometryConfirmed = false
                        ConfirmedTable = None
                        GeometryId = None
                        ParkedFrame = None }
                    model,
                [ CancelTaskRequests; command "plan_default" fields ]
            | _ ->
                notice
                    "Check default-pose support, enable stationary arms, and confirm the current workspace before planning."
                    model
        | PlanCompactRaise when ready model && prep.Supported = Some true ->
            let id = Guid.NewGuid()
            let generation = model.Arms.Telemetry |> Option.map _.Generation

            set
                { change (PlanningPreparation RaiseToCarry) "Planning front carry from fresh measured joints…" model with
                    RequestId = Some id
                    Generation = generation
                    Plan = None
                    GeometryConfirmed = false
                    HasCarry = false }
                model,
            [ CancelTaskRequests; command "plan_raise" {| request_id = string id |} ]
        | StartPreparationPlan ->
            match prep.Stage, prep.Plan, model.Arms.Telemetry with
            | ReviewingPreparation, Some plan, Some arm when
                prep.EnvelopeClear
                && ready model
                && arm.Epoch = plan.Epoch
                && arm.ModelId = plan.ModelId
                && (arm.Plan |> Option.exists (fun p -> p.Id = plan.Id))
                ->
                sending
                    (ExecutingPreparation plan.Kind)
                    "Executing the reviewed route; keep this window focused."
                    "start"
                    {| plan_id = string plan.Id
                       digest = plan.Digest
                       scene_clear = true |}
            | _ -> notice "Review this exact route and confirm its displayed envelope is clear before Start." model
        | EnterPositioningHold when ready model && prep.HasCarry ->
            sending EnteringPositioning "Verifying stationary carry hold before positioning…" "enter_positioning" {| |}
        | PreparePositioningWheels ->
            match prep.Stage with
            | PositioningHold binding -> model, [ PreparePositioningBase binding ]
            | _ -> notice "Enter positioning hold before preparing wheels." model
        | ArmPositioningWheels ->
            match prep.Stage with
            | PositioningHold binding -> model, [ ArmPositioningBase binding ]
            | _ -> notice "Enter positioning hold before arming its wheels." model
        | StopAndParkPositioning ->
            match prep.Stage with
            | PositioningHold binding
            | ParkingPositioning binding ->
                set (change (ParkingPositioning binding) "Stopping; waiting for acknowledged parking…" model) model,
                [ ParkPositioningBase ]
            | _ -> notice "Positioning is not active." model
        | PositioningParked result ->
            match prep.Stage, result with
            | ParkingPositioning _, Ok robot ->
                model,
                [ command
                      "exit_positioning"
                      {| base_generation = string robot.Generation
                         base_epoch = robot.Epoch |} ]
            | ParkingPositioning _, Error error -> notice error model
            | _ -> model, []
        | PlanTrainingUnfold ->
            match prep.Stage, PolicyTrial.workspace model.Policy with
            | ConfirmPreparationGeometry(generation, epoch), Ok table when
                prep.GeometryConfirmed
                && prep.GeometryId.IsSome
                && prep.ConfirmedTable = Some table
                && ready model
                ->
                let id = Guid.NewGuid()

                set
                    { change
                          (PlanningPreparation UnfoldToReady)
                          "Planning a fresh table-aware route to the recorded operating pose…"
                          model with
                        RequestId = Some id
                        Plan = None }
                    model,
                [ command
                      "plan_unfold"
                      {| request_id = string id
                         base_generation = string generation
                         base_epoch = (model.Runtime.Robot |> Option.map _.Epoch |> Option.defaultValue epoch)
                         geometry_id = string prep.GeometryId.Value
                         workspace =
                          {| height = table.Height
                             near = table.Near
                             far = table.Far
                             right = table.Right
                             left = table.Left |} |} ]
            | _, Error error -> notice error model
            | _ ->
                notice
                    "Stop and park, enter fresh table geometry in Setup, then confirm it before planning unfold."
                    model
        | CancelPreparation ->
            set
                { change PreparationIdle "Preparation cancelled; arm hold retained." model with
                    Plan = None
                    RequestId = None
                    HasCarry = false
                    GeometryConfirmed = false
                    GeometryId = None
                    ConfirmedTable = None
                    ParkedFrame = None }
                model,
            [ StopPositioningBase; command "cancel" {| |} ]
        | PreparationTransportFinished(Error error) -> notice error model
        | PreparationTransportFinished(Ok()) -> model, []
        | _ -> notice "Connect with a supported adapter and enable stationary arms before preparation." model

    let feedback raw (model: Model) : Model * WorkspaceEffect list =
        match Preparation.decode raw, model.Arms.Telemetry with
        | Ok reply, Some arm ->
            let prep = model.Workspace.Preparation
            let current = prep.Generation.IsNone || prep.Generation = Some arm.Generation

            if not current then
                model, []
            else
                let plan =
                    reply.Plan
                    |> Option.filter (fun value ->
                        value.ModelId = arm.ModelId
                        && value.Epoch = arm.Epoch
                        && prep.RequestId = Some value.RequestId
                        && (arm.Plan |> Option.exists (fun p -> p.Id = value.Id)))

                let cachedReview =
                    prep.Plan
                    |> Option.exists (fun value ->
                        value.ModelId = arm.ModelId
                        && value.Epoch = arm.Epoch
                        && (arm.Plan |> Option.exists (fun current -> current.Id = value.Id)))

                let validBinding =
                    reply.Binding
                    |> Option.filter (fun b ->
                        b.ArmGeneration = arm.Generation
                        && b.ArmEpoch = arm.Epoch
                        && b.ModelId = arm.ModelId
                        && arm.Phase = PositioningHoldingArms)

                let stage =
                    if not reply.Supported then
                        PreparationUnsupported
                    else
                        match reply.Stage with
                        | "idle" -> PreparationIdle
                        | "planning_raise" -> PlanningPreparation RaiseToCarry
                        | "planning_unfold" -> PlanningPreparation UnfoldToReady
                        | "planning_default" ->
                            match prep.Stage with
                            | PlanningPreparation(MoveToDefault _) -> prep.Stage
                            | _ -> PreparationInterrupted
                        | "review_raise"
                        | "review_unfold"
                        | "review_default" when plan.IsSome || cachedReview -> ReviewingPreparation
                        | "raising" -> ExecutingPreparation RaiseToCarry
                        | "unfolding" -> ExecutingPreparation UnfoldToReady
                        | "moving_default" ->
                            prep.Plan
                            |> Option.map (fun plan -> ExecutingPreparation plan.Kind)
                            |> Option.defaultValue PreparationInterrupted
                        | "default_reached" ->
                            match prep.Plan |> Option.map _.Kind with
                            | Some(MoveToDefault pose) -> DefaultPoseReached pose
                            | _ -> PreparationInterrupted
                        | "carry" -> CarryReady
                        | "positioning" when validBinding.IsSome ->
                            match prep.Stage with
                            | ParkingPositioning _ -> prep.Stage
                            | _ -> PositioningHold validBinding.Value
                        | "parked" ->
                            match model.Runtime.Robot with
                            | Some robot when not robot.Armed && (not robot.Enabled || robot.Parked) ->
                                ConfirmPreparationGeometry(robot.Generation, robot.Epoch)
                            | _ -> PreparationInterrupted
                        | "complete" -> PreparationComplete
                        | _ -> PreparationInterrupted

                let checking =
                    match prep.Support with
                    | SupportChecking(generation, _) -> generation = arm.Generation
                    | _ -> false

                if checking && reply.Plan.IsNone && (reply.Stage = "idle" || stage = prep.Stage) then
                    let support =
                        if reply.Supported then
                            SupportAvailable
                        else
                            SupportUnavailable "Update the robot adapter and reconnect."

                    let next =
                        { prep with
                            Support = support
                            Supported = Some reply.Supported
                            DefaultsSupported = reply.DefaultsSupported }

                    { model with
                        Workspace =
                            { model.Workspace with
                                Preparation = next } },
                    []
                elif reply.Plan.IsSome && plan.IsNone then
                    model, [] // Late/replaced plans never become reviewable.
                else
                    let geometryCurrent =
                        reply.GeometryId.IsSome
                        && reply.GeometryId = prep.GeometryId
                        && (prep.ConfirmedTable
                            |> Option.exists (fun table -> PolicyTrial.workspace model.Policy = Ok table))

                    let next =
                        { prep with
                            Support =
                                if reply.Supported then
                                    SupportAvailable
                                else
                                    SupportUnavailable "Update the robot adapter and reconnect."
                            Stage = stage
                            Supported = Some reply.Supported
                            DefaultsSupported = reply.DefaultsSupported
                            Generation = Some arm.Generation
                            HasCarry = reply.Supported && reply.HasCarry
                            GeometryConfirmed = geometryCurrent
                            GeometryId = (if geometryCurrent then prep.GeometryId else None)
                            ConfirmedTable = (if geometryCurrent then prep.ConfirmedTable else None)
                            ParkedFrame =
                                (match stage with
                                 | ConfirmPreparationGeometry(g, e) -> Some(g, e)
                                 | PositioningHold _
                                 | PreparationIdle -> None
                                 | _ -> prep.ParkedFrame)
                            Plan =
                                (if plan.IsSome then
                                     plan
                                 else if stage = PreparationInterrupted || stage = PreparationIdle then
                                     None
                                 else
                                     prep.Plan)
                            Failure = None
                            Notice = reply.Notice
                            ChangedAt = now ()
                            EnvelopeClear = false }

                    let model = set next model

                    let model =
                        match stage with
                        | PositioningHold _ when prep.Stage <> stage -> clearTable model
                        | ConfirmPreparationGeometry _ when prep.Stage <> stage -> clearTable model
                        | _ -> model

                    let model =
                        match plan with
                        | Some value ->
                            let visualization =
                                { Generation = arm.Generation
                                  ModelId = value.ModelId
                                  Duration = value.Duration
                                  Links = value.Links
                                  GrippersMeasured = false
                                  SurfaceAudit = None
                                  IllustratedPose = None
                                  Depth = None
                                  CorrectedLinks = [] }

                            { model with
                                Workspace =
                                    { model.Workspace with
                                        Visualization = VisualizationReady visualization
                                        Preview = None
                                        ActionChunk = None
                                        PreviewPosition = 0.
                                        PreviewPlaying = false
                                        PreviewCompleted = false
                                        ShowVisualization = true
                                        ShowSimulation = true } }
                        | _ -> model

                    model,
                    (match stage with
                     | PositioningHold _
                     | ConfirmPreparationGeometry _ -> [ SaveTaskWorkspace ]
                     | _ -> [])
        | Error error, _ -> notice error model
        | _ -> model, []

    let synchronize (model: Model) : Model * WorkspaceEffect list =
        let prep = model.Workspace.Preparation

        let sceneChanged =
            prep.DefaultContext
            |> Option.exists (fun scene ->
                (model.Runtime.Robot
                 |> Option.forall (fun robot ->
                     robot.Generation <> scene.BaseGeneration || robot.Epoch <> scene.BaseEpoch))
                || (scene.Table
                    |> Option.exists (fun table -> PolicyTrial.workspace model.Policy <> Ok table)))

        match prep.Stage, model.Arms.Telemetry with
        | _, _ when sceneChanged ->
            let defaultActive =
                prep.Plan
                |> Option.exists (fun plan ->
                    match plan.Kind with
                    | MoveToDefault _ -> true
                    | _ -> false)

            let planning =
                match prep.Stage with
                | PlanningPreparation(MoveToDefault _) -> true
                | _ -> false

            set
                { prep with
                    DefaultContext = None
                    Plan = if defaultActive then None else prep.Plan
                    Stage =
                        if defaultActive || planning then
                            PreparationInterrupted
                        else
                            prep.Stage
                    EnvelopeClear = false
                    Notice = "Default-pose workspace changed; confirm it again and plan from fresh joints." }
                model,
            (if defaultActive || planning then
                 [ command "cancel" {| |} ]
             else
                 [])
        | _, _ when
            prep.ConfirmedTable.IsSome
            && PolicyTrial.workspace model.Policy <> Ok prep.ConfirmedTable.Value
            ->
            let stage =
                prep.ParkedFrame
                |> Option.map ConfirmPreparationGeometry
                |> Option.defaultValue PreparationInterrupted

            set
                { prep with
                    Stage = stage
                    Plan = None
                    EnvelopeClear = false
                    GeometryConfirmed = false
                    GeometryId = None
                    ConfirmedTable = None
                    Notice = "Table geometry changed; confirm it again before planning." }
                model,
            [ command "forget_geometry" {| |} ]
        | PreparationComplete, Some arm when
            model.Workspace.Run.IsNone
            && (prep.Plan
                |> Option.exists (fun plan ->
                    List.map2
                        (fun actual target -> abs (actual - target))
                        (ArmPose.values arm.Measured)
                        (ArmPose.values plan.Target)
                    |> List.max > Math.PI / 90.))
            ->
            set
                { prep with
                    Stage = PreparationInterrupted
                    EnvelopeClear = false
                    Notice = "The verified ready pose changed. Prepare again before task Start." }
                model,
            []
        | CheckingPreparation, _ when Stopwatch.GetElapsedTime(prep.ChangedAt).TotalSeconds > 8. ->
            set
                { prep with
                    Stage = PreparationUnsupported
                    Supported = Some false
                    Notice = "This adapter did not negotiate preparation support. Reconnect with matching versions." }
                model,
            []
        | (PositioningHold _ | ParkingPositioning _), Some arm when
            arm.Phase <> PositioningHoldingArms || arm.Fault.IsSome
            ->
            set
                { prep with
                    Stage = PreparationInterrupted
                    EnvelopeClear = false
                    Notice = "Positioning stopped: " + arm.Reason }
                model,
            [ StopPositioningBase ]
        | _, None when
            Preparation.blocksTasks prep
            && prep.Stage <> CheckingPreparation
            && prep.Stage <> PreparationUnsupported
            && prep.Stage <> PreparationInterrupted
            ->
            set
                { prep with
                    Stage = PreparationInterrupted
                    Plan = None
                    Generation = None
                    HasCarry = false
                    EnvelopeClear = false
                    Notice = "Preparation interrupted by disconnect; motion never resumes automatically." }
                model,
            [ StopPositioningBase ]
        | ReviewingPreparation, Some arm when
            prep.Plan
            |> Option.exists (fun p ->
                p.ModelId <> arm.ModelId
                || p.Epoch <> arm.Epoch
                || prep.Generation <> Some arm.Generation)
            ->
            set
                { prep with
                    Stage = PreparationInterrupted
                    Plan = None
                    EnvelopeClear = false
                    Notice = "Preparation plan expired; plan again from measured joints." }
                model,
            [ StopPositioningBase ]
        | _, Some arm when prep.Generation.IsSome && prep.Generation <> Some arm.Generation ->
            set
                { Preparation.empty with
                    Notice = "New robot session; prepare again." }
                model,
            [ StopPositioningBase ]
        | _ -> model, []

    let synchronizeSupport (model: Model) : Model * WorkspaceEffect list =
        let prep = model.Workspace.Preparation

        match model.Session.Stage, model.Arms.Telemetry, prep.Support with
        | Ready, Some arm, SupportUnchecked when
            model.Workspace.RobotReady
            && Stopwatch.GetElapsedTime(arm.CapturedAt).TotalMilliseconds < 500.
            ->
            update CheckPreparationSupport model
        | Ready, Some arm, SupportChecking(generation, started) when
            generation = arm.Generation
            && Stopwatch.GetElapsedTime(started).TotalSeconds > 8.
            ->
            let next =
                { prep with
                    Support = SupportUnavailable "Support check timed out. Retry when connected." }

            { model with
                Workspace =
                    { model.Workspace with
                        Preparation = next } },
            []
        | _ -> model, []
