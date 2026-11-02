namespace Axol.Controller.Tests

open System
open System.Diagnostics
open System.IO
open System.Text.Json
open Axol.Client
open Axol.Controller
open Xunit
open Avalonia
open Avalonia.Controls
open Avalonia.FuncUI.Types
open Avalonia.Headless
open Avalonia.Threading
open Avalonia.VisualTree

module TaskFixtures =
    let card mode : TaskCard =
        { Id = Guid.NewGuid()
          Instruction = "Move the empty cup onto the marked target using the left gripper."
          DoneWhen = "The cup is upright on the marked target and the gripper has released it."
          LimitSeconds = 120
          Mode = mode
          Status = PendingTask
          Evidence = "" }

    let ready mode =
        let model =
            ControllerState.init ConnectionSettings.defaults (LoginSecrets("", "")) true None

        let pose =
            ArmPose.ofValues [ -0.2; -0.4; 0.; 0.7; 0.; -0.3; 0.; 0.2; 0.4; 0.; -0.7; 0.; 0.3; 0. ]

        let arms: ArmTelemetry =
            { Generation = Guid.NewGuid()
              Epoch = 4L
              Phase = HoldingArms
              Enabled = true
              ModeActive = true
              Measured = pose
              Target = pose
              CapturedAt = Stopwatch.GetTimestamp()
              ModelId = String.replicate 64 "a"
              Simulation = true
              Plan = None
              Fault = None
              Reason = "Holding"
              MaxErrorRadians = 0. }

        { model with
            Session = Connected None
            ClearWorkspace = true
            Runtime =
                { RuntimeSnapshot.offline with
                    Connection = ConnectionState.Connected
                    Robot =
                        Some
                            { Generation = Guid.NewGuid()
                              Epoch = 1L
                              Armed = false
                              Enabled = true
                              Requested = JellyMotion.zero
                              Parked = true
                              Fault = None
                              Simulation = true
                              Reason = "Stationary" } }
            Arms = ArmsConnected arms
            Policy =
                { PolicyTrial.empty with
                    Stage = PolicyIdle
                    TableHeight = "0.7"
                    TableFootprint = "1.2 1.8 -0.5 0.5" }
            Workspace =
                { TaskWorkspace.empty with
                    Cards = [ card mode ]
                    RobotReady = true
                    MotionReady = ServiceReady
                    VerifierReady = ServiceReady } }

    let started mode =
        TaskState.update StartTaskFlow (ready mode) |> fst

    let preview: MotionPreview =
        let links =
            [ for side in [ 1.; -1. ] do
                  for i in 0..8 do
                      yield [ float i * 0.035; side * (0.17 + float i * 0.012); 0.9 - float i * 0.055 ] ]

        { Id = Guid.NewGuid()
          Digest = String.replicate 64 "b"
          ModelId = String.replicate 64 "a"
          Duration = 4.
          Rate = 10.
          Joints = List.replicate 41 (List.replicate 16 0.)
          Links =
            [ for frame in 0..40 ->
                  links
                  |> List.mapi (fun i p ->
                      if i < 9 then
                          [ p[0] + float frame * 0.001; p[1]; p[2] ]
                      else
                          p) ]
          TableMode = MeasuredTable
          Workspace =
            Some
                { Height = 0.4
                  Near = 0.3
                  Far = 0.8
                  Right = -0.5
                  Left = 0.5 } }

module TaskTests =
    [<Fact>]
    let connectionSetupFailuresOpenTheSetupPageWithoutStartingHardware () =
        let observe message before =
            let model, controllerEffects = ControllerState.update message before
            let updated, taskEffects = TaskState.observeLegacy message before model
            Assert.Empty controllerEffects
            Assert.Empty taskEffects
            Assert.Equal(SetupPage, updated.Workspace.Page)
            Assert.Equal(Offline, updated.Session.Stage)
            Assert.False updated.Arms.ModeActive
            updated

        for username, password, expected in [ "", "", "user ID"; "user", "", "SSH password" ] do
            let initial =
                ControllerState.init
                    { ConnectionSettings.defaults with
                        Username = username }
                    (LoginSecrets(password, ""))
                    false
                    None

            let tasks =
                { initial with
                    Workspace =
                        { initial.Workspace with
                            Page = TasksPage } }

            let rejected = observe Connect tasks
            Assert.Contains(expected, rejected.Error.Value)

        let starting =
            { ControllerState.init ConnectionSettings.defaults (LoginSecrets("", "")) false None with
                Session = Connecting "Signing in"
                Workspace =
                    { TaskWorkspace.empty with
                        Page = TasksPage } }

        let saveFailure =
            observe (ConnectRequestFinished(RealRobot, Error "Cannot save login")) starting

        Assert.Equal(Some "Cannot save login", saveFailure.Session.Error)

        let challenge =
            { Host = "axol"
              Fingerprint = "SHA256:verify-this-key"
              Changed = false }

        let rejected =
            observe
                (SessionChanged(
                    Disconnected(
                        SessionSnapshot.feedback
                            "Verify the SSH fingerprint"
                            (Some "SSH host approval required")
                            (Some challenge)
                    )
                ))
                starting

        Assert.Equal(Some challenge, rejected.Session.HostKey)
        Assert.Equal("", rejected.Settings.HostKey)

    [<Fact>]
    let idleConnectionShowsProgressWithoutClaimingAnUnconfirmedHold () =
        let initial =
            ControllerState.init ConnectionSettings.defaults (LoginSecrets("", "")) false None

        let observe message before =
            let model, _ = ControllerState.update message before
            TaskState.observeLegacy message before model |> fst

        let opening = observe (SessionChanged(Connecting "Signing in to Axol…")) initial
        Assert.Equal(WorkspaceIdle, opening.Workspace.Status)
        Assert.Equal("Signing in to Axol…", opening.Workspace.Notice)
        let connected = observe (SessionChanged(Connected None)) opening
        Assert.Equal(WorkspaceIdle, connected.Workspace.Status)
        Assert.StartsWith("Connected.", connected.Workspace.Notice)

        let frozen, _ = TaskState.update FreezeRobot initial
        let unconfirmed = observe (SessionChanged(Connected None)) frozen
        Assert.Equal(HoldUnconfirmed, unconfirmed.Workspace.Status)

    [<Fact>]
    let sendingTasksNeverGrantsMovementOrChangesAuthorizedFlow () =
        let initial = TaskFixtures.ready ContinuousTask
        let started, effects = TaskState.update StartTaskFlow initial

        Assert.Contains(
            effects,
            function
            | SendTaskCommand(_, "task_begin", _) -> true
            | _ -> false
        )

        let changed, _ = TaskState.update (TaskDraftChanged "A later task") started
        let queued, effects = TaskState.update AddTask changed
        Assert.Equal(2, queued.Workspace.Cards.Length)
        Assert.Empty queued.Workspace.Run.Value.Remaining

        Assert.DoesNotContain(
            effects,
            function
            | SendTaskCommand _ -> true
            | _ -> false
        )

        Assert.Equal(started.Workspace.Run, queued.Workspace.Run)

    [<Fact>]
    let freezeDiscardsLateInference () =
        let started = TaskFixtures.started ContinuousTask
        let run = started.Workspace.Run.Value
        let observation = Guid.NewGuid()

        let started =
            { started with
                Workspace =
                    { started.Workspace with
                        Run =
                            Some
                                { run with
                                    Pipeline = PredictingTask(observation, "{}", Stopwatch.GetTimestamp()) } } }

        let frozen, effects = TaskState.update FreezeRobot started
        Assert.True(frozen.Workspace.Run.IsNone)
        Assert.Contains(FreezeTaskTransports, effects)

        let late, effects =
            TaskState.update (TaskInferenceReady(run.Id, observation, 1., Ok([], []))) frozen

        Assert.Equal(frozen, late)
        Assert.Empty effects

    [<Fact>]
    let freezeWaitsForNewRobotAcknowledgement () =
        let started = TaskFixtures.started ReviewInference
        let frozen, _ = TaskState.update FreezeRobot started
        let unchanged, _ = TaskState.observeLegacy (ArmsChanged frozen.Arms) frozen frozen
        Assert.Equal(frozen.Workspace.Status, unchanged.Workspace.Status)

        let arms =
            { frozen.Arms.Telemetry.Value with
                Epoch = 5L }

        let acknowledged =
            { frozen with
                Arms = ArmsConnected arms }

        let held, _ =
            TaskState.observeLegacy (ArmsChanged acknowledged.Arms) frozen acknowledged

        Assert.Equal(WorkspaceFrozen, held.Workspace.Status)

    [<Fact>]
    let returnFreezesBeforePlanningAndBindsIdentity () =
        let model = TaskFixtures.ready ContinuousTask
        let arms = model.Arms.Telemetry.Value

        let pose =
            { Id = Guid.NewGuid()
              Name = "Table ready"
              RobotHost = ControllerState.robotIdentity model
              ModelId = arms.ModelId
              Pose = arms.Measured }

        let model =
            { model with
                ArmWorkspace =
                    { model.ArmWorkspace with
                        Poses = [ pose ] }
                Workspace =
                    { model.Workspace with
                        StartPose = Some pose.Id
                        StartPoseSimulation = Some true } }

        Assert.True(TaskState.canReturn model)
        let pending, effects = TaskState.update ReturnToStart model
        Assert.Contains(FreezeTaskTransports, effects)

        Assert.DoesNotContain(
            effects,
            function
            | SendTaskCommand _ -> true
            | _ -> false
        )

        let arms = { arms with Epoch = arms.Epoch + 1L }

        let confirmed =
            { pending with
                Arms = ArmsConnected arms }

        let returning, effects =
            TaskState.observeLegacy (ArmsChanged confirmed.Arms) pending confirmed

        Assert.True(returning.Workspace.Run.Value.Returning)

        let payload =
            effects
            |> List.pick (function
                | SendTaskCommand(_, "task_return", payload) -> Some payload
                | _ -> None)

        use doc = JsonDocument.Parse payload
        Assert.Equal(arms.Epoch, doc.RootElement.GetProperty("source_epoch").GetInt64())
        Assert.Equal(14, doc.RootElement.GetProperty("target").GetArrayLength())

    [<Fact>]
    let returnRejectsMissingOrIncompatibleSavedPose () =
        let model = TaskFixtures.ready ContinuousTask

        let changed =
            { model with
                Workspace =
                    { model.Workspace with
                        StartPose = Some(Guid.NewGuid())
                        StartPoseSimulation = Some false } }

        Assert.False(TaskState.canReturn changed)

    [<Fact>]
    let backgroundAuthorityRequiresActiveContinuousTask () =
        let continuous = TaskFixtures.started ContinuousTask
        let reviewed = TaskFixtures.started ReviewInference
        Assert.True(TaskWorkspace.background continuous.Workspace)
        Assert.False(TaskWorkspace.background reviewed.Workspace)
        let stopped, _ = TaskState.update FreezeRobot continuous
        Assert.False(TaskWorkspace.background stopped.Workspace)

    [<Fact>]
    let completionRequiresFreshStationaryVerification () =
        let model = TaskFixtures.started ContinuousTask
        let run = model.Workspace.Run.Value
        let request = Guid.NewGuid()

        let model =
            { model with
                Workspace =
                    { model.Workspace with
                        Run =
                            Some
                                { run with
                                    Verification = Checking request } } }

        let candidate, effects =
            TaskState.update
                (TaskVerificationReady(
                    run.Id,
                    request,
                    false,
                    1.,
                    Ok
                        { Verdict = CompletionCandidate
                          Evidence = "Cup visible on mark." }
                ))
                model

        Assert.Equal(WaitingForCompletionHold, candidate.Workspace.Run.Value.Verification)
        Assert.Equal(ActiveTask, candidate.Workspace.Cards.Head.Status)

        Assert.Contains(
            effects,
            function
            | SendTaskCommand(_, "task_pause", _) -> true
            | _ -> false
        )

        let paused =
            JsonSerializer.Serialize
                {| kind = "task_paused"
                   run_id = string run.Id
                   reason = "Paused" |}

        let checking, effects = TaskState.update (TaskWireReceived paused) candidate

        let id =
            effects
            |> List.pick (function
                | VerifyTask(_, id, true, _, _, _) -> Some id
                | _ -> None)

        let doneModel, _ =
            TaskState.update
                (TaskVerificationReady(
                    run.Id,
                    id,
                    true,
                    1.,
                    Ok
                        { Verdict = CompletionCandidate
                          Evidence = "Stationary views confirm release." }
                ))
                checking

        Assert.Equal(CompleteTask, doneModel.Workspace.Cards.Head.Status)
        Assert.True(doneModel.Workspace.Run.IsNone)

    [<Theory>]
    [<InlineData("uncertain")>]
    [<InlineData("failed")>]
    let unverifiableCompletionNeverReportsSuccess verdict =
        let model = TaskFixtures.started ContinuousTask
        let run = model.Workspace.Run.Value
        let id = Guid.NewGuid()

        let model =
            { model with
                Workspace =
                    { model.Workspace with
                        Run = Some { run with Verification = Checking id } } }

        let evidence =
            TaskVision.parse ("{\"verdict\":\"" + verdict + "\",\"evidence\":\"Object is occluded.\"}")

        let result, effects =
            TaskState.update (TaskVerificationReady(run.Id, id, false, 1., Ok evidence)) model

        Assert.Equal(AttentionTask, result.Workspace.Cards.Head.Status)
        Assert.Contains(FreezeTaskTransports, effects)

    [<Fact>]
    let validThirtyInchHeightReportsMissingFootprintAndOpensSetupWithoutStarting () =
        let model = TaskFixtures.ready ReviewInference

        let model =
            { model with
                Policy =
                    { model.Policy with
                        TableHeight = PolicyTrial.defaultTableHeight
                        TableFootprint = "" } }

        let rejected, effects = TaskState.update StartTaskFlow model
        Assert.Equal(SetupPage, rejected.Workspace.Page)
        Assert.Equal("0.762", rejected.Policy.TableHeight)
        Assert.Contains("Table height is set (0.762 m)", rejected.Workspace.Notice)
        Assert.Contains("table footprint", rejected.Workspace.Notice)
        Assert.Contains("Setup → Workspace and preparation", rejected.Workspace.Notice)
        Assert.DoesNotContain("Enter tabletop height", rejected.Workspace.Notice)
        Assert.True rejected.Workspace.Run.IsNone
        Assert.Equal(model.Workspace.Preparation, rejected.Workspace.Preparation)

        Assert.DoesNotContain(
            effects,
            fun effect ->
                match effect with
                | SendTaskCommand(_, "task_begin", _) -> true
                | _ -> false
        )

    [<Theory>]
    [<InlineData("", "0.4 1.2 -0.5 0.5", "tabletop height")>]
    [<InlineData("bad", "0.4 1.2 -0.5 0.5", "tabletop height")>]
    [<InlineData("0.762", "", "Table height is set (0.762 m)")>]
    [<InlineData("0.762", "0.4 1.2", "four finite numbers")>]
    [<InlineData("0.762", "0.4 1.2 NaN 0.5", "four finite numbers")>]
    [<InlineData("0.762", "1.2 0.4 -0.5 0.5", "near/far")>]
    [<InlineData("0.762", "0.4 1.2 0.5 -0.5", "right/left")>]
    let tableGeometryErrorsIdentifyTheFieldAndItsLocation height footprint expected =
        let policy =
            { PolicyTrial.empty with
                TableHeight = height
                TableFootprint = footprint }

        match PolicyTrial.workspace policy with
        | Error message ->
            Assert.Contains(expected, message)
            Assert.Contains("Setup → Workspace and preparation", message)
        | Ok _ -> failwith "Invalid table geometry must stay blocked"

    [<Fact>]
    let defaultTableHeightIsAnEstimateWithoutWorkspaceAuthority () =
        Assert.Equal("0.762", PolicyTrial.empty.TableHeight)
        Assert.True(PolicyTrial.workspace PolicyTrial.empty |> Result.isError)
        Assert.False PolicyTrial.empty.SceneClear

        let entered =
            { PolicyTrial.empty with
                TableFootprint = "0.4 1.2 -0.5 0.5" }

        let table = PolicyTrial.workspace entered |> Result.toOption |> Option.get
        Assert.Equal(30. * 0.0254, table.Height, 12)

    [<Theory>]
    [<InlineData("", "0.762")>]
    [<InlineData("  ", "0.762")>]
    [<InlineData("0.735", "0.735")>]
    let savedTableHeightDefaultsOnlyWhenBlank saved expected =
        let path =
            Path.Combine(Path.GetTempPath(), "Axol.Tests", Guid.NewGuid().ToString(), "tasks.json")

        let model = TaskFixtures.ready ReviewInference

        TaskWorkspaceStore.saveTo
            path
            model.Workspace
            { model.Policy with
                TableHeight = saved }

        let restored, policy = TaskWorkspaceStore.loadFrom path
        Assert.Equal(expected, policy.TableHeight)
        Assert.False restored.Preparation.GeometryConfirmed
        Assert.False policy.SceneClear

        let oldJson =
            (System.Text.Json.Nodes.JsonNode.Parse(File.ReadAllText path)
             |> Option.ofObj
             |> Option.get)
                .AsObject()

        oldJson.Remove("table_height") |> ignore
        File.WriteAllText(path, oldJson.ToJsonString())
        let _, legacy = TaskWorkspaceStore.loadFrom path
        Assert.Equal(PolicyTrial.defaultTableHeight, legacy.TableHeight)

    [<Fact>]
    let historyCannotRestoreAuthority () =
        let path =
            Path.Combine(Path.GetTempPath(), "Axol.Tests", Guid.NewGuid().ToString(), "tasks.json")

        let model = TaskFixtures.started ContinuousTask
        TaskWorkspaceStore.saveTo path model.Workspace model.Policy
        let restored, policy = TaskWorkspaceStore.loadFrom path
        Assert.Equal(InterruptedTask, restored.Cards.Head.Status)
        Assert.True(restored.Run.IsNone)
        Assert.Equal(NotChecked, restored.MotionReady)
        Assert.Equal(model.Policy.TableHeight, policy.TableHeight)

    [<Fact>]
    let deadlineStopsWithoutSuccess () =
        let model = TaskFixtures.started ContinuousTask
        let run = model.Workspace.Run.Value

        let result, effects =
            TaskState.update (TaskClock(run.Started + Stopwatch.Frequency * 121L)) model

        Assert.True(result.Workspace.Run.IsNone)
        Assert.Contains(FreezeTaskTransports, effects)


    [<Fact>]
    let optionalContinuousPreviewRetainsContinuousAuthority () =
        let model = TaskFixtures.ready ContinuousTask

        let changed, effects =
            TaskState.update (PreviewContinuousTask model.Workspace.Cards.Head.Id) model

        Assert.Equal(ContinuousTask, changed.Workspace.Run.Value.Mode)

        let payload =
            effects
            |> List.pick (function
                | SendTaskCommand(_, "task_begin", payload) -> Some payload
                | _ -> None)

        use document = JsonDocument.Parse payload
        Assert.True(document.RootElement.GetProperty("preview_first").GetBoolean())
        Assert.Equal("continuous", document.RootElement.GetProperty("mode").GetString())

    [<Fact>]
    let taskAuthorityAllowsTypingButManualAndUnfocusedReviewStayRestricted () =
        let review = TaskFixtures.started ReviewInference
        Assert.True(TaskWorkspace.permitsAuthority true false review.Workspace)
        Assert.False(TaskWorkspace.permitsAuthority false false review.Workspace)
        Assert.True(TaskWorkspace.permitsAuthority false true (TaskFixtures.started ContinuousTask).Workspace)
        let frozen, _ = TaskState.update FreezeRobot review
        Assert.False(TaskWorkspace.permitsAuthority true false frozen.Workspace)

    [<Fact>]
    let pauseAndResumeCreateFreshRunAndIgnorePreviousPredictions () =
        let model = TaskFixtures.started ContinuousTask
        let run = model.Workspace.Run.Value
        let pausing, effects = TaskState.update PauseTask model

        Assert.Contains(
            effects,
            function
            | SendTaskCommand(_, "task_pause", _) -> true
            | _ -> false
        )

        let paused, _ =
            TaskState.update
                (TaskWireReceived(
                    JsonSerializer.Serialize
                        {| kind = "task_paused"
                           run_id = string run.Id |}
                ))
                pausing

        Assert.Equal(WorkspacePaused, paused.Workspace.Status)
        let resumed, effects = TaskState.update ResumeTask paused
        Assert.NotEqual(run.Id, resumed.Workspace.Run.Value.Id)
        Assert.Equal(NoTaskMotion, resumed.Workspace.Run.Value.Motion)

        Assert.Contains(
            effects,
            function
            | SendTaskCommand(_, "task_begin", _) -> true
            | _ -> false
        )

    [<Fact>]
    let verifiedCompletionAdvancesOnlyAuthorizedFlow () =
        let initial = TaskFixtures.ready ContinuousTask
        let second = TaskFixtures.card ContinuousTask

        let initial =
            { initial with
                Workspace =
                    { initial.Workspace with
                        Cards = initial.Workspace.Cards @ [ second ] } }

        let started, _ = TaskState.update StartTaskFlow initial
        let run = started.Workspace.Run.Value
        let later = TaskFixtures.card ContinuousTask
        let id = Guid.NewGuid()

        let checking =
            { started with
                Workspace =
                    { started.Workspace with
                        Cards = started.Workspace.Cards @ [ later ]
                        Run =
                            Some
                                { run with
                                    Verification = CheckingStationary id
                                    Accepted = false } } }

        let next, _ =
            TaskState.update
                (TaskVerificationReady(
                    run.Id,
                    id,
                    true,
                    2.,
                    Ok
                        { Verdict = CompletionCandidate
                          Evidence = "Stationary views show the target condition." }
                ))
                checking

        Assert.Equal(CompleteTask, next.Workspace.Cards.Head.Status)
        Assert.Equal(second.Id, next.Workspace.Run.Value.TaskId)
        Assert.Empty(next.Workspace.Run.Value.Remaining)
        Assert.Equal(PendingTask, next.Workspace.Cards[2].Status)
        Assert.Equal(2., next.Workspace.VerifierSeconds)

    [<Fact>]
    let evaluatorFailuresAndFalseCandidatesNeedAttention () =
        for result in
            [ Error "Local evaluator unavailable"
              Ok
                  { Verdict = StillWorking
                    Evidence = "The object moved after the initial candidate." } ] do
            let started = TaskFixtures.started ContinuousTask
            let run = started.Workspace.Run.Value
            let request = Guid.NewGuid()

            let stationary =
                { started with
                    Workspace =
                        { started.Workspace with
                            Run =
                                Some
                                    { run with
                                        Verification = CheckingStationary request
                                        Accepted = false } } }

            let next, _ =
                TaskState.update (TaskVerificationReady(run.Id, request, true, 1., result)) stationary

            Assert.True(next.Workspace.Run.IsNone)
            Assert.Equal(AttentionTask, next.Workspace.Cards.Head.Status)

    [<Fact>]
    let visualEvidenceCannotGrantCommandsAndRejectsMalformedResults () =
        for raw in
            [ "{}"
              "{\"verdict\":\"complete\",\"evidence\":\"\"}"
              "{\"verdict\":\"execute\",\"evidence\":\"move\"}" ] do
            Assert.ThrowsAny<Exception>(fun () -> TaskVision.parse raw |> ignore) |> ignore

module TaskUiTests =
    let assertPreviewViewStaysFixed () =
        let canvas = MotionCanvas()
        let window = Window(Content = canvas, Width = 640., Height = 400.)

        let plan =
            { TaskFixtures.preview with
                Links = List.replicate 41 TaskFixtures.preview.Links[0] }

        let render () =
            Dispatcher.UIThread.RunJobs()
            AvaloniaHeadlessPlatform.ForceRenderTimerTick()
            use frame = window.CaptureRenderedFrame() |> Option.ofObj |> Option.get
            use bytes = new MemoryStream()
            frame.Save bytes
            Convert.ToHexString(System.Security.Cryptography.SHA256.HashData(bytes.ToArray()))

        try
            canvas.Update(Some plan, 0., [])
            window.Show()
            let initialView = render ()
            window.MouseMove(Point(320., 200.), Avalonia.Input.RawInputModifiers.None)
            window.MouseWheel(Point(320., 200.), Vector(0., 3.), Avalonia.Input.RawInputModifiers.None)
            Assert.Equal<string>(initialView, render ())
            window.MouseWheel(Point(320., 200.), Vector(0., 3.), Avalonia.Input.RawInputModifiers.Shift)
            let chosenView = render ()
            Assert.NotEqual<string>(initialView, chosenView)

            let initial = TaskFixtures.started ReviewInference

            let model =
                { initial with
                    Workspace =
                        { initial.Workspace with
                            Preview = Some plan } }

            let playing, _ = TaskState.update PlayTaskPreview model
            Assert.True playing.Workspace.PreviewPlaying

            // An off-screen measured pose must not reframe the table or robot.
            let feedback = List.replicate 18 [ 100.; 100.; 100. ]
            canvas.Update(playing.Workspace.Preview, playing.Workspace.PreviewPosition, feedback)
            Assert.Equal<string>(chosenView, render ())
            canvas.Update(Some plan, 0.5, feedback)
            Assert.Equal<string>(chosenView, render ())
            canvas.Update(Some plan, 0., [])
            Assert.Equal<string>(chosenView, render ())

            // Starting another inference also keeps the operator's chosen angle.
            canvas.Update(None, 0., [])
            canvas.Update(Some { plan with Id = Guid.NewGuid() }, 0., [])
            Assert.Equal<string>(chosenView, render ())

            let visual: VisualizationPreview =
                { Generation = Guid.NewGuid()
                  ModelId = plan.ModelId
                  Duration = plan.Duration
                  Links = plan.Links
                  GrippersMeasured = false }

            let visualizationModel =
                { model with
                    Workspace =
                        { model.Workspace with
                            Preview = None
                            Run = None
                            Visualization = VisualizationReady visual } }

            canvas.UpdateVisualization(visual, 0., [])
            let chosenVisualizationView = render ()

            let visualizationPlaying, effects =
                TaskState.update PlayTaskPreview visualizationModel

            Assert.True visualizationPlaying.Workspace.PreviewPlaying
            Assert.Empty effects
            canvas.UpdateVisualization(visual, visualizationPlaying.Workspace.PreviewPosition, feedback)
            Assert.Equal<string>(chosenVisualizationView, render ())
            canvas.UpdateVisualization(visual, 0.5, [])
            Assert.Equal<string>(chosenVisualizationView, render ())

            let viewMenu title =
                let menu = canvas.ContextMenu |> Option.ofObj |> Option.get

                let item =
                    menu.Items
                    |> Seq.cast<MenuItem>
                    |> Seq.find (fun item -> string item.Header = title)

                item.RaiseEvent(Avalonia.Interactivity.RoutedEventArgs(MenuItem.ClickEvent))

            let pose = plan.Links.Head

            let crossed =
                pose
                |> List.mapi (fun index point ->
                    if index % 9 >= 4 then
                        [ point[0] + 0.12; -point[1]; point[2] + 0.04 ]
                    else
                        point)

            let fromOpen =
                { visual with
                    Links = [ for index in 0..32 -> if index % 2 = 0 then pose else crossed ] }

            let fromCrossed =
                { visual with
                    Links = [ for index in 0..32 -> if index % 2 = 0 then crossed else pose ] }

            canvas.UpdateVisualization(fromOpen, 1. / 32., [])
            viewMenu "Front view"
            let frontFromOpen = render ()
            canvas.UpdateVisualization(fromCrossed, 0., [])
            viewMenu "Front view"
            Assert.Equal<string>(frontFromOpen, render ())
            viewMenu "Rear view"
            Assert.NotEqual<string>(frontFromOpen, render ())
            viewMenu "Front view"
            Assert.Equal<string>(frontFromOpen, render ())
            use labeled = window.CaptureRenderedFrame() |> Option.ofObj |> Option.get
            let directory = Path.GetFullPath(Path.Combine(__SOURCE_DIRECTORY__, "../../temp"))
            labeled.Save(Path.Combine(directory, "preview-side-identity.png"))
        finally
            window.Close()

    let assertStableVisualParents () =
        let host = ContentControl()
        let canvas = MotionCanvas()

        let cameras =
            ScrollViewer(Content = TextBlock(Text = "Camera presentation boundary"))

        let observation = ObservationPanel(cameras, canvas)
        let window = Window(Content = host, Width = 1360., Height = 940.)
        let ready = TaskFixtures.ready ReviewInference

        let initial =
            { ready with
                Workspace =
                    { ready.Workspace with
                        Preview = Some TaskFixtures.preview } }

        let mutable previous = None

        let render compact simulation page hasPreview =
            let model =
                { initial with
                    Workspace =
                        { initial.Workspace with
                            Compact = compact
                            ShowSimulation = simulation
                            Preview = if hasPreview then Some TaskFixtures.preview else None
                            Page = page } }

            observation.Update(model, ignore)
            let next = WorkspaceView.view model ignore observation
            Avalonia.FuncUI.VirtualDom.VirtualDom.updateRoot (host, previous, Some(next :> IView))
            previous <- Some next
            window.Width <- if compact then 1000. else 1360.
            Dispatcher.UIThread.RunJobs()
            AvaloniaHeadlessPlatform.ForceRenderTimerTick()

        try
            render false false TasksPage true
            window.Show()
            Dispatcher.UIThread.RunJobs()
            let canvasParent = canvas.GetVisualParent()
            let cameraParent = cameras.GetVisualParent()
            Assert.NotNull canvasParent
            Assert.NotNull cameraParent

            for _ in 1..20 do
                for compact, simulation, page, hasPreview in
                    [ true, false, TasksPage, true
                      true, true, TasksPage, true
                      true, true, SetupPage, false
                      false, false, ManualPage, false
                      false, false, TasksPage, true ] do
                    render compact simulation page hasPreview
                    Assert.Same(canvasParent, canvas.GetVisualParent())
                    Assert.Same(cameraParent, cameras.GetVisualParent())
        finally
            window.Close()

    let renderStates () =
        let directory =
            Path.GetFullPath(Path.Combine(__SOURCE_DIRECTORY__, "../../temp/task-workspace-ui"))

        Directory.CreateDirectory directory |> ignore
        let initial = TaskFixtures.ready ContinuousTask
        let running = TaskFixtures.started ContinuousTask
        let run = running.Workspace.Run.Value

        let running =
            { running with
                Workspace =
                    { running.Workspace with
                        Preview = Some TaskFixtures.preview
                        MeasuredLinks = TaskFixtures.preview.Links[0]
                        PreviewPosition = 0.35
                        Run =
                            Some
                                { run with
                                    Motion = RunningMotion TaskFixtures.preview
                                    Accepted = true } } }

        let manualWheels armed fault =
            { initial with
                Arms =
                    ArmsConnected
                        { initial.Arms.Telemetry.Value with
                            Phase = ReadOnlyArms
                            Enabled = false
                            ModeActive = false }
                Runtime =
                    { initial.Runtime with
                        Robot =
                            Some
                                { initial.Runtime.Robot.Value with
                                    Armed = armed
                                    Enabled = armed
                                    Fault = fault } }
                Workspace =
                    { initial.Workspace with
                        Page = ManualPage } }

        let states =
            [ "manual-armed", manualWheels true None
              "manual-disarmed", manualWheels false None
              "manual-fault", manualWheels false (Some "Simulated wheel fault")
              "disconnected", ControllerState.init ConnectionSettings.defaults (LoginSecrets("", "")) true None
              "connection-error",
              { initial with
                  Session =
                      Disconnected(
                          SessionSnapshot.feedback "Connection failed." (Some "SSH authentication refused") None
                      )
                  Workspace = TaskWorkspace.empty }
              "preview",
              { initial with
                  Workspace =
                      { initial.Workspace with
                          Preview = Some TaskFixtures.preview
                          Notice = "Play the validated motion, then execute it." } }
              "visualization-only",
              { initial with
                  Workspace =
                      { initial.Workspace with
                          Preview = None
                          Run = None
                          Visualization =
                              VisualizationReady
                                  { Generation = Guid.NewGuid()
                                    ModelId = TaskFixtures.preview.ModelId
                                    Duration = 4.
                                    Links = List.replicate 33 TaskFixtures.preview.Links.Head
                                    GrippersMeasured = false }
                          Notice = TaskWorkspace.visualizationWarning } }
              "running", running
              "frozen", TaskState.update FreezeRobot running |> fst
              "returning",
              { running with
                  Workspace =
                      { running.Workspace with
                          Run =
                              Some
                                  { run with
                                      Returning = true
                                      ReturnName = "Table ready" } } }
              "fault",
              { initial with
                  Workspace =
                      { initial.Workspace with
                          Status = WorkspaceAttention "Camera unavailable"
                          Notice = "Camera unavailable; holding." } }
              "setup",
              { initial with
                  Workspace =
                      { initial.Workspace with
                          Page = SetupPage } }
              "manual",
              { initial with
                  Workspace =
                      { initial.Workspace with
                          Page = ManualPage } } ]

        for name, model in states do
            for width, height in [ 1360., 940.; 1000., 730. ] do
                let model =
                    { model with
                        Workspace =
                            { model.Workspace with
                                Compact = width < 1200. } }

                let host = ContentControl()
                let canvas = MotionCanvas()

                match model.Workspace.Visualization with
                | VisualizationReady value ->
                    canvas.UpdateVisualization(value, model.Workspace.PreviewPosition, model.Workspace.MeasuredLinks)
                | _ ->
                    canvas.Update(
                        model.Workspace.Preview,
                        model.Workspace.PreviewPosition,
                        model.Workspace.MeasuredLinks
                    )

                let cameras =
                    TextBlock(
                        Text = "Head camera · live\n\nLeft wrist · live     Right wrist · live",
                        FontSize = 16.,
                        Margin = Thickness 20.
                    )

                let observation = ObservationPanel(cameras, canvas)
                observation.Update(model, ignore)
                let next = WorkspaceView.view model ignore observation
                Avalonia.FuncUI.VirtualDom.VirtualDom.updateRoot (host, None, Some(next :> IView))
                let window = Window(Content = host, Width = width, Height = height)

                try
                    window.Show()
                    Dispatcher.UIThread.RunJobs()
                    AvaloniaHeadlessPlatform.ForceRenderTimerTick()

                    if name = "visualization-only" then
                        let execute =
                            window.GetVisualDescendants()
                            |> Seq.pick (function
                                | :? Button as button when button.Name = "ExecuteTaskPreview" -> Some button
                                | _ -> None)

                        Assert.False execute.IsEnabled

                        Assert.True(
                            window.GetVisualDescendants()
                            |> Seq.exists (function
                                | :? TextBlock as text ->
                                    text.Text = TaskWorkspace.visualizationWarning && text.IsEffectivelyVisible
                                | _ -> false)
                        )

                    let expectedWheels =
                        match name with
                        | "manual-armed" -> Some("Wheels armed", false)
                        | "manual-disarmed" -> Some("Wheels disarmed", true)
                        | "manual-fault" -> Some("Wheel fault", false)
                        | "manual" -> Some("Wheel arming locked", false)
                        | _ -> None

                    match expectedWheels with
                    | Some(prefix, canArm) ->
                        let status =
                            window.GetVisualDescendants()
                            |> Seq.pick (function
                                | :? TextBlock as label when label.Name = "ManualWheelStatus" -> Some label
                                | _ -> None)

                        Assert.StartsWith(prefix, status.Text |> Option.ofObj |> Option.defaultValue "")
                        Assert.True(status.IsEffectivelyVisible)

                        let arm =
                            window.GetVisualDescendants()
                            |> Seq.pick (function
                                | :? Button as button when button.Name = "ManualArmBase" -> Some button
                                | _ -> None)

                        Assert.Equal(canArm, arm.IsEnabled)
                    | None -> ()

                    match model.Session.Error with
                    | Some error ->
                        Assert.True(
                            window.GetVisualDescendants()
                            |> Seq.exists (function
                                | :? TextBlock as label -> label.Text = error && label.IsEffectivelyVisible
                                | _ -> false),
                            "Connection error was hidden from the Tasks page"
                        )
                    | None -> ()

                    for readiness in [ "Motion · "; "Completion · " ] do
                        let status =
                            window.GetVisualDescendants()
                            |> Seq.pick (function
                                | :? TextBlock as label when
                                    label.Text
                                    |> Option.ofObj
                                    |> Option.exists (fun text -> text.TrimStart().StartsWith readiness)
                                    ->
                                    Some label
                                | _ -> None)

                        let origin = status.TranslatePoint(Point(), window)
                        Assert.True(origin.HasValue)
                        Assert.True(origin.Value.Y >= 0. && origin.Value.Y + status.Bounds.Height < 110.)

                    for buttonName in [ "FreezeRobot"; "ReturnToStart" ] do
                        let button =
                            window.GetVisualDescendants()
                            |> Seq.pick (function
                                | :? Button as b when b.Name = buttonName -> Some b
                                | _ -> None)

                        let origin = button.TranslatePoint(Point(), window)
                        Assert.True(origin.HasValue)

                        Assert.True(
                            origin.Value.Y >= 0.
                            && origin.Value.Y + button.Bounds.Height <= window.Bounds.Height,
                            buttonName + " outside viewport"
                        )

                        Assert.True(
                            origin.Value.X >= 0.
                            && origin.Value.X + button.Bounds.Width <= window.Bounds.Width,
                            buttonName + " clipped horizontally"
                        )

                    use frame = window.CaptureRenderedFrame() |> Option.ofObj |> Option.get
                    frame.Save(Path.Combine(directory, name + "-" + string (int width) + ".png"))
                finally
                    window.Close()


    [<Fact>]
    let modelLedTasksCanPrepareAndBeginWithoutManualTableGeometry () =
        let ready = TaskFixtures.ready ReviewInference

        let ready =
            { ready with
                Policy =
                    { ready.Policy with
                        TableHeight = ""
                        TableFootprint = "" }
                Workspace =
                    { ready.Workspace with
                        TableMode = ModelLed
                        ModelLedSupported = true } }

        let _, preparation = ControllerState.update PolicyInitialize ready
        Assert.Contains(SendArmCommand(PolicyCommand InitializePolicy), preparation)
        let begun, effects = TaskState.update StartTaskFlow ready
        Assert.Equal(ModelLed, begun.Workspace.Run.Value.TableMode)

        let payload =
            effects
            |> List.pick (function
                | SendTaskCommand(_, "task_begin", data) -> Some data
                | _ -> None)

        use doc = JsonDocument.Parse payload
        Assert.Equal("model_led", doc.RootElement.GetProperty("table_mode").GetString())
        Assert.True(doc.RootElement.GetProperty("supervised").GetBoolean())
        Assert.Equal(JsonValueKind.Null, doc.RootElement.GetProperty("workspace").ValueKind)
        Assert.Equal("reviewed", doc.RootElement.GetProperty("mode").GetString())
        Assert.Equal(ready.Workspace.Preparation, begun.Workspace.Preparation)
        Assert.False(TaskState.canReturn ready)

    [<Fact>]
    let modelLedTasksRequireCapabilityAndExplicitSupervision () =
        let ready = TaskFixtures.ready ReviewInference

        let ready =
            { ready with
                Workspace =
                    { ready.Workspace with
                        TableMode = ModelLed } }

        for rejected in
            [ ready
              { ready with
                  ClearWorkspace = false
                  Workspace =
                      { ready.Workspace with
                          ModelLedSupported = true } } ] do
            let begun, effects = TaskState.update StartTaskFlow rejected
            Assert.True begun.Workspace.Run.IsNone

            Assert.DoesNotContain(
                effects,
                function
                | SendTaskCommand(_, "task_begin", _) -> true
                | _ -> false
            )

            let _, effects = ControllerState.update PolicyInitialize rejected
            Assert.DoesNotContain(SendArmCommand(PolicyCommand InitializePolicy), effects)

        for advertised in [ false; true ] do
            let wire =
                JsonSerializer.Serialize
                    {| kind = "task_capabilities"
                       version = 1
                       continuous = true
                       return_to_start = true
                       model_led_workspace = advertised |}

            let updated, _ = TaskState.update (TaskWireReceived wire) ready
            Assert.Equal(advertised, updated.Workspace.ModelLedSupported)

        let old, _ =
            TaskState.update
                (TaskWireReceived
                    "{\"kind\":\"task_capabilities\",\"version\":1,\"continuous\":true,\"return_to_start\":true}")
                ready

        Assert.False old.Workspace.ModelLedSupported

    [<Fact>]
    let taskTableChoiceCannotChangeDuringARunOrGrantAuthority () =
        let ready = TaskFixtures.ready ReviewInference
        let changed, effects = TaskState.update (TaskTableModeChanged ModelLed) ready
        Assert.False changed.ClearWorkspace
        Assert.Equal(ModelLed, changed.Workspace.TableMode)
        Assert.Equal<WorkspaceEffect list>([ SaveTaskWorkspace ], effects)
        Assert.Equal(ready.Workspace.Preparation, changed.Workspace.Preparation)
        let started = TaskFixtures.started ReviewInference
        let locked, effects = TaskState.update (TaskTableModeChanged ModelLed) started
        Assert.Equal(started, locked)
        Assert.Empty effects

    [<Fact>]
    let taskTablePreferenceRestoresWithoutAuthorityAndOlderFilesStayMeasured () =
        let directory =
            Path.Combine(Path.GetTempPath(), "Axol.Tests", Guid.NewGuid().ToString())

        let path = Path.Combine(directory, "tasks.json")

        try
            let model = TaskFixtures.ready ReviewInference

            TaskWorkspaceStore.saveTo
                path
                { model.Workspace with
                    TableMode = ModelLed
                    ModelLedSupported = true }
                model.Policy

            let loaded, _ = TaskWorkspaceStore.loadFrom path
            Assert.Equal(ModelLed, loaded.TableMode)
            Assert.False loaded.ModelLedSupported
            Assert.True loaded.Run.IsNone

            let old =
                System.Text.Json.Nodes.JsonNode.Parse(File.ReadAllText path)
                |> Option.ofObj
                |> Option.get

            old.AsObject().Remove("task_table_mode") |> ignore
            File.WriteAllText(path, old.ToJsonString())
            let loaded, _ = TaskWorkspaceStore.loadFrom path
            Assert.Equal(MeasuredTable, loaded.TableMode)
        finally
            if Directory.Exists directory then
                Directory.Delete(directory, true)

    [<Fact>]
    let aPreviewCannotChangeTheAuthorizedTableMode () =
        let started = TaskFixtures.started ReviewInference
        let run = started.Workspace.Run.Value
        let plan = TaskFixtures.preview

        let payload =
            JsonSerializer.Serialize
                {| kind = "task_planned"
                   run_id = string run.Id
                   automatic = false
                   plan =
                    {| id = string plan.Id
                       digest = plan.Digest
                       model_id = plan.ModelId
                       duration = plan.Duration
                       preview_rate = plan.Rate
                       preview16 = plan.Joints
                       links = plan.Links
                       table_mode = "model_led" |} |}

        let stopped, effects = TaskState.update (TaskWireReceived payload) started
        Assert.True stopped.Workspace.Run.IsNone
        Assert.Contains("table mode", stopped.Workspace.Notice)
        Assert.Contains(FreezeTaskTransports, effects)
