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
              LowestParts = None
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
                              Lift = None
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
                    TableMode = MeasuredTable
                    CompletionMode = DetectCompletion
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
          Continuation = ReplaceInMotion
          PredictionExtent = FullPrediction
          JointCorrections = 0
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
          MinimumTipHeight = None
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
        Assert.Contains("Setup → Advanced → Table model", rejected.Workspace.Notice)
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
            Assert.Contains("Setup → Advanced → Table model", message)
        | Ok _ -> failwith "Invalid table geometry must stay blocked"

    [<Fact>]
    let cycleGuardSelectionsRoundTripAndLockDuringExecution () =
        let folder = Directory.CreateTempSubdirectory("AxolGuards")
        let path = Path.Combine(folder.FullName, "tasks.json")

        try
            let initial = TaskFixtures.ready ReviewInference
            let mutable model = initial

            for key, _, choices, original in CycleGuardSettings.controls do
                let other = choices |> List.find ((<>) original)
                let next, effects = TaskState.update (CycleGuardChanged(key, other)) model
                Assert.Contains(SaveTaskWorkspace, effects)
                Assert.Equal(other, next.Workspace.CycleGuards[key])
                model <- next
                let invalid, rejected = TaskState.update (CycleGuardChanged(key, -1)) model
                Assert.Empty rejected
                Assert.Equal(other, invalid.Workspace.CycleGuards[key])

            TaskWorkspaceStore.saveTo path model.Workspace model.Policy
            let restored, _ = TaskWorkspaceStore.loadFrom path
            Assert.True(restored.CycleGuards = model.Workspace.CycleGuards)
            let running = TaskFixtures.started ContinuousTask

            let ignored, effects =
                TaskState.update (CycleGuardChanged("stable_ms", 500)) running

            Assert.Empty effects
            Assert.True(ignored.Workspace.CycleGuards = running.Workspace.CycleGuards)
        finally
            folder.Delete(true)

    [<Fact>]
    let taskFormAutosavesExactTextAndClearedFieldsAcrossRestarts () =
        let directory = Directory.CreateTempSubdirectory("AxolTaskForm")
        let path = Path.Combine(directory.FullName, "tasks.json")

        try
            let initial = TaskFixtures.ready ReviewInference
            let mutable model = initial

            for change in
                [ TaskDraftChanged "  Pick up the cup  "
                  TaskConditionChanged "cup is lifted"
                  TaskLimitChanged "1x" ] do
                let changed, effects = TaskState.update change model
                Assert.Contains(SaveTaskWorkspace, effects)
                model <- changed
                TaskWorkspaceStore.saveTo path model.Workspace model.Policy

            let restored, _ = TaskWorkspaceStore.loadFrom path
            Assert.Equal("  Pick up the cup  ", restored.Draft)
            Assert.Equal("cup is lifted", restored.DoneWhen)
            Assert.Equal("1x", restored.LimitText)
            Assert.True(restored.Run.IsNone)

            TaskWorkspaceStore.saveTo
                path
                { restored with
                    Draft = ""
                    DoneWhen = ""
                    LimitText = ""
                    FormTaskId = Some restored.Cards.Head.Id }
                model.Policy

            let cleared, _ = TaskWorkspaceStore.loadFrom path
            Assert.Equal(("", "", ""), (cleared.Draft, cleared.DoneWhen, cleared.LimitText))
            Assert.Empty cleared.Cards
        finally
            directory.Delete(true)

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
        let card = model.Workspace.Cards.Head

        Assert.Equal(
            card.Instruction + "\nDone when: " + card.DoneWhen,
            document.RootElement.GetProperty("task").GetString()
        )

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
                  GrippersMeasured = false
                  SurfaceAudit = None
                  IllustratedPose = None
                  Depth = None
                  CorrectedLinks = [] }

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
                                    GrippersMeasured = false
                                    SurfaceAudit = None
                                    IllustratedPose = None
                                    Depth = None
                                    CorrectedLinks = [] }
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
            let model =
                if name.StartsWith("manual") then
                    { model with
                        RobotSection = RobotBaseAndLift }
                else
                    model

            for width, height in [ 1360., 940.; 1000., 730.; 1600., 760. ] do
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

                    if name.StartsWith("manual") then
                        Assert.Contains(window.GetVisualDescendants(), fun c -> c.Name = "StopAndParkOperator")
                        Assert.DoesNotContain(window.GetVisualDescendants(), fun c -> c.Name = "ManualArmBase")

                    match model.Session.Error with
                    | Some error ->
                        Assert.True(
                            window.GetVisualDescendants()
                            |> Seq.exists (function
                                | :? TextBox as details ->
                                    details.Name = "ErrorDetails"
                                    && details.IsReadOnly
                                    && (details.Text |> Option.ofObj |> Option.exists (fun text -> text.Contains error))
                                    && details.IsEffectivelyVisible
                                | _ -> false),
                            "Connection error was hidden from the fixed bottom status area"
                        )
                    | None -> ()

                    Assert.Contains(window.GetVisualDescendants(), fun c -> c.Name = "ArmsTab")
                    Assert.Contains(window.GetVisualDescendants(), fun c -> c.Name = "WheelsTab")

                    for buttonName in [ "FreezeRobot" ] do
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
    let cartesianRequiresWorkstationClearanceForTheSelectedBackend () =
        let ready = TaskFixtures.ready ReviewInference

        for jetson, version, clearance, expected in
            [ false, None, None, false
              false, Some 2, None, false
              false, Some 1, None, true
              true, Some 1, None, false
              true, None, Some 1, false
              true, Some 1, Some 1, true ] do
            let wire =
                JsonSerializer.Serialize
                    {| kind = "task_capabilities"
                       version = 1
                       continuous = true
                       return_to_start = true
                       cartesian_execution_version = 1
                       named_pose_backend = jetson
                       jetson_workstation_clearance_version = clearance
                       solved_joint_version = version |}

            let negotiated, _ = TaskState.update (TaskWireReceived wire) ready
            Assert.Equal<bool>(expected, negotiated.Workspace.CartesianSupported)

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
    let taskTablePreferenceRestoresWithoutAuthorityAndOlderFilesDefaultOff () =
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
            Assert.Equal(ModelLed, loaded.TableMode)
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


    [<Fact>]
    let operatorSelectionOnlyParksBeforePreparingAndLateAcknowledgementsAreIgnored () =
        let initial = TaskFixtures.ready ReviewInference

        let initial =
            { initial with
                Operator =
                    { OperatorStateDefaults.empty with
                        Supported = true } }

        let pending, effects =
            OperatorControls.update (RequestOperator(SelectOperatorMode WheelsMode)) initial

        Assert.Equal(ManualPage, pending.Workspace.Page)
        Assert.Contains(ParkForOperator pending.Operator.Token.Value, effects)

        Assert.DoesNotContain(
            effects,
            function
            | SendTaskCommand _ -> true
            | _ -> false
        )

        let late, effects =
            OperatorControls.update (OperatorParked(Guid.NewGuid(), Ok initial.Runtime.Robot.Value)) pending

        Assert.Equal(pending, late)
        Assert.Empty effects

        let preparing, effects =
            OperatorControls.update
                (OperatorParked(pending.Operator.Token.Value, Ok initial.Runtime.Robot.Value))
                pending

        Assert.Equal(OperatorPreparing WheelsMode, preparing.Operator.Stage)

        Assert.Contains(
            effects,
            function
            | SendTaskCommand(_, "task_operator_prepare", data) ->
                not (data.Contains("scene_clear")) && data.Contains("wheels")
            | _ -> false
        )

    [<Fact>]
    let jetsonPreviewOnlyRejectsMoveBeforeParkingAndAllowsPreview () =
        let initial = TaskFixtures.ready ReviewInference

        let model =
            { initial with
                Operator =
                    { initial.Operator with
                        NamedPosePreviewOnly = true } }

        let _, move =
            OperatorControls.update (RequestOperator(MoveOperatorPose Axol.Motion.VrReady)) model

        Assert.Empty move

        let _, preview =
            OperatorControls.update (RequestOperator(PreviewOperatorPose Axol.Motion.VrReady)) model

        Assert.Contains(
            preview,
            function
            | SendTaskCommand(_, "task_operator_preview", _) -> true
            | _ -> false
        )

    [<Fact>]
    let operatorPosePreviewNeverParksEnablesOrExecutes () =
        let initial = TaskFixtures.ready ReviewInference

        let preview, effects =
            OperatorControls.update (RequestOperator(PreviewOperatorPose Axol.Motion.TableReady)) initial

        Assert.True preview.Operator.Request.IsSome
        Assert.Single effects |> ignore

        Assert.Contains(
            effects,
            function
            | SendTaskCommand(_, "task_operator_preview", _) -> true
            | _ -> false
        )

        Assert.Equal(initial.Operator.Stage, preview.Operator.Stage)

    [<Fact>]
    let operatorFreezeRevokesPendingIntentsAndNavigationCannotEnableModes () =
        let initial = TaskFixtures.ready ReviewInference

        let pending, _ =
            OperatorControls.update
                (RequestOperator(MoveOperatorPose Axol.Motion.VrReady))
                { initial with
                    Operator =
                        { OperatorStateDefaults.empty with
                            Supported = true } }

        let stopped, _ = OperatorControls.synchronize (Work FreezeRobot) pending
        Assert.True stopped.Operator.Token.IsNone
        Assert.True stopped.Operator.Intent.IsNone
        let changed, effects = TaskState.update (SelectWorkspacePage SetupPage) initial
        Assert.Equal(initial.Operator, changed.Operator)
        Assert.Empty effects


    [<Fact>]
    let oneChunkStartChecksOnlyItsRequiredMotionService () =
        let model = TaskFixtures.ready ReviewInference
        let id = model.Workspace.Cards.Head.Id

        let model =
            { model with
                Operator =
                    { OperatorStateDefaults.empty with
                        Supported = true
                        Stage = OperatorReady ArmsMode
                        Intent = Some(StartOperatorTask id) }
                Workspace =
                    { model.Workspace with
                        MotionReady = NotChecked
                        VerifierReady = NotChecked } }

        let updated, effects = OperatorControls.synchronize (Work(TaskClock 0L)) model
        Assert.Equal(CheckingService, updated.Workspace.MotionReady)
        Assert.Contains(ProbeTaskMotion model.Policy.Endpoint, effects)

        Assert.DoesNotContain(
            effects,
            function
            | ProbeTaskServices _ -> true
            | _ -> false
        )


    [<Fact>]
    let changedModelSettingsCancelPendingStartAndLostSessionsRestoreNoAuthority () =
        let initial = TaskFixtures.ready ReviewInference

        let pending =
            { initial with
                Operator =
                    { OperatorStateDefaults.empty with
                        Supported = true
                        Stage = OperatorReady ArmsMode
                        Token = Some(Guid.NewGuid())
                        Intent = Some(StartOperatorTask initial.Workspace.Cards.Head.Id) } }

        let stopped, effects =
            OperatorControls.synchronize (PolicyEndpointChanged "http://localhost:9000") pending

        Assert.True stopped.Operator.Token.IsNone
        Assert.True stopped.Operator.Intent.IsNone
        Assert.Contains(FreezeTaskTransports, effects)
        let lost, _ = OperatorControls.synchronize (ArmsChanged(ArmsOffline "gone")) pending
        Assert.False lost.Operator.Supported
        Assert.True lost.Operator.Token.IsNone


    [<Theory>]
    [<InlineData(false)>]
    [<InlineData(true)>]
    let completionTimerRunsOnlyForContinuousTasks continuous =
        let model =
            TaskFixtures.started (if continuous then ContinuousTask else ReviewInference)

        let run = model.Workspace.Run.Value

        let model =
            { model with
                Workspace =
                    { model.Workspace with
                        Run =
                            Some
                                { run with
                                    Accepted = true
                                    NextCheck = 0L } } }

        let _, effects =
            TaskState.update (TaskClock(System.Diagnostics.Stopwatch.GetTimestamp())) model

        let checks =
            effects
            |> List.exists (function
                | VerifyTask _ -> true
                | _ -> false)

        Assert.Equal(continuous, checks)


    [<Fact>]
    let storedGatewayEndpointMigratesWithoutRestoringAuthority () =
        let path =
            Path.Combine(Path.GetTempPath(), "Axol.Tests", Guid.NewGuid().ToString(), "tasks.json")

        let model = TaskFixtures.started ContinuousTask

        TaskWorkspaceStore.saveTo
            path
            model.Workspace
            { model.Policy with
                Endpoint = "http://127.0.0.1:8011" }

        let legacy = System.Text.Json.Nodes.JsonNode.Parse(File.ReadAllText path) |> nonNull
        legacy.AsObject().Remove("policy_backends") |> ignore
        File.WriteAllText(path, legacy.ToJsonString())

        let restored, policy = TaskWorkspaceStore.loadFrom path
        Assert.Equal("http://127.0.0.1:8009", policy.Endpoint)
        Assert.True restored.Run.IsNone
        Assert.Equal(NotChecked, restored.MotionReady)

    [<Fact>]
    let policyBackendHotSwitchPersistsAndRejectsStaleReadiness () =
        let model = TaskFixtures.ready ReviewInference

        let apply action state =
            TaskState.update (PolicyBackends action) state

        let edit action state = apply action state |> fst

        let draft =
            model
            |> edit (BeginBackendEdit false)
            |> edit (ChangeBackendName "Lab")
            |> edit (ChangeBackendUrl "http://localhost:8011/")

        Assert.Equal(model.Policy.Endpoint, draft.Policy.Endpoint)
        let selected, effects = apply SaveBackend draft
        Assert.Equal("http://localhost:8011", selected.Policy.Endpoint)
        Assert.Equal(model.Session, selected.Session)
        Assert.Contains(ProbeTaskMotion selected.Policy.Endpoint, effects)
        Assert.DoesNotContain(FreezeTaskTransports, effects)
        Assert.Equal(CheckingService, selected.Workspace.MotionReady)

        let stale, _ =
            TaskState.update (TaskMotionChecked(model.Policy.Endpoint, ServiceReady)) selected

        Assert.Equal(CheckingService, stale.Workspace.MotionReady)

        let path =
            Path.Combine(Path.GetTempPath(), "Axol.Tests", Guid.NewGuid().ToString(), "tasks.json")

        TaskWorkspaceStore.saveTo path selected.Workspace selected.Policy
        let _, restored = TaskWorkspaceStore.loadFrom path
        Assert.Equal(selected.Policy.Endpoint, restored.Endpoint)
        Assert.Equal<PolicyBackend list>(selected.Policy.Backends, restored.Backends)

        let renamed =
            selected
            |> edit (BeginBackendEdit true)
            |> edit (ChangeBackendName "Lab 2")
            |> edit SaveBackend

        Assert.Equal("Lab 2", (List.last renamed.Policy.Backends).Name)

        let duplicate =
            renamed
            |> edit (BeginBackendEdit true)
            |> edit (ChangeBackendUrl PolicyEndpoint.blazeUrl)
            |> edit SaveBackend

        Assert.True(duplicate.Policy.BackendError.IsSome)
        let deleted = edit RemoveBackend renamed
        Assert.Equal(PolicyEndpoint.defaultUrl, deleted.Policy.Endpoint)
        Assert.Equal<PolicyBackend list>(PolicyEndpoint.defaults, deleted.Policy.Backends)
        let running = TaskFixtures.started ContinuousTask

        for action in
            [ SelectBackend PolicyEndpoint.blazeUrl
              RemoveBackend
              BeginBackendEdit true
              SaveBackend ] do
            let same, effects = apply action running
            Assert.Equal(running.Policy, same.Policy)
            Assert.Empty effects

    let private boundedPlanPayload runId =
        let plan = TaskFixtures.preview

        JsonSerializer.Serialize
            {| kind = "task_planned"
               run_id = string runId
               automatic = true
               plan =
                {| id = string plan.Id
                   digest = plan.Digest
                   model_id = plan.ModelId
                   duration = 6.
                   preview_rate = 10.
                   preview16 = plan.Joints
                   links = plan.Links
                   table_mode = "measured"
                   workspace =
                    {| height = 0.4
                       near = 0.3
                       far = 0.8
                       right = -0.5
                       left = 0.5 |}
                   task_execution_policy = "bounded_prefix_v1"
                   fresh_after_hold = true
                   task_prefix =
                    {| version = 1
                       step = 3
                       scale = 0.25 |} |} |}

    [<Fact>]
    let boundedContinuousWaitsForHoldThenCapturesFreshViews () =
        let initial = TaskFixtures.started ContinuousTask
        let run = initial.Workspace.Run.Value

        let moving, effects =
            TaskState.update (TaskWireReceived(boundedPlanPayload run.Id)) initial

        Assert.Empty effects

        match moving.Workspace.Run.Value.Motion with
        | RunningMotion plan ->
            Assert.Equal(ObserveAfterHold, plan.Continuation)
            Assert.Equal(PredictionPrefix(3, 0.25), plan.PredictionExtent)
        | _ -> failwith "Expected bounded task motion"

        Assert.Contains("short validated prefix", moving.Workspace.Notice)

        let held, effects =
            TaskState.update
                (TaskWireReceived(
                    JsonSerializer.Serialize
                        {| kind = "task_segment_complete"
                           run_id = string run.Id
                           plan_id = string TaskFixtures.preview.Id |}
                ))
                moving

        Assert.Equal(NoTaskMotion, held.Workspace.Run.Value.Motion)

        Assert.Contains(
            effects,
            function
            | CaptureTaskObservation(id, _) -> id = run.Id
            | _ -> false
        )

        Assert.Equal(moving.Workspace.ActionChunk, held.Workspace.ActionChunk)

    [<Fact>]
    let oneChunkPrefixCompletionHoldsWithoutRequestingAnotherPrediction () =
        let initial = TaskFixtures.started ReviewInference
        let run = initial.Workspace.Run.Value

        let moving, _ =
            TaskState.update (TaskWireReceived(boundedPlanPayload run.Id)) initial

        let held, effects =
            TaskState.update
                (TaskWireReceived(
                    JsonSerializer.Serialize
                        {| kind = "task_chunk_complete"
                           run_id = string run.Id |}
                ))
                moving

        Assert.True held.Workspace.Run.IsNone
        Assert.Contains("Short move complete", held.Workspace.Cards.Head.Evidence)

        Assert.DoesNotContain(
            effects,
            function
            | CaptureTaskObservation _ -> true
            | _ -> false
        )

    [<Fact>]
    let freezeAndOldRunsCannotResumeBoundedCycles () =
        let initial = TaskFixtures.started ContinuousTask
        let run = initial.Workspace.Run.Value
        let stopped, _ = TaskState.update FreezeRobot initial

        for payload in
            [ boundedPlanPayload run.Id
              JsonSerializer.Serialize
                  {| kind = "task_segment_complete"
                     run_id = string run.Id
                     plan_id = string TaskFixtures.preview.Id |} ] do
            let after, effects = TaskState.update (TaskWireReceived payload) stopped
            Assert.Equal(stopped, after)
            Assert.Empty effects

        let after, effects =
            TaskState.update (TaskWireReceived(boundedPlanPayload (Guid.NewGuid()))) initial

        Assert.Equal(initial, after)
        Assert.Empty effects

    [<Fact>]
    let completionHoldDoesNotStartAnotherPrefixCycle () =
        let initial = TaskFixtures.started ContinuousTask
        let run = initial.Workspace.Run.Value

        let initial =
            { initial with
                Workspace =
                    { initial.Workspace with
                        Run =
                            Some
                                { run with
                                    Verification = WaitingForCompletionHold
                                    Motion =
                                        RunningMotion
                                            { TaskFixtures.preview with
                                                Continuation = ObserveAfterHold
                                                PredictionExtent = PredictionPrefix(3, 0.25)
                                                Duration = 6. } } } }

        let after, effects =
            TaskState.update
                (TaskWireReceived(
                    JsonSerializer.Serialize
                        {| kind = "task_segment_complete"
                           run_id = string run.Id
                           plan_id = string TaskFixtures.preview.Id |}
                ))
                initial

        Assert.DoesNotContain(
            effects,
            function
            | CaptureTaskObservation _ -> true
            | _ -> false
        )

        Assert.Contains(
            effects,
            function
            | VerifyTask(_, _, true, _, _, _) -> true
            | _ -> false
        )

    [<Theory>]
    [<InlineData(0, false)>]
    [<InlineData(1, true)>]
    [<InlineData(2, false)>]
    let boundedTaskSupportMustMatchBeforeOperatorControlsAreAvailable version supported =
        let initial = TaskFixtures.ready ReviewInference

        let payload =
            JsonSerializer.Serialize
                {| kind = "task_capabilities"
                   version = 1
                   continuous = true
                   return_to_start = true
                   model_led_workspace = true
                   operator_modes_version = 1
                   bounded_task_prefix_version = version
                   observation_budget_version = 1
                   joint_target_policy = TaskWorkspace.JointTargetPolicy |}

        let after, _ = TaskState.update (TaskWireReceived payload) initial
        Assert.Equal(supported, after.Operator.Supported)

    [<Fact>]
    let invalidPrefixPreviewMetadataFailsClosed () =
        let initial = TaskFixtures.started ContinuousTask
        let payload = boundedPlanPayload initial.Workspace.Run.Value.Id
        let invalid = payload.Replace("\"scale\":0.25", "\"scale\":1.25")
        Assert.NotEqual<string>(payload, invalid)
        let after, effects = TaskState.update (TaskWireReceived invalid) initial
        Assert.True after.Workspace.Run.IsNone
        Assert.Contains(FreezeTaskTransports, effects)

    [<Fact>]
    let oldPlanAndDuplicateHoldReceiptsCannotStartAnotherCapture () =
        let initial = TaskFixtures.started ContinuousTask
        let run = initial.Workspace.Run.Value

        let moving, _ =
            TaskState.update (TaskWireReceived(boundedPlanPayload run.Id)) initial

        let receipt planId =
            TaskWireReceived(
                JsonSerializer.Serialize
                    {| kind = "task_segment_complete"
                       run_id = string run.Id
                       plan_id = string planId |}
            )

        let unchanged, effects = TaskState.update (receipt (Guid.NewGuid())) moving
        Assert.Equal(moving, unchanged)
        Assert.Empty effects
        let held, _ = TaskState.update (receipt TaskFixtures.preview.Id) moving
        let repeated, effects = TaskState.update (receipt TaskFixtures.preview.Id) held
        Assert.Equal(held, repeated)
        Assert.Empty effects

    [<Theory>]
    [<InlineData(false)>]
    [<InlineData(true)>]
    let manualContinuousUsesOnlyMotionServiceAndBindsTheStopPolicyToTheRun cartesian =
        let initial = TaskFixtures.ready ContinuousTask
        let id = initial.Workspace.Cards.Head.Id

        let model =
            { initial with
                Operator =
                    { OperatorStateDefaults.empty with
                        Supported = true
                        Stage = OperatorReady ArmsMode
                        Token = Some(Guid.NewGuid())
                        Intent = Some(StartOperatorTask id) }
                Workspace =
                    { initial.Workspace with
                        CompletionMode = StopOrTimeLimit
                        ContinuitySupported = true
                        CartesianSupported = cartesian
                        CartesianContinuitySupported = cartesian
                        SequentialSupported = cartesian
                        MotionReady =
                            (if cartesian then
                                 ServiceCartesianContinuous
                             else
                                 ServiceReady)
                        VerifierReady = ServiceUnavailable "Completion offline" } }

        let prepared, effects = OperatorControls.synchronize (Work(TaskClock 0L)) model
        Assert.Contains(DispatchWorkspace(StartPreparedTask id), effects)

        Assert.DoesNotContain(
            effects,
            function
            | ProbeTaskServices _ -> true
            | _ -> false
        )

        let started, effects = TaskState.update (StartPreparedTask id) prepared
        Assert.Equal(StopOrTimeLimit, started.Workspace.Run.Value.CompletionMode)

        Assert.Contains(
            effects,
            function
            | SendTaskCommand(_, "task_begin", data) ->
                use payload = JsonDocument.Parse data

                payload.RootElement.GetProperty("execution_intent").GetString() = "continuous"
                && payload.RootElement.GetProperty("max_seconds").GetInt32() = 120
                && (not cartesian
                    || (payload.RootElement.GetProperty("execution_strategy").GetString() = "observe_move_hold_v1"
                        && payload.RootElement.GetProperty("continuity_version").ValueKind = JsonValueKind.Null))
            | _ -> false
        )

    [<Theory>]
    [<InlineData(false, false)>]
    [<InlineData(false, true)>]
    [<InlineData(true, false)>]
    [<InlineData(true, true)>]
    let onlyAutomaticContinuousSchedulesCompletionChecks continuous automatic =
        let initial =
            TaskFixtures.started (if continuous then ContinuousTask else ReviewInference)

        let run = initial.Workspace.Run.Value
        let mode = if automatic then DetectCompletion else StopOrTimeLimit

        let model =
            { initial with
                Workspace =
                    { initial.Workspace with
                        Run =
                            Some
                                { run with
                                    Accepted = true
                                    NextCheck = 0L
                                    CompletionMode = mode } } }

        let _, effects = TaskState.update (TaskClock(Stopwatch.GetTimestamp())) model

        Assert.Equal(
            continuous && automatic,
            effects
            |> List.exists (function
                | VerifyTask _ -> true
                | _ -> false)
        )

    [<Fact>]
    let manualRunIgnoresLateCompletionResultsAndLocksItsPolicy () =
        let initial = TaskFixtures.started ContinuousTask
        let run = initial.Workspace.Run.Value
        let request = Guid.NewGuid()

        let model =
            { initial with
                Workspace =
                    { initial.Workspace with
                        CompletionMode = StopOrTimeLimit
                        Run =
                            Some
                                { run with
                                    CompletionMode = StopOrTimeLimit
                                    Verification = Checking request } } }

        let after, effects =
            TaskState.update
                (TaskVerificationReady(
                    run.Id,
                    request,
                    false,
                    1.,
                    Ok
                        { Verdict = CompletionCandidate
                          Evidence = "Old verifier response" }
                ))
                model

        Assert.Equal(model, after)
        Assert.Empty effects

        let locked, effects =
            TaskState.update (TaskCompletionModeChanged DetectCompletion) model

        Assert.Equal(model, locked)
        Assert.Empty effects

        let locked, effects =
            OperatorControls.synchronize (Work(TaskCompletionModeChanged DetectCompletion)) locked

        Assert.Equal(model, locked)
        Assert.Empty effects
        let stopped, effects = TaskState.update FreezeRobot model
        Assert.True stopped.Workspace.Run.IsNone
        Assert.Contains(FreezeTaskTransports, effects)

    [<Theory>]
    [<InlineData(false)>]
    [<InlineData(true)>]
    let completionPreferencesRestoreWithoutAuthorityAndOldFilesUseManualStop automatic =
        let directory =
            Path.Combine(Path.GetTempPath(), "Axol.Tests", Guid.NewGuid().ToString())

        let path = Path.Combine(directory, "tasks.json")

        try
            let initial = TaskFixtures.started ContinuousTask
            let mode = if automatic then DetectCompletion else StopOrTimeLimit

            TaskWorkspaceStore.saveTo
                path
                { initial.Workspace with
                    CompletionMode = mode }
                initial.Policy

            let loaded, _ = TaskWorkspaceStore.loadFrom path
            Assert.Equal(mode, loaded.CompletionMode)
            Assert.True loaded.Run.IsNone
            Assert.Equal(NotChecked, loaded.VerifierReady)

            let old =
                System.Text.Json.Nodes.JsonNode.Parse(File.ReadAllText path)
                |> Option.ofObj
                |> Option.get

            old.AsObject().Remove("automatic_completion") |> ignore
            File.WriteAllText(path, old.ToJsonString())
            let migrated, _ = TaskWorkspaceStore.loadFrom path
            Assert.Equal(StopOrTimeLimit, migrated.CompletionMode)
            Assert.True migrated.Run.IsNone
        finally
            if Directory.Exists directory then
                Directory.Delete(directory, true)

    [<Fact>]
    let retryAndFreshStartRecheckPreviouslyUnavailableModels () =
        let initial = TaskFixtures.ready ContinuousTask
        let id = initial.Workspace.Cards.Head.Id

        let model =
            { initial with
                Operator =
                    { OperatorStateDefaults.empty with
                        Supported = true
                        Stage = OperatorProblem "Completion offline"
                        Intent = Some(StartOperatorTask id) }
                Workspace =
                    { initial.Workspace with
                        MotionReady = ServiceUnavailable "Motion offline"
                        VerifierReady = ServiceUnavailable "Completion offline" } }

        for action in [ OperatorRetry; RequestOperator(StartOperatorTask id) ] do
            let retry, effects = OperatorControls.update action model
            Assert.Equal(CheckingService, retry.Workspace.MotionReady)
            Assert.Equal(CheckingService, retry.Workspace.VerifierReady)
            Assert.True(retry.Operator.Token.IsNone)
            Assert.Single effects |> ignore

            Assert.Contains(
                ProbeOperatorModels(
                    retry.Operator.Request.Value,
                    model.Policy.Endpoint,
                    model.Workspace.VerifierUrl,
                    model.Workspace.VerifierModel,
                    true
                ),
                effects
            )

            let ready, prepared =
                OperatorControls.update
                    (OperatorModelsChecked(
                        retry.Operator.Request.Value,
                        model.Policy.Endpoint,
                        model.Workspace.VerifierUrl,
                        model.Workspace.VerifierModel,
                        ServiceReady,
                        Ok()
                    ))
                    retry

            Assert.Contains(ParkForOperator ready.Operator.Token.Value, prepared)

    [<Fact>]
    let ``Preview only preflight never parks enables or initializes grippers`` () =
        let initial = TaskFixtures.ready ReviewInference

        let initial =
            { initial with
                Operator =
                    { OperatorStateDefaults.empty with
                        Supported = true } }

        let pending, effects =
            OperatorControls.update (RequestOperator(StartOperatorTask initial.Workspace.Cards.Head.Id)) initial

        Assert.Single effects |> ignore

        let reply readiness =
            OperatorModelsChecked(
                pending.Operator.Request.Value,
                initial.Policy.Endpoint,
                initial.Workspace.VerifierUrl,
                initial.Workspace.VerifierModel,
                readiness,
                Ok()
            )

        let rejected, effects =
            OperatorControls.update (reply (ServicePreviewOnly "Cartesian Preview only")) pending

        Assert.Empty effects
        Assert.True rejected.Operator.Token.IsNone
        Assert.True rejected.Operator.Intent.IsNone
        Assert.Equal(initial.Arms, rejected.Arms)
        Assert.Equal(initial.Runtime, rejected.Runtime)
        Assert.Equal(Some "Cartesian Preview only", rejected.Error)

        for stop in [ Work FreezeRobot; ControlStopObserved WindowDeactivated; Disconnect ] do
            let cancelled, _ = OperatorControls.synchronize stop pending
            let late, effects = OperatorControls.update (reply ServiceReady) cancelled
            Assert.Empty effects
            Assert.Equal(cancelled.Operator, late.Operator)

        let replaced =
            { pending with
                Policy =
                    { pending.Policy with
                        Endpoint = "http://127.0.0.1:8012" } }

        let unchanged, effects = OperatorControls.update (reply ServiceReady) replaced
        Assert.Empty effects
        Assert.Equal(replaced.Operator, unchanged.Operator)

    [<Theory>]
    [<InlineData(false)>]
    [<InlineData(true)>]
    let ``Cartesian Start requires negotiated task mode and adapter support before parking`` continuous =
        for mode, supported in [ ReviewInference, true; ReviewInference, false; ContinuousTask, true ] do
            let initial = TaskFixtures.ready mode

            let initial =
                { initial with
                    Operator =
                        { OperatorStateDefaults.empty with
                            Supported = true }
                    Workspace =
                        { initial.Workspace with
                            CartesianSupported = supported
                            SequentialSupported = supported
                            CartesianContinuitySupported = supported } }

            let pending, _ =
                OperatorControls.update (RequestOperator(StartOperatorTask initial.Workspace.Cards.Head.Id)) initial

            let reply =
                OperatorModelsChecked(
                    pending.Operator.Request.Value,
                    initial.Policy.Endpoint,
                    initial.Workspace.VerifierUrl,
                    initial.Workspace.VerifierModel,
                    (if continuous then
                         ServiceCartesianContinuous
                     else
                         ServiceSingleChunk),
                    Ok()
                )

            let next, effects = OperatorControls.update reply pending

            if (continuous || mode = ReviewInference) && supported then
                Assert.Contains(ParkForOperator next.Operator.Token.Value, effects)
            else
                Assert.Empty effects
                Assert.True next.Operator.Token.IsNone

            let canceled, _ = OperatorControls.synchronize (Work FreezeRobot) pending
            let late, effects = OperatorControls.update reply canceled
            Assert.Empty effects
            Assert.Equal(canceled.Operator, late.Operator)

    [<Theory>]
    [<InlineData("")>]
    [<InlineData("  ")>]
    [<InlineData("Pick up the bottle.")>]
    let conditionDefaultsToInstructionWithoutRepeatingIt condition =
        let card =
            { TaskFixtures.card ContinuousTask with
                Instruction = "Pick up the bottle."
                DoneWhen = condition }

        Assert.Equal(card.Instruction, TaskWorkspace.motionPrompt card)
        Assert.Equal(card.Instruction, TaskWorkspace.completionCondition card.Instruction card.DoneWhen)

    let assertCartesianPreviewOnlyControls () =
        let initial = TaskFixtures.ready ReviewInference

        let model =
            { initial with
                Workspace =
                    { initial.Workspace with
                        MotionReady = ServicePreviewOnly "Cartesian Preview only"
                        Draft = "test" } }

        let host = Avalonia.FuncUI.Hosts.HostControl()
        let observation = ObservationPanel(TextBlock(), MotionCanvas())
        let view = WorkspaceView.view model ignore observation
        Avalonia.FuncUI.VirtualDom.VirtualDom.updateRoot (host, None, Some(view :> IView))
        let window = Window(Content = host, Width = 1000., Height = 730.)

        try
            window.Show()
            Dispatcher.UIThread.RunJobs()

            let button name =
                window.GetVisualDescendants()
                |> Seq.pick (function
                    | :? Button as b when b.Name = name -> Some b
                    | _ -> None)

            for name in [ "TaskComposer"; "TaskCondition"; "TaskLimit" ] do
                let field =
                    window.GetVisualDescendants()
                    |> Seq.pick (function
                        | :? TextBox as box when box.Name = name -> Some box
                        | _ -> None)

                Assert.True(field.IsEffectivelyVisible)
                Assert.True(field.IsEnabled)

            Assert.False((button "StartDraft").IsEnabled)
            Assert.True((button "PreviewDraft").IsEnabled)
            Assert.True((button "OpenPosePanel").IsEnabled)
        finally
            window.Close()

    [<Fact>]
    let changingCompletionPreferenceCancelsAPendingStartWithoutAuthorizingMotion () =
        let initial = TaskFixtures.ready ContinuousTask

        let model =
            { initial with
                Operator =
                    { OperatorStateDefaults.empty with
                        Supported = true
                        Stage = OperatorReady ArmsMode
                        Token = Some(Guid.NewGuid())
                        Intent = Some(StartOperatorTask initial.Workspace.Cards.Head.Id) } }

        let changed, _ = TaskState.update (TaskCompletionModeChanged StopOrTimeLimit) model

        let canceled, effects =
            OperatorControls.synchronize (Work(TaskCompletionModeChanged StopOrTimeLimit)) changed

        Assert.True canceled.Operator.Intent.IsNone
        Assert.True canceled.Operator.Token.IsNone
        Assert.Contains(FreezeTaskTransports, effects)

        Assert.DoesNotContain(
            effects,
            function
            | DispatchWorkspace(StartPreparedTask _) -> true
            | _ -> false
        )

    [<Fact>]
    let manualContinuousModelRetryChecksMotionWithoutCallingCompletionService () =
        let initial = TaskFixtures.ready ContinuousTask

        let model =
            { initial with
                Workspace =
                    { initial.Workspace with
                        CompletionMode = StopOrTimeLimit
                        MotionReady = NotChecked
                        VerifierReady = ServiceUnavailable "Optional completion offline" } }

        let after, effects = TaskState.update CheckTaskServices model
        Assert.Equal(CheckingService, after.Workspace.MotionReady)
        Assert.Contains(ProbeTaskMotion model.Policy.Endpoint, effects)

        Assert.DoesNotContain(
            effects,
            function
            | ProbeTaskServices _ -> true
            | _ -> false
        )

        Assert.DoesNotContain(
            effects,
            function
            | SendTaskCommand(_, "task_begin", _) -> true
            | _ -> false
        )


    [<Theory>]
    [<InlineData("")>]
    [<InlineData("unknown")>]
    let jointCorrectionCapabilityMustMatchBeforeOperatorAuthority policy =
        let payload =
            JsonSerializer.Serialize
                {| kind = "task_capabilities"
                   version = 1
                   continuous = true
                   return_to_start = true
                   operator_modes_version = 1
                   bounded_task_prefix_version = 1
                   observation_budget_version = 1
                   joint_target_policy = policy |}

        let after, _ =
            TaskState.update (TaskWireReceived payload) (TaskFixtures.ready ReviewInference)

        Assert.False after.Operator.Supported

    [<Fact>]
    let acceptedTaskPlansExposeCorrectionCountWithoutChangingRawData () =
        let initial = TaskFixtures.started ContinuousTask
        let payload = boundedPlanPayload initial.Workspace.Run.Value.Id

        let corrected =
            payload.Replace(
                "\"fresh_after_hold\":true",
                "\"fresh_after_hold\":true,\"joint_target_policy\":\"range_margin_10pct_v1\",\"joint_correction_count\":2"
            )

        Assert.NotEqual<string>(payload, corrected)
        let after, _ = TaskState.update (TaskWireReceived corrected) initial

        match after.Workspace.Run.Value.Motion with
        | RunningMotion plan -> Assert.Equal(2, plan.JointCorrections)
        | _ -> failwith "Expected accepted corrected plan"

        Assert.Equal(initial.Workspace.ActionChunk, after.Workspace.ActionChunk)

    [<Theory>]
    [<InlineData(-1)>]
    [<InlineData(449)>]
    let invalidJointCorrectionCountFailsClosed count =
        let initial = TaskFixtures.started ContinuousTask
        let payload = boundedPlanPayload initial.Workspace.Run.Value.Id

        let replacement =
            $"\"fresh_after_hold\":true,\"joint_target_policy\":\"range_margin_10pct_v1\",\"joint_correction_count\":{count}"

        let invalid = payload.Replace("\"fresh_after_hold\":true", replacement)
        let after, effects = TaskState.update (TaskWireReceived invalid) initial
        Assert.True after.Workspace.Run.IsNone
        Assert.Contains(FreezeTaskTransports, effects)


    [<Fact>]
    let freshObservationRequestMustMatchTheCurrentlyValidatingChunk () =
        let initial = TaskFixtures.started ContinuousTask
        let id = Guid.NewGuid()

        let run =
            { initial.Workspace.Run.Value with
                Pipeline = ValidatingTask id
                Motion = NoTaskMotion }

        let initial =
            { initial with
                Workspace =
                    { initial.Workspace with
                        Run = Some run } }

        let payload observation =
            JsonSerializer.Serialize
                {| kind = "task_observation_required"
                   run_id = string run.Id
                   observation_id = string observation |}

        let unchanged, effects =
            TaskState.update (TaskWireReceived(payload (Guid.NewGuid()))) initial

        Assert.Equal(initial, unchanged)
        Assert.Empty effects
        let refreshed, effects = TaskState.update (TaskWireReceived(payload id)) initial
        Assert.Equal(NoTaskMotion, refreshed.Workspace.Run.Value.Motion)

        Assert.Contains(
            effects,
            function
            | CaptureTaskObservation(runId, _) -> runId = run.Id
            | _ -> false
        )

        let duplicate, effects = TaskState.update (TaskWireReceived(payload id)) refreshed
        Assert.Equal(refreshed, duplicate)
        Assert.Empty effects

        let stopped =
            { initial with
                Workspace =
                    { initial.Workspace with
                        Run = None
                        Status = WorkspaceFrozen } }

        let afterStop, effects = TaskState.update (TaskWireReceived(payload id)) stopped
        Assert.Equal(stopped, afterStop)
        Assert.Empty effects

    [<Theory>]
    [<InlineData(0, false)>]
    [<InlineData(1, true)>]
    [<InlineData(2, false)>]
    let observationBudgetCapabilityMustMatch version expected =
        let payload =
            JsonSerializer.Serialize
                {| kind = "task_capabilities"
                   version = 1
                   continuous = true
                   return_to_start = true
                   operator_modes_version = 1
                   bounded_task_prefix_version = 1
                   observation_budget_version = version
                   joint_target_policy = TaskWorkspace.JointTargetPolicy |}

        let after, _ =
            TaskState.update (TaskWireReceived payload) (TaskFixtures.ready ReviewInference)

        Assert.Equal(expected, after.Operator.Supported)


module ContinuousInferenceTests =
    let private plannedPayload runId policy count version =
        let plan = TaskFixtures.preview

        JsonSerializer.Serialize
            {| kind = "task_planned"
               run_id = string runId
               automatic = true
               plan =
                {| id = string plan.Id
                   digest = plan.Digest
                   model_id = plan.ModelId
                   duration = plan.Duration
                   preview_rate = plan.Rate
                   preview16 = plan.Joints
                   links = plan.Links
                   table_mode = "measured"
                   workspace =
                    {| height = 0.4
                       near = 0.3
                       far = 0.8
                       right = -0.5
                       left = 0.5 |}
                   task_execution_policy = "bounded_prefix_v1"
                   continuity_version = version
                   fresh_after_hold = false
                   joint_target_policy = policy
                   joint_correction_count = count |} |}

    let private running () =
        let model = TaskFixtures.started ContinuousTask
        let run = model.Workspace.Run.Value

        { model with
            Workspace =
                { model.Workspace with
                    Run =
                        Some
                            { run with
                                Stitching = true
                                Accepted = true
                                Motion = RunningMotion TaskFixtures.preview } } }

    [<Theory>]
    [<InlineData(false)>]
    [<InlineData(true)>]
    let ``Observation gaps reacquire fresh frames without changing motion or authority`` continuous =
        let initial =
            if continuous then
                running ()
            else
                TaskFixtures.started ReviewInference

        let run = initial.Workspace.Run.Value

        let model =
            { initial with
                Workspace =
                    { initial.Workspace with
                        Run =
                            Some
                                { run with
                                    Pipeline = AwaitingTaskObservation "{}"
                                    Accepted = true } } }

        let reply =
            TaskWireReceived(
                JsonSerializer.Serialize
                    {| kind = "task_observation_retry"
                       version = 1
                       run_id = string run.Id
                       reason = "Pose history gap at camera exposure" |}
            )

        let waiting, effects = TaskState.update reply model
        Assert.Empty effects
        Assert.Equal(run.Motion, waiting.Workspace.Run.Value.Motion)
        Assert.Equal(model.Operator, waiting.Operator)

        let at =
            match waiting.Workspace.Run.Value.Pipeline with
            | RetryTaskObservationAt(at, _) -> at
            | other -> failwithf "Expected bounded observation retry, got %A" other

        let duplicate, effects = TaskState.update reply waiting
        Assert.Equal(waiting, duplicate)
        Assert.Empty effects
        let capture, effects = TaskState.update (TaskClock(at + 1L)) waiting

        Assert.Contains(
            effects,
            function
            | CaptureTaskObservation(id, _) -> id = run.Id
            | _ -> false
        )

        Assert.DoesNotContain(FreezeTaskTransports, effects)
        Assert.Equal(run.Motion, capture.Workspace.Run.Value.Motion)

        let expired, _ =
            TaskState.update (TaskClock(run.Started + int64 (float Stopwatch.Frequency * 121.))) waiting

        Assert.True expired.Workspace.Run.IsNone
        Assert.Contains("Pose history gap", expired.Workspace.Notice)
        let frozen, _ = TaskState.update FreezeRobot waiting
        let late, effects = TaskState.update reply frozen
        Assert.Equal(frozen, late)
        Assert.Empty effects

    [<Theory>]
    [<InlineData(false, 0)>]
    [<InlineData(false, 2)>]
    [<InlineData(true, 0)>]
    [<InlineData(true, 448)>]
    let ``Continuous plan correction metadata preserves execution and authority`` successor count =
        let initial = running ()
        let run = initial.Workspace.Run.Value
        let observation = Guid.NewGuid()
        let request = Guid.NewGuid()

        let model =
            { initial with
                Workspace =
                    { initial.Workspace with
                        Run =
                            Some
                                { run with
                                    Motion = if successor then run.Motion else NoTaskMotion
                                    Pipeline = CapturingTask request
                                    Successor = ValidatingSuccessor observation } } }

        let payload =
            System.Text.Json.Nodes.JsonNode.Parse(plannedPayload run.Id TaskWorkspace.JointTargetPolicy count 1)
            |> Option.ofObj
            |> Option.get

        if successor then
            let plan = payload["plan"] |> Option.ofObj |> Option.get
            plan["start_at"] <- System.Text.Json.Nodes.JsonValue.Create 123.

        let accepted, effects =
            TaskState.update (TaskWireReceived(payload.ToJsonString())) model

        Assert.Equal(WorkspaceActive, accepted.Workspace.Status)
        Assert.True(accepted.Workspace.Run.IsSome, accepted.Workspace.Notice)
        Assert.Empty effects
        Assert.True(TaskWorkspace.permitsAuthority true false accepted.Workspace)
        let next = accepted.Workspace.Run.Value
        Assert.Equal(CapturingTask request, next.Pipeline)

        let plan =
            if successor then
                Assert.Equal(run.Motion, next.Motion)

                match next.Successor with
                | ScheduledSuccessor plan -> plan
                | _ -> failwith "Expected scheduled successor"
            else
                Assert.Equal(NoSuccessor, next.Successor)

                match next.Motion with
                | RunningMotion plan -> plan
                | _ -> failwith "Expected running continuous plan"

        Assert.Equal(count, plan.JointCorrections)
        Assert.Equal(ReplaceInMotion, plan.Continuation)
        Assert.Equal(FullPrediction, plan.PredictionExtent)
        Assert.Equal(initial.Workspace.ActionChunk, accepted.Workspace.ActionChunk)

        let rejected =
            JsonSerializer.Serialize
                {| kind = "task_candidate_rejected"
                   run_id = string run.Id
                   observation_id = string observation
                   reason = "Continuous join would skip a gripper reversal" |}

        let continued, effects = TaskState.update (TaskWireReceived rejected) accepted
        Assert.Equal(next.Motion, continued.Workspace.Run.Value.Motion)
        Assert.Equal(CapturingTask request, continued.Workspace.Run.Value.Pipeline)
        Assert.Equal(WorkspaceActive, continued.Workspace.Status)
        Assert.True(TaskWorkspace.permitsAuthority true false continued.Workspace)
        Assert.Empty effects

    [<Theory>]
    [<InlineData("unknown", 0, 1)>]
    [<InlineData("range_margin_10pct_v1", -1, 1)>]
    [<InlineData("range_margin_10pct_v1", 449, 1)>]
    [<InlineData("range_margin_10pct_v1", 0, 2)>]
    let ``Invalid continuous correction contracts still stop explicitly`` policy count version =
        let model = running ()
        let payload = plannedPayload model.Workspace.Run.Value.Id policy count version
        let rejected, effects = TaskState.update (TaskWireReceived payload) model
        Assert.True rejected.Workspace.Run.IsNone
        Assert.Contains(FreezeTaskTransports, effects)

    [<Fact>]
    let ``Negotiated desktop predictions submit locally instead of sending task_predict`` () =
        let initial = running ()
        let run = initial.Workspace.Run.Value
        let observation = Guid.NewGuid()
        let state = List.replicate 16 0.
        let actions = List.replicate 32 state

        let model =
            { initial with
                Workspace =
                    { initial.Workspace with
                        Run =
                            Some
                                { run with
                                    Pipeline = PredictingTask(observation, "{}", Stopwatch.GetTimestamp()) } } }

        let updated, effects =
            TaskState.update (DesktopTaskInferenceReady(run.Id, observation, 1., Ok(state, actions))) model

        Assert.Equal(SubmittingPrediction observation, updated.Workspace.Run.Value.Pipeline)

        match effects with
        | [ SubmitDesktopTask(id, observed, generation, rows, _, seconds) ] ->
            Assert.Equal(run.Id, id)
            Assert.Equal(observation, observed)
            Assert.Equal(run.Generation, generation)
            Assert.Equal<float list list>(actions, rows)
            Assert.Equal(1., seconds)
        | _ -> failwithf "Expected only a desktop submission, got %A" effects

    [<Fact>]
    let ``Cartesian continuous predictions retain the envelope and ignore late replies`` () =
        let initial = running ()
        let run = initial.Workspace.Run.Value
        let observation = Guid.NewGuid()

        let prediction =
            { InputState = List.replicate 20 0.
              Actions = List.replicate 32 (List.replicate 20 0.)
              Cartesian = Some(JsonSerializer.SerializeToElement {| observation_id = string observation |}) }

        let model =
            { initial with
                Workspace =
                    { initial.Workspace with
                        MotionReady = ServiceCartesianContinuous
                        CartesianContinuitySupported = true
                        Run =
                            Some
                                { run with
                                    Pipeline = PredictingTask(observation, "{}", Stopwatch.GetTimestamp()) } } }

        let reply = CartesianTaskInferenceReady(run.Id, observation, 1., Ok prediction)
        let updated, effects = TaskState.update reply model
        Assert.Equal(SubmittingPrediction observation, updated.Workspace.Run.Value.Pipeline)

        match effects with
        | [ SubmitCartesianTask(id, observed, _, actual, _, _) ] ->
            Assert.Equal(run.Id, id)
            Assert.Equal(observation, observed)
            Assert.Equal(prediction, actual)
        | _ -> failwithf "Expected a Cartesian desktop submission, got %A" effects

        let late, effects = TaskState.update reply updated
        Assert.Equal(updated, late)
        Assert.Empty effects
        let frozen, _ = TaskState.update FreezeRobot model
        let late, effects = TaskState.update reply frozen
        Assert.Equal(frozen, late)
        Assert.Empty effects

    [<Fact>]
    let ``Axol task requires workstation clearance before sending targets`` () =
        let initial = running ()
        let run = initial.Workspace.Run.Value
        let observation = Guid.NewGuid()

        let tool x jaw =
            [ x; 0.; 0.; 1.; 0.; 0.; 0.; 1.; 0.; jaw ]

        let model =
            { initial with
                Operator =
                    { initial.Operator with
                        JetsonNamedPoses = true }
                Workspace =
                    { initial.Workspace with
                        MotionReady = ServiceCartesianContinuous
                        CartesianContinuitySupported = true
                        Run =
                            Some
                                { run with
                                    Pipeline = PredictingTask(observation, "{}", Stopwatch.GetTimestamp()) } } }

        let prediction =
            { InputState = tool 0.2 0.5 @ tool -0.2 0.5
              Actions = List.replicate 32 (tool 0.01 0.4 @ tool -0.02 0.6)
              Cartesian = Some(JsonSerializer.SerializeToElement {| observation_id = string observation |}) }

        let _, effects =
            TaskState.update (CartesianTaskInferenceReady(run.Id, observation, 1., Ok prediction)) model

        match effects with
        | [ SubmitCartesianTask(id, observed, _, actual, _, _) ] ->
            Assert.Equal(run.Id, id)
            Assert.Equal(observation, observed)
            Assert.Equal(prediction, actual)
        | _ -> failwithf "Expected workstation clearance, got %A" effects

    [<Fact>]
    let ``Prediction acknowledgement starts another capture while validation and motion survive`` () =
        let initial = running ()
        let run = initial.Workspace.Run.Value
        let observation = Guid.NewGuid()
        let validation = Guid.NewGuid()

        let model =
            { initial with
                Workspace =
                    { initial.Workspace with
                        Run =
                            Some
                                { run with
                                    Pipeline = SubmittingPrediction observation
                                    Successor = ValidatingSuccessor validation } } }

        let message id =
            TaskWireReceived(
                JsonSerializer.Serialize
                    {| kind = "task_prediction_received"
                       run_id = string run.Id
                       observation_id = string id |}
            )

        let stale, effects = TaskState.update (message (Guid.NewGuid())) model
        Assert.Equal(model, stale)
        Assert.Empty effects
        let next, effects = TaskState.update (message observation) model
        Assert.Equal(run.Motion, next.Workspace.Run.Value.Motion)
        Assert.Equal(ValidatingSuccessor validation, next.Workspace.Run.Value.Successor)

        Assert.Contains(
            effects,
            function
            | CaptureTaskObservation _ -> true
            | _ -> false
        )

        let repeated, effects = TaskState.update (message observation) next
        Assert.Equal(next, repeated)
        Assert.Empty effects

    [<Fact>]
    let ``A handoff changes execution without resetting an in-flight inference`` () =
        let initial = running ()
        let run = initial.Workspace.Run.Value

        let successor =
            { TaskFixtures.preview with
                Id = Guid.NewGuid() }

        let request = Guid.NewGuid()

        let model =
            { initial with
                Workspace =
                    { initial.Workspace with
                        Run =
                            Some
                                { run with
                                    Pipeline = CapturingTask request
                                    Successor = ScheduledSuccessor successor } } }

        let wire =
            TaskWireReceived(
                JsonSerializer.Serialize
                    {| kind = "task_replaced"
                       run_id = string run.Id
                       plan_id = string successor.Id |}
            )

        let next, effects = TaskState.update wire model
        Assert.Equal(CapturingTask request, next.Workspace.Run.Value.Pipeline)
        Assert.Equal(RunningMotion successor, next.Workspace.Run.Value.Motion)
        Assert.Equal(NoSuccessor, next.Workspace.Run.Value.Successor)
        Assert.Empty effects

    [<Theory>]
    [<InlineData(true)>]
    [<InlineData(false)>]
    let ``Three stationary streaming rejections respect the operator guard`` enabled =
        let initial = running ()
        let run = initial.Workspace.Run.Value
        let observation = Guid.NewGuid()

        let model =
            { initial with
                Workspace =
                    { initial.Workspace with
                        ProgressGuards =
                            { initial.Workspace.ProgressGuards with
                                Rejections = enabled }
                        Run =
                            Some
                                { run with
                                    Motion = NoTaskMotion
                                    PlanningRejections = 2
                                    Successor = ValidatingSuccessor observation } } }

        let payload =
            JsonSerializer.Serialize
                {| kind = "task_candidate_rejected"
                   run_id = string run.Id
                   observation_id = string observation
                   reason = "left Cartesian IK failed at row 28" |}

        let next, effects = TaskState.update (TaskWireReceived payload) model
        Assert.Equal(enabled, next.Workspace.Run.IsNone)
        Assert.Equal(enabled, List.contains FreezeTaskTransports effects)
        Assert.Contains("row 28", next.Workspace.Notice)

    [<Fact>]
    let ``A rejected candidate retains the active trajectory and inference`` () =
        let initial = running ()
        let run = initial.Workspace.Run.Value
        let observation = Guid.NewGuid()
        let request = Guid.NewGuid()

        let model =
            { initial with
                Workspace =
                    { initial.Workspace with
                        Run =
                            Some
                                { run with
                                    Pipeline = CapturingTask request
                                    Successor = ValidatingSuccessor observation } } }

        let wire =
            TaskWireReceived(
                JsonSerializer.Serialize
                    {| kind = "task_candidate_rejected"
                       run_id = string run.Id
                       observation_id = string observation
                       reason = "missed horizon" |}
            )

        let next, effects = TaskState.update wire model
        Assert.Equal(run.Motion, next.Workspace.Run.Value.Motion)
        Assert.Equal(CapturingTask request, next.Workspace.Run.Value.Pipeline)
        Assert.Equal(WorkspaceActive, next.Workspace.Status)
        Assert.Contains("missed horizon", next.Workspace.Notice)
        Assert.Empty effects


    [<Fact>]
    let ``Transient inference failure keeps motion and retries without a new Start`` () =
        let initial = running ()
        let run = initial.Workspace.Run.Value
        let observation = Guid.NewGuid()

        let model =
            { initial with
                Workspace =
                    { initial.Workspace with
                        Run =
                            Some
                                { run with
                                    Pipeline = PredictingTask(observation, "{}", Stopwatch.GetTimestamp()) } } }

        let waiting, effects =
            TaskState.update (TaskInferenceReady(run.Id, observation, 1., Error "temporary model failure")) model

        Assert.Empty effects
        Assert.Equal(run.Motion, waiting.Workspace.Run.Value.Motion)
        Assert.Equal(WorkspaceActive, waiting.Workspace.Status)

        match waiting.Workspace.Run.Value.Pipeline with
        | RetryPredictionAt at ->
            let retry, effects = TaskState.update (TaskClock(at + 1L)) waiting
            Assert.Equal(run.Motion, retry.Workspace.Run.Value.Motion)

            Assert.Contains(
                effects,
                function
                | CaptureTaskObservation _ -> true
                | _ -> false
            )

            Assert.DoesNotContain(
                effects,
                function
                | SendTaskCommand(_, "task_begin", _) -> true
                | _ -> false
            )
        | _ -> failwith "Expected bounded inference retry"


    [<Fact>]
    let sequentialPlanningRejectionWakesForFreshCapture () =
        let initial = TaskFixtures.started ReviewInference
        let id = Guid.NewGuid()

        let run =
            { initial.Workspace.Run.Value with
                Strategy = ObserveMoveHold
                Stitching = false
                Pipeline = ValidatingTask id
                Motion = NoTaskMotion }

        let initial =
            { initial with
                Workspace =
                    { initial.Workspace with
                        Run = Some run } }

        let reason = "Desktop task planning failed. Cosmos row 0: insufficient clearance"

        let waiting, _ =
            TaskState.update (DesktopTaskSubmissionFinished(run.Id, id, Error reason)) initial

        Assert.Contains(waiting.ArmJournal, fun entry -> entry.Contains(reason))

        let deadline =
            TaskDeadlines.pending waiting.Workspace
            |> List.find (fun (_, kind) -> kind = ObservationRetry)
            |> fst

        let _, effects = TaskState.update (ScheduledTaskWake(run.Id, deadline + 1L)) waiting

        Assert.Contains(
            effects,
            function
            | CaptureTaskObservation(r, _) -> r = run.Id
            | _ -> false
        )

        let _, stale =
            TaskState.update (ScheduledTaskWake(Guid.NewGuid(), deadline + 1L)) waiting

        Assert.Empty stale

module PoseDispatchTests =
    let private preparing () =
        let initial = TaskFixtures.ready ReviewInference

        let initial =
            { initial with
                Operator =
                    { OperatorStateDefaults.empty with
                        Supported = true } }

        let parked, _ =
            OperatorControls.update (RequestOperator(MoveOperatorPose Axol.Motion.TableReady)) initial

        let token = parked.Operator.Token.Value

        let model, _ =
            OperatorControls.update (OperatorParked(token, Ok initial.Runtime.Robot.Value)) parked

        let wire =
            JsonSerializer.Serialize
                {| kind = "task_operator"
                   version = 1
                   token = string token
                   stage = "ready"
                   mode = "arms"
                   grippers_initialized = false |}

        model, wire

    [<Fact>]
    let ``Table ready preparation dispatches exactly one pose request across synchronization`` () =
        let model, wire = preparing ()
        let dispatched, effects = OperatorControls.update (OperatorWire wire) model

        let current, synchronization =
            OperatorControls.synchronize (PolicyDataReceived wire) dispatched

        let poses =
            effects @ synchronization
            |> List.filter (function
                | SendTaskCommand(_, "task_operator_pose", _) -> true
                | _ -> false)

        Assert.Single poses |> ignore
        Assert.Equal(dispatched.Operator.Request, current.Operator.Request)
        Assert.True(current.Operator.Request.IsSome)

        for message in
            [ Work(TaskClock(Stopwatch.GetTimestamp()))
              ControlsSampled(current.Runtime, current.Arms) ] do
            let stable, effects = OperatorControls.synchronize message current
            Assert.Empty effects
            Assert.Equal(current.Operator.Request, stable.Operator.Request)

    [<Fact>]
    let ``Duplicate ready receipt cannot replace an in-flight pose or retry a cancelled move`` () =
        let model, wire = preparing ()
        let dispatched, _ = OperatorControls.update (OperatorWire wire) model
        let duplicate, effects = OperatorControls.update (OperatorWire wire) dispatched
        Assert.Empty effects
        Assert.Equal(dispatched, duplicate)
        let cancelled, _ = OperatorControls.synchronize (Work FreezeRobot) dispatched
        let stale, effects = OperatorControls.update (OperatorWire wire) cancelled
        Assert.Empty effects
        Assert.Equal(cancelled, stale)

    [<Fact>]
    let ``Preview with a retained pose intent cannot issue a movement request`` () =
        let model, wire = preparing ()
        let dispatched, _ = OperatorControls.update (OperatorWire wire) model

        let preview, effects =
            OperatorControls.update (RequestOperator(PreviewOperatorPose Axol.Motion.TableReady)) dispatched

        let _, synchronized =
            OperatorControls.synchronize (Work(TaskClock(Stopwatch.GetTimestamp()))) preview

        Assert.Single effects |> ignore

        Assert.DoesNotContain(
            effects @ synchronized,
            function
            | SendTaskCommand(_, "task_operator_pose", _) -> true
            | _ -> false
        )

module PoseTrackingDiagnosticsTests =
    [<Fact>]
    let ``Pose tracking diagnostics survive revoked operator authority without starting motion`` () =
        let initial = TaskFixtures.ready ReviewInference

        let payload =
            JsonSerializer.Serialize
                {| kind = "task_motion_diagnostics"
                   diagnostics =
                    [ {| kind = "joint_tracking_failure"
                         joint = "right_wrist_3"
                         error_deg = 2.04
                         measured_deg = -6.0
                         target_deg = -8.04
                         feedback_age_ms = 22.0 |} ] |}

        for initial in [ initial; TaskFixtures.started ContinuousTask ] do
            let after, effects = TaskState.update (TaskWireReceived payload) initial
            Assert.Empty effects
            Assert.Equal(initial.Operator, after.Operator)
            Assert.Equal(initial.Workspace.Run, after.Workspace.Run)
            Assert.Equal(initial.Workspace.Status, after.Workspace.Status)
            Assert.Equal(initial.Workspace.Notice, after.Workspace.Notice)
            Assert.Single after.Workspace.TaskDiagnostics |> ignore
            Assert.Contains("right_wrist_3", ControllerState.armDiagnostics after)

module PoseAuthorityDiagnosticsTests =
    [<Fact>]
    let ``Current pose failures retain authority details and stale session failures are ignored`` () =
        let token = Guid.NewGuid()
        let initial = TaskFixtures.ready ReviewInference

        let initial =
            { initial with
                Operator =
                    { OperatorStateDefaults.empty with
                        Supported = true
                        Token = Some token
                        Stage = OperatorReady ArmsMode } }

        let wire id =
            JsonSerializer.Serialize
                {| kind = "task_operator"
                   token = string id
                   stage = "failed"
                   reason = "UI authority snapshot stale: 140.0 ms exceeds 100 ms"
                   diagnostics =
                    [ {| kind = "authority_packet"
                         ui_age_ms = 140.0 |} ] |}

        let stale, staleEffects =
            OperatorControls.update (OperatorWire(wire (Guid.NewGuid()))) initial

        Assert.Equal(initial, stale)
        Assert.Empty staleEffects
        let failed, effects = OperatorControls.update (OperatorWire(wire token)) initial
        Assert.Empty effects
        Assert.Contains("UI authority snapshot stale", failed.Operator.Notice)
        Assert.Single failed.Workspace.TaskDiagnostics |> ignore
        Assert.Contains("ui_age_ms", ControllerState.armDiagnostics failed)

    [<Fact>]
    let ``A rejected arm preparation reports clearance with a null request ID`` () =
        let token = Guid.NewGuid()
        let initial = TaskFixtures.ready ReviewInference

        let preparing =
            { initial with
                Operator =
                    { OperatorStateDefaults.empty with
                        Token = Some token
                        Stage = OperatorPreparing ArmsMode
                        Intent = Some(StartOperatorTask(Guid.NewGuid())) } }

        let reason =
            "Gripper surface clearance: left_finger_1 reaches 0.5726 m; requires 0.5900 m"

        let wire =
            JsonSerializer.Serialize
                {| kind = "task_operator"
                   token = token
                   stage = "failed"
                   reason = reason
                   request_id = (null: string | null) |}

        let stopped, effects = OperatorControls.update (OperatorWire wire) preparing
        Assert.Equal(OperatorProblem reason, stopped.Operator.Stage)
        Assert.Equal(Some reason, stopped.Error)
        Assert.Equal(None, stopped.Operator.Intent)
        Assert.Empty effects

        let pending =
            { preparing with
                Operator =
                    { preparing.Operator with
                        Request = Some(Guid.NewGuid()) } }

        let stale, effects = OperatorControls.update (OperatorWire wire) pending
        Assert.Equal(pending, stale)
        Assert.Empty effects

module OperatorArmDisconnectTests =

    [<Fact>]
    let armsTabNavigatesReadonlyAndParksActiveWheels () =
        let ready = TaskFixtures.ready ReviewInference

        let readOnly =
            { ready with
                Workspace =
                    { ready.Workspace with
                        Page = SetupPage }
                Operator =
                    { ready.Operator with
                        Stage = OperatorInactive }
                Arms =
                    ArmsConnected
                        { ready.Arms.Telemetry.Value with
                            Phase = ReadOnlyArms
                            Enabled = false } }

        match WorkspaceView.tabMessage readOnly TasksPage with
        | Work(SelectWorkspacePage TasksPage) -> ()
        | other -> failwithf "Read-only navigation sent an operator command: %A" other

        let wheels =
            { readOnly with
                Operator =
                    { readOnly.Operator with
                        Stage = OperatorReady WheelsMode }
                Arms =
                    ArmsConnected
                        { readOnly.Arms.Telemetry.Value with
                            Phase = OperatorWheelHold
                            Enabled = true } }

        match WorkspaceView.tabMessage wheels TasksPage with
        | Work(SelectWorkspacePage TasksPage) -> ()
        | other -> failwithf "Task navigation sent a mode command: %A" other

        let pending =
            { readOnly with
                Operator =
                    { readOnly.Operator with
                        Stage = OperatorPreparing WheelsMode } }

        match WorkspaceView.tabMessage pending TasksPage with
        | Work(SelectWorkspacePage TasksPage) -> ()
        | other -> failwithf "Task navigation sent a mode command: %A" other

    [<Theory>]
    [<InlineData(false)>]
    [<InlineData(true)>]
    let ``arm loss ends moving status and notifies once for sampled and direct telemetry`` direct =
        let initial = TaskFixtures.ready ReviewInference

        let moving =
            { initial with
                Operator =
                    { OperatorStateDefaults.empty with
                        Supported = true
                        Stage = OperatorReady ArmsMode
                        Token = Some(Guid.NewGuid())
                        Notice = "Moving…" } }

        let reason =
            "Arm acknowledgement timed out after 750 ms for ArmStatus during MovingArms"

        let snapshot = ArmsOffline reason

        let message =
            if direct then
                ArmsChanged snapshot
            else
                ControlsSampled(initial.Runtime, snapshot)

        let observed, _ = ControllerState.updateCore message moving
        let stopped, effects = OperatorControls.synchronize message observed
        Assert.True(stopped.Operator.Token.IsNone)
        Assert.True(stopped.Operator.Intent.IsNone)
        Assert.True(stopped.Operator.Request.IsNone)
        Assert.False(stopped.Operator.Supported)
        Assert.Equal(Some reason, stopped.Error)
        Assert.DoesNotContain("Moving", stopped.Operator.Notice)
        Assert.False(stopped.Workspace.RobotReady)
        Assert.Equal<WorkspaceEffect list>([ FreezeTaskTransports ], effects)

        let errors =
            ControllerNotifications.transition message moving stopped
            |> List.choose (function
                | ErrorNotification value -> Some value
                | _ -> None)

        Assert.Single errors |> ignore
        Assert.Equal(reason, errors.Head.Message)
        Assert.Equal(Some SetupPage, errors.Head.Page)
        let repeated, repeatedEffects = OperatorControls.synchronize message stopped
        Assert.Equal(stopped, repeated)
        Assert.Empty repeatedEffects
        Assert.Empty(ControllerNotifications.transition message stopped repeated)

    [<Fact>]
    let ``pose actions need an online idle arm channel but selecting a destination grants no authority`` () =
        let ready = TaskFixtures.ready ReviewInference
        Assert.True(OperatorControls.poseActionsAvailable ready)

        for snapshot in [ ArmsOffline "750 ms timeout"; ArmsConnecting ] do
            let offline = { ready with Arms = snapshot }
            Assert.False(OperatorControls.poseActionsAvailable offline)

            let failed, effects =
                OperatorControls.update (RequestOperator(MoveOperatorPose Axol.Motion.TableReady)) offline

            Assert.True(failed.Operator.Token.IsNone)
            Assert.True(failed.Operator.Intent.IsNone)
            Assert.Equal<WorkspaceEffect list>([ FreezeTaskTransports ], effects)

        for phase in [ MovingArms; PlanningArms; EnablingArms ] do
            let busy =
                { ready with
                    Arms =
                        ArmsConnected
                            { ready.Arms.Telemetry.Value with
                                Phase = phase } }

            Assert.False(OperatorControls.poseActionsAvailable busy)

        for phase, fault in [ FaultedArms, Some "SDK mode lost"; HoldingArms, Some "SDK fault" ] do
            let faulted =
                { ready with
                    Arms =
                        ArmsConnected
                            { ready.Arms.Telemetry.Value with
                                Phase = phase
                                Fault = fault } }

            Assert.False(OperatorControls.poseActionsAvailable faulted)

            for intent in
                [ MoveOperatorPose Axol.Motion.TableReady
                  PreviewOperatorPose Axol.Motion.TableReady ] do
                let rejected, effects = OperatorControls.update (RequestOperator intent) faulted
                Assert.True(rejected.Operator.Intent.IsNone)
                Assert.True(rejected.Operator.Request.IsNone)

                Assert.DoesNotContain(
                    effects,
                    fun effect ->
                        match effect with
                        | SendTaskCommand _ -> true
                        | _ -> false
                )

        let selected, effects =
            ControllerState.updateCore (PoseControls(SelectDefaultPose Axol.Motion.TableReady)) ready

        Assert.Empty effects
        Assert.Equal(ready.Operator, selected.Operator)

    [<Fact>]
    let ``late pose completion cannot restore an arm authority cleared by a sampled disconnect`` () =
        let ready = TaskFixtures.ready ReviewInference
        let token = Guid.NewGuid()

        let moving =
            { ready with
                Operator =
                    { OperatorStateDefaults.empty with
                        Supported = true
                        Stage = OperatorReady ArmsMode
                        Token = Some token
                        Notice = "Moving…" } }

        let message = ControlsSampled(ready.Runtime, ArmsOffline "750 ms timeout")
        let observed, _ = ControllerState.updateCore message moving
        let stopped, _ = OperatorControls.synchronize message observed

        let wire =
            JsonSerializer.Serialize
                {| kind = "task_operator"
                   stage = "pose_complete"
                   token = string token |}

        let late, effects = OperatorControls.update (OperatorWire wire) stopped
        Assert.Equal(stopped, late)
        Assert.Empty effects


    [<Theory>]
    [<InlineData(false)>]
    [<InlineData(true)>]
    let ``annotated pose movement ends on held telemetry and notifies a tracking stop`` reached =
        let initial = TaskFixtures.ready ReviewInference
        let token = Guid.NewGuid()

        let moving =
            { initial with
                Operator =
                    { OperatorStateDefaults.empty with
                        Supported = true
                        Stage = OperatorReady ArmsMode
                        Token = Some token
                        Notice = "Moving… · lowest target surface 0.600 m" } }

        let reason =
            if reached then
                "Target reached; holding (max error 0.28°)"
            else
                "Preparation joint tracking error exceeds two degrees: right_elbow 2.00 deg"

        let telemetry =
            { initial.Arms.Telemetry.Value with
                Reason = reason }

        let message = ArmsChanged(ArmsConnected telemetry)
        let observed, _ = ControllerState.updateCore message moving
        let stopped, effects = OperatorControls.synchronize message observed
        Assert.Empty effects
        Assert.False(stopped.Operator.Notice.StartsWith("Moving", StringComparison.Ordinal))
        Assert.Equal((if reached then Some token else None), stopped.Operator.Token)
        Assert.Equal((if reached then None else Some reason), stopped.Error)
        Assert.True(stopped.Operator.Intent.IsNone && stopped.Operator.Request.IsNone)

        let errors =
            ControllerNotifications.transition message moving stopped
            |> List.choose (function
                | ErrorNotification item -> Some item
                | _ -> None)

        Assert.Equal((if reached then 0 else 1), errors.Length)
        let again, _ = OperatorControls.synchronize message stopped
        Assert.Equal(stopped, again)
        Assert.Empty(ControllerNotifications.transition message stopped again)


module FingertipFloorUiTests =
    [<Fact>]
    let floorPreferenceRestoresWithoutAuthorityAndOldFilesDefaultOff () =
        let path =
            Path.Combine(Path.GetTempPath(), "Axol-tip-floor-" + Guid.NewGuid().ToString("N"), "tasks.json")

        try
            let model = TaskFixtures.ready ReviewInference

            TaskWorkspaceStore.saveTo
                path
                { model.Workspace with
                    TipHeightEnabled = true
                    TipHeightSupported = true }
                { model.Policy with
                    TableHeight = "0.51" }

            let loaded, policy = TaskWorkspaceStore.loadFrom path
            Assert.True loaded.TipHeightEnabled
            Assert.False loaded.TipHeightSupported
            Assert.True loaded.Run.IsNone
            Assert.Equal(Ok(Some 0.51), TaskWorkspace.minimumTipHeight loaded policy)

            let old =
                (System.Text.Json.Nodes.JsonNode.Parse(File.ReadAllText path)
                 |> Option.ofObj
                 |> Option.get)
                    .AsObject()

            old.Remove("minimum_tip_height_enabled") |> ignore
            File.WriteAllText(path, old.ToJsonString())
            let loaded, _ = TaskWorkspaceStore.loadFrom path
            Assert.False loaded.TipHeightEnabled
        finally
            let directory = Path.GetDirectoryName path |> Option.ofObj |> Option.get

            if Directory.Exists directory then
                Directory.Delete(directory, true)

    [<Fact>]
    let heightOnlyWorksWithoutFootprintAndRejectsMalformedValues () =
        let enabled =
            { TaskWorkspace.empty with
                TipHeightEnabled = true }

        let policy =
            { PolicyTrial.empty with
                TableHeight = "0.51"
                TableFootprint = "" }

        Assert.Equal(Ok(Some 0.51), TaskWorkspace.minimumTipHeight enabled policy)

        for invalid in [ ""; "NaN"; "Infinity"; "-1"; "2"; "oops" ] do
            Assert.True(
                TaskWorkspace.minimumTipHeight enabled { policy with TableHeight = invalid }
                |> Result.isError
            )

        Assert.Equal(
            Ok None,
            TaskWorkspace.minimumTipHeight
                { enabled with
                    TipHeightEnabled = false }
                { policy with TableHeight = "oops" }
        )

    [<Fact>]
    let floorSelectionCannotEnableOrMoveAndRejectsOldAdapter () =
        let model = TaskFixtures.ready ReviewInference
        let selected, effects = TaskState.update (TipHeightEnabledChanged true) model
        Assert.True selected.Workspace.TipHeightEnabled
        Assert.Equal<WorkspaceEffect list>([ SaveTaskWorkspace ], effects)

        let rejected, effects =
            OperatorControls.update (RequestOperator(MoveOperatorPose Axol.Motion.TableReady)) selected

        Assert.Empty effects
        Assert.Contains("matching updated adapter", rejected.Operator.Notice)
        Assert.True rejected.Operator.Token.IsNone

    [<Fact>]
    let explicitPoseRequestBindsTheConfiguredFloorAndVersion () =
        let initial = TaskFixtures.ready ReviewInference

        let model =
            { initial with
                Operator =
                    { initial.Operator with
                        RetractionSupported = true }
                Workspace =
                    { initial.Workspace with
                        TipHeightEnabled = true
                        TipHeightSupported = true }
                Policy =
                    { initial.Policy with
                        TableHeight = "0.51"
                        TableFootprint = "" } }

        let _, effects =
            OperatorControls.update (RequestOperator(PreviewOperatorPose Axol.Motion.TableReady)) model

        let payload =
            effects
            |> List.pick (function
                | SendTaskCommand(_, "task_operator_preview", data) -> Some data
                | _ -> None)

        use parsed = JsonDocument.Parse payload
        Assert.Equal(0.51, parsed.RootElement.GetProperty("minimum_tip_height").GetDouble())
        Assert.Equal(Axol.Motion.SurfacePolicy.Version, parsed.RootElement.GetProperty("tip_height_version").GetInt32())

    [<Fact>]
    let startingATaskBindsTheFloorAndSettingsChangesDiscardItsIntent () =
        let initial = TaskFixtures.ready ReviewInference

        let model =
            { initial with
                Workspace =
                    { initial.Workspace with
                        TipHeightEnabled = true
                        TipHeightSupported = true }
                Policy =
                    { initial.Policy with
                        TableHeight = "0.51" } }

        let started, effects = TaskState.update StartTaskFlow model
        Assert.Equal(Some 0.51, started.Workspace.Run.Value.MinimumTipHeight)

        let payload =
            effects
            |> List.pick (function
                | SendTaskCommand(_, "task_begin", data) -> Some data
                | _ -> None)

        use parsed = JsonDocument.Parse payload
        Assert.Equal(0.51, parsed.RootElement.GetProperty("minimum_tip_height").GetDouble())

        let stopped, _ =
            TaskState.observeLegacy
                (PolicyTableHeightChanged "0.52")
                started
                { started with
                    Policy =
                        { started.Policy with
                            TableHeight = "0.52" } }

        Assert.True stopped.Workspace.Run.IsNone


module FingertipFloorFailureTests =
    [<Fact>]
    let rejectedReadonlyPreviewClearsPendingRequestAndLatePreviewCannotRestoreIt () =
        let initial = TaskFixtures.ready ReviewInference

        let model =
            { initial with
                Operator =
                    { initial.Operator with
                        RetractionSupported = true }
                Workspace =
                    { initial.Workspace with
                        TipHeightEnabled = true
                        TipHeightSupported = true }
                Policy =
                    { initial.Policy with
                        TableHeight = "0.51" } }

        let requested, _ =
            OperatorControls.update (RequestOperator(PreviewOperatorPose Axol.Motion.TableReady)) model

        let request = requested.Operator.Request.Value

        let reason =
            "Fingertip height: left_finger_1 center 0.452 m is below the 0.510 m minimum"

        let failed, effects =
            OperatorControls.update (OperatorTransportFailed(request, reason)) requested

        Assert.Empty effects
        Assert.True failed.Operator.Request.IsNone
        Assert.True failed.Operator.Intent.IsNone
        Assert.True(OperatorControls.poseActionsAvailable failed)
        Assert.Equal(Some reason, failed.Error)

        let late =
            JsonSerializer.Serialize
                {| kind = "task_operator"
                   version = 1
                   stage = "pose_preview"
                   token = ""
                   request_id = string request |}

        let unchanged, effects = OperatorControls.update (OperatorWire late) failed
        Assert.Equal(failed, unchanged)
        Assert.Empty effects


module SurfaceGuardUiTests =
    [<Fact>]
    let ``Clearance changes invalidate previews without fabricating authority`` () =
        let model = TaskFixtures.ready ReviewInference

        let preview =
            { TrainingReadyPose.visualization Guid.Empty with
                SurfaceAudit =
                    Some
                        { FirstStep = Some 18
                          Part = "left_finger_1"
                          Height = 0.4373
                          Minimum = 0.461
                          Status = "Low" } }

        let model =
            { model with
                Workspace =
                    { model.Workspace with
                        Visualization = VisualizationReady preview
                        PreviewPlaying = true } }

        let changed, effects = TaskState.update (TipHeightEnabledChanged true) model
        Assert.Equal(NoVisualization, changed.Workspace.Visualization)
        Assert.False changed.Workspace.PreviewPlaying
        Assert.True(changed.Workspace.Run.IsNone)

        Assert.DoesNotContain(
            effects,
            fun effect ->
                match effect with
                | SendTaskCommand(_, kind, _) -> kind <> "task_visualize_cancel"
                | _ -> false
        )


    [<Fact>]
    let ``Guarded preview cannot silently use an old adapter or invalid height`` () =
        let ready = TaskFixtures.ready ReviewInference

        for supported, height, expected in [ false, "0.451", "matching adapter"; true, "invalid", "tabletop estimate" ] do
            let model =
                { ready with
                    Workspace =
                        { ready.Workspace with
                            TipHeightEnabled = true
                            TipHeightSupported = supported }
                    Policy =
                        { ready.Policy with
                            TableHeight = height } }

            let changed, effects =
                TaskState.update (VisualizeTask model.Workspace.Cards.Head.Id) model

            match changed.Workspace.Visualization with
            | VisualizationError message -> Assert.Contains(expected, message)
            | other -> failwithf "Expected explicit preview rejection, got %A" other

            Assert.DoesNotContain(
                effects,
                fun effect ->
                    match effect with
                    | CaptureVisualization _ -> true
                    | _ -> false
            )


module PoseFailureDetailsTests =
    [<Fact>]
    let ``Pose failure Details opens diagnostics without commanding motion`` () =
        let ready = TaskFixtures.ready ReviewInference

        let model =
            { ready with
                PosePanel = { ready.PosePanel with IsOpen = true } }

        let changed, effects = OperatorControls.update OpenOperatorDetails model
        Assert.False changed.PosePanel.IsOpen
        Assert.Equal(SetupPage, changed.Workspace.Page)
        Assert.Contains("OperatorDiagnostics", changed.PosePanel.Expanded)
        Assert.Empty effects


module SurfaceRecoveryUiTests =
    let ready () =
        let m = TaskFixtures.ready ReviewInference

        { m with
            Operator =
                { m.Operator with
                    RecoverySupported = true
                    Supported = true }
            Workspace =
                { m.Workspace with
                    TipHeightEnabled = true
                    TipHeightSupported = true }
            Policy = { m.Policy with TableHeight = "0.451" } }

    [<Fact>]
    let ``Recovery preview never parks enables or starts movement`` () =
        let m = ready ()
        let _, effects = OperatorControls.update (RequestOperator(LiftForClearance false)) m
        Assert.Single effects |> ignore

        match effects.Head with
        | SendTaskCommand(_, kind, raw) ->
            Assert.Equal("task_operator_preview", kind)
            use doc = JsonDocument.Parse raw
            Assert.Equal("lift_clear", doc.RootElement.GetProperty("destination").GetString())

            Assert.Equal(
                Axol.Motion.SurfaceRecovery.policy,
                doc.RootElement.GetProperty("surface_recovery_policy").GetString()
            )
        | other -> failwithf "Unexpected preview effect %A" other

    [<Fact>]
    let ``Recovery move is an explicit park and arms-only preparation intent`` () =
        let changed, effects =
            OperatorControls.update (RequestOperator(LiftForClearance true)) (ready ())

        Assert.Equal(Some(LiftForClearance true), changed.Operator.Intent)

        Assert.Contains(
            effects,
            function
            | ParkForOperator _ -> true
            | _ -> false
        )

        Assert.DoesNotContain(
            effects,
            function
            | SendTaskCommand(_, kind, _) -> kind = "task_operator_pose"
            | _ -> false
        )

    [<Fact>]
    let ``Old adapters and disabled guards cannot request recovery`` () =
        let m = ready ()

        for changed in
            [ { m with
                  Operator =
                      { m.Operator with
                          RecoverySupported = false } }
              { m with
                  Workspace =
                      { m.Workspace with
                          TipHeightEnabled = false } } ] do
            let blocked, effects =
                OperatorControls.update (RequestOperator(LiftForClearance true)) changed

            Assert.True blocked.Error.IsSome
            Assert.Empty effects


module PoseRetractionUiTests =
    [<Fact>]
    let ``Table ready explicitly negotiates lift-first support without enabling in Preview`` () =
        let m = TaskFixtures.ready ReviewInference

        let model =
            { m with
                Operator =
                    { m.Operator with
                        Supported = true
                        RetractionSupported = true }
                Workspace =
                    { m.Workspace with
                        TipHeightEnabled = true
                        TipHeightSupported = true }
                Policy = { m.Policy with TableHeight = "0.451" } }

        let _, effects =
            OperatorControls.update (RequestOperator(PreviewOperatorPose Axol.Motion.TableReady)) model

        match Assert.Single effects with
        | SendTaskCommand(_, kind, raw) ->
            Assert.Equal("task_operator_preview", kind)
            use doc = JsonDocument.Parse raw

            Assert.Equal(
                Axol.Motion.SurfaceRecovery.retractionPolicy,
                doc.RootElement.GetProperty("pose_retraction_policy").GetString()
            )
        | other -> failwithf "Unexpected preview effect %A" other

        let blocked, effects =
            OperatorControls.update
                (RequestOperator(MoveOperatorPose Axol.Motion.TableReady))
                { model with
                    Operator =
                        { model.Operator with
                            RetractionSupported = false } }

        Assert.Empty effects
        Assert.Contains("matching adapter", blocked.Error.Value)

module SetPoseDepthUiTests =
    [<Fact>]
    let ``Table ready renders matched conflict on captured posture without producing commands`` () =
        let m = TaskFixtures.ready ReviewInference

        let real =
            { m with
                Mode = RealRobot
                Operator =
                    { m.Operator with
                        DepthSupported = true
                        RetractionSupported = true } }

        let requested, effects =
            OperatorControls.update (RequestOperator(PreviewOperatorPose Axol.Motion.TableReady)) real

        let id = requested.Operator.Request.Value
        Assert.Single effects |> ignore
        let bytes = Array.zeroCreate<byte> 8400

        for i in 0..3 do
            bytes[i * 6] <- 1uy

        let wire (request: Guid) =
            JsonSerializer.Serialize
                {| stage = "failed"
                   token = ""
                   request_id = request
                   reason = "Depth return within clearance of left_gripper"
                   depth_grid =
                    {| version = 1
                       request = request
                       occupied = Convert.ToBase64String bytes |}
                   depth_blocked = [ -0.18; -0.78; -0.38 ]
                   depth_pose = List.replicate 18 [ 0.; 0.; 0.4 ] |}

        let stale, effects =
            OperatorControls.update (OperatorWire(wire (Guid.NewGuid()))) requested

        Assert.Equal(requested, stale)
        Assert.Empty effects
        let failed, effects = OperatorControls.update (OperatorWire(wire id)) requested
        Assert.Empty effects
        Assert.True(failed.Workspace.Preparation.Plan.IsNone)

        match failed.Workspace.Visualization with
        | VisualizationReady view ->
            let depth = view.Depth.Value
            Assert.True(depth.PostureOnly)
            Assert.Equal(id, depth.Grid.Request)
            Assert.Equal(4, depth.Grid.Points.Length)
            Assert.True(depth.Blocked.IsSome)
            Assert.Single view.Links |> ignore
        | other -> failwithf "Expected captured posture, saw %A" other

    [<Fact>]
    let ``Blocked illustration plays locally and keeps the plan and review receipt empty`` () =
        let m = TaskFixtures.ready ReviewInference

        let request, _ =
            OperatorControls.update (RequestOperator(PreviewOperatorPose Axol.Motion.VrReady)) m

        let arm = request.Arms.Telemetry.Value

        let wire (epoch: int64) =
            JsonSerializer.Serialize
                {| stage = "failed"
                   token = ""
                   request_id = request.Operator.Request.Value
                   reason = "Route rejected by collision check"
                   illustration =
                    {| model_id = arm.ModelId
                       generation = arm.Generation
                       destination = "vr_ready"
                       epoch = epoch
                       links = [ for i in 0..32 -> List.replicate 18 [ float i / 100.; 0.; 0.4 ] ] |} |}

        let apply state epoch =
            OperatorControls.update (OperatorWire(wire epoch)) state

        let stale, effects = apply request (arm.Epoch + 1L)
        Assert.Empty effects
        Assert.Equal(NoVisualization, stale.Workspace.Visualization)

        let move, effects =
            apply
                { request with
                    Operator =
                        { request.Operator with
                            PreviewDestination = None } }
                arm.Epoch

        Assert.Empty effects
        Assert.Equal(NoVisualization, move.Workspace.Visualization)
        let result, effects = apply request arm.Epoch
        Assert.Empty effects
        Assert.True(result.Workspace.PreviewPlaying)
        Assert.False(result.Workspace.PreviewCompleted)
        Assert.True(result.Workspace.Preparation.Plan.IsNone && result.Workspace.Preview.IsNone)

        let scrubbed, effects = TaskState.update (ScrubTaskPreview 0.5) result
        Assert.Empty effects
        Assert.False(scrubbed.Workspace.PreviewPlaying)
        Assert.Equal(0.5, scrubbed.Workspace.PreviewPosition)
        let replay, effects = TaskState.update PlayTaskPreview scrubbed
        Assert.Empty effects
        Assert.True(replay.Workspace.PreviewPlaying)
        Assert.False(replay.Workspace.PreviewCompleted)

        match result.Workspace.Visualization with
        | VisualizationReady preview ->
            Assert.Equal(Some Axol.Motion.VrReady, preview.IllustratedPose)
            Assert.Equal(33, preview.Links.Length)
            Assert.True(preview.Duration > 0.)
        | other -> failwithf "Expected a playable illustration, got %A" other

    [<Fact>]
    let ``Real Table ready rejects incompatible adapter before it can prepare arms`` () =
        let m = TaskFixtures.ready ReviewInference

        let blocked, effects =
            OperatorControls.update
                (RequestOperator(MoveOperatorPose Axol.Motion.TableReady))
                { m with Mode = RealRobot }

        Assert.Empty effects
        Assert.Contains("depth-aware Table ready", blocked.Error.Value)


module TaskLoopRejectionTests =
    [<Theory>]
    [<InlineData("Desktop task planning failed. No elbows-up task approach fits the scene clearance")>]
    [<InlineData("Desktop task context exchange failed. Waiting for a fresh desktop planning window")>]
    [<InlineData("Desktop task submission failed. The remote party closed the WebSocket connection")>]
    let ``Repeated stationary planning failures retain their cause and require a fresh Start`` reason =
        let initial = TaskFixtures.started ContinuousTask

        let rec reject count model =
            let run = model.Workspace.Run.Value
            let observation = Guid.NewGuid()

            let waiting =
                { model with
                    Workspace =
                        { model.Workspace with
                            Run =
                                Some
                                    { run with
                                        Stitching = true
                                        Motion = NoTaskMotion
                                        Pipeline = SubmittingPrediction observation } } }

            let next, effects =
                TaskState.update (DesktopTaskSubmissionFinished(run.Id, observation, Error reason)) waiting

            if count < 3 then
                Assert.Equal(count, next.Workspace.Run.Value.PlanningRejections)
                Assert.Empty effects
                reject (count + 1) next
            else
                Assert.Equal(None, next.Workspace.Run)

                match next.Workspace.Status with
                | WorkspaceAttention text ->
                    Assert.Contains("3 planning attempts", text)
                    Assert.Contains(reason, text)
                | other -> failwithf "Unexpected status %A" other

                Assert.Contains(FreezeTaskTransports, effects)

        reject 1 initial


module SequentialCycleUiTests =
    [<Theory>]
    [<InlineData(1, false)>]
    [<InlineData(2, true)>]
    [<InlineData(3, false)>]
    let ``Sequential mode requires the matching larger movement budget`` version expected =
        let payload =
            JsonSerializer.Serialize
                {| kind = "task_capabilities"
                   version = 1
                   continuous = true
                   return_to_start = true
                   sequential_cycle_version = version
                   endpoint_hold_version = 2
                   endpoint_tolerance_version = 2
                   endpoint_joint_tolerance_degrees = 0.60 |}

        let updated, _ =
            TaskState.update (TaskWireReceived payload) (TaskFixtures.ready ContinuousTask)

        Assert.Equal(expected, updated.Workspace.SequentialSupported)

    [<Theory>]
    [<InlineData(0, false)>]
    [<InlineData(1, false)>]
    [<InlineData(2, true)>]
    [<InlineData(3, false)>]
    let ``Sequential mode requires matching endpoint hold support`` version supported =
        let payload =
            JsonSerializer.Serialize
                {| kind = "task_capabilities"
                   version = 1
                   continuous = true
                   return_to_start = true
                   sequential_cycle_version = 2
                   endpoint_hold_version = (if version = 0 then None else Some version)
                   endpoint_tolerance_version = 2
                   endpoint_joint_tolerance_degrees = 0.60 |}

        let after, _ =
            TaskState.update (TaskWireReceived payload) (TaskFixtures.ready ContinuousTask)

        Assert.Equal(supported, after.Workspace.SequentialSupported)

    let private preparing () =
        let initial = TaskFixtures.started ContinuousTask
        let run = initial.Workspace.Run.Value
        let observation = Guid.NewGuid()

        { initial with
            Workspace =
                { initial.Workspace with
                    Run =
                        Some
                            { run with
                                Strategy = ObserveMoveHold
                                Stitching = false
                                Pipeline = ValidatingTask observation
                                Cycle = CyclePlanning observation } } },
        observation

    [<Fact>]
    let ``Upload and acceptance are not movement and stale cycle receipts are ignored`` () =
        let initial, observation = preparing ()
        let run = initial.Workspace.Run.Value

        let receipt cycle stage =
            TaskWireReceived(
                JsonSerializer.Serialize
                    {| kind = "task_cycle_receipt"
                       run_id = string run.Id
                       cycle_id = string cycle
                       outcome = {| fixture = true |}
                       stage = stage |}
            )

        let unchanged, effects =
            TaskState.update (receipt (Guid.NewGuid()) "moving") initial

        Assert.Equal(initial, unchanged)
        Assert.Empty effects

        let uploaded, _ =
            TaskState.update (receipt observation "awaiting_acceptance") initial

        Assert.Equal("Awaiting robot acceptance", TaskWorkspace.status uploaded.Workspace)
        let accepted, _ = TaskState.update (receipt observation "accepted") uploaded
        Assert.Equal("Awaiting robot acceptance", TaskWorkspace.status accepted.Workspace)
        // task_planned installs preview geometry and retires the upload pipeline
        // before the separate robot execution-start receipt arrives.
        let planned =
            { accepted with
                Workspace =
                    { accepted.Workspace with
                        Run =
                            Some
                                { accepted.Workspace.Run.Value with
                                    Pipeline = PipelineIdle
                                    Motion = RunningMotion TaskFixtures.preview } } }

        let moving, effects = TaskState.update (receipt observation "moving") planned
        Assert.Equal("Moving", TaskWorkspace.status moving.Workspace)
        let delayed, _ = TaskState.update (receipt observation "accepted") moving
        Assert.Equal("Moving", TaskWorkspace.status delayed.Workspace)
        let verifying, _ = TaskState.update (receipt observation "verifying") moving
        Assert.Equal("Verifying measured movement", TaskWorkspace.status verifying.Workspace)

        let rejectedRaw =
            JsonSerializer.Serialize
                {| kind = "task_cycle_receipt"
                   run_id = string run.Id
                   cycle_id = string observation
                   stage = "rejected"
                   reason = "Endpoint did not settle"
                   measured_samples =
                    [ {| elapsed = 3.5
                         state = [ 0. ]
                         target = [ 0.1 ] |} ] |}

        let _, rejectedEffects = TaskState.update (TaskWireReceived rejectedRaw) verifying

        Assert.Contains(
            rejectedEffects,
            function
            | RecordCycleReceipt raw -> raw = rejectedRaw
            | _ -> false
        )

        let completed, _ = TaskState.update (receipt observation "completed") verifying
        Assert.Equal("Holding", TaskWorkspace.status completed.Workspace)

        let lateStart, lateEffects =
            TaskState.update (receipt observation "moving") completed

        Assert.Equal(completed, lateStart)
        Assert.Empty lateEffects

        Assert.Contains(
            effects,
            function
            | RecordCycleReceipt _ -> true
            | _ -> false
        )

        let frozen, _ = TaskState.update FreezeRobot moving
        let late, effects = TaskState.update (receipt observation "moving") frozen

        Assert.DoesNotContain(
            effects,
            function
            | SendTaskCommand(_, "task_begin", _) -> true
            | _ -> false
        )

        Assert.NotEqual(WorkspaceActive, late.Workspace.Status)

    [<Fact>]
    let ``Three independent rejections hold with explanation instead of inferring forever`` () =
        let initial, observation = preparing ()
        let run = initial.Workspace.Run.Value

        let rejected =
            TaskWireReceived(
                JsonSerializer.Serialize
                    {| kind = "task_cycle_retry"
                       run_id = string run.Id
                       cycle_id = string observation
                       reason = "No feasible route" |}
            )

        let first, _ = TaskState.update rejected initial
        let late, effects = TaskState.update rejected first
        Assert.Equal(first, late)
        Assert.Empty effects

        let awaiting (model: Model) =
            { model with
                Workspace =
                    { model.Workspace with
                        Run =
                            Some
                                { model.Workspace.Run.Value with
                                    Pipeline = ValidatingTask observation } } }

        let second, _ = TaskState.update rejected (awaiting first)
        let third, _ = TaskState.update rejected (awaiting second)
        Assert.Equal(2, second.Workspace.Run.Value.PlanningRejections)
        Assert.Contains("3 rejected cycles", third.Workspace.Notice)
        Assert.NotEqual(WorkspaceActive, third.Workspace.Status)

    [<Fact>]
    let ``Changing Cartesian strategy persists across restarts and cannot authorize motion`` () =
        let initial = TaskFixtures.ready ReviewInference
        Assert.Equal(ObserveMoveHold, initial.Workspace.CartesianStrategy)

        let changed, effects =
            TaskState.update (TaskStrategyChanged ExperimentalStreaming) initial

        Assert.Equal<WorkspaceEffect list>([ SaveTaskWorkspace ], effects)
        let folder = Directory.CreateTempSubdirectory("AxolCartesianStrategy")
        let path = Path.Combine(folder.FullName, "tasks.json")

        try
            for selected in [ changed; initial ] do
                TaskWorkspaceStore.saveTo path selected.Workspace selected.Policy
                let restored, _ = TaskWorkspaceStore.loadFrom path
                Assert.Equal(selected.Workspace.CartesianStrategy, restored.CartesianStrategy)
        finally
            folder.Delete(true)

        Assert.Equal(ExperimentalStreaming, changed.Workspace.CartesianStrategy)
        Assert.Equal(initial.Arms, changed.Arms)
        let running, _ = preparing ()

        let unchanged, effects =
            TaskState.update (TaskStrategyChanged ExperimentalStreaming) running

        Assert.Equal(running, unchanged)
        Assert.Empty effects


module EndpointToleranceCapabilityTests =
    [<Theory>]
    [<InlineData(0, 0.75, false)>]
    [<InlineData(2, 0.75, true)>]
    [<InlineData(2, 0.60, false)>]
    [<InlineData(1, 0.75, false)>]
    let ``sequential capability must advertise the exact session joint tolerance`` version advertised expected =
        let initial = TaskFixtures.ready ContinuousTask

        let initial =
            { initial with
                Settings =
                    { initial.Settings with
                        EndpointJointToleranceDegrees = 0.75 } }

        let payload =
            JsonSerializer.Serialize
                {| kind = "task_capabilities"
                   version = 1
                   continuous = true
                   return_to_start = true
                   sequential_cycle_version = 2
                   endpoint_hold_version = 2
                   endpoint_tolerance_version = (if version = 0 then None else Some version)
                   endpoint_joint_tolerance_degrees = advertised |}

        let updated, effects = TaskState.update (TaskWireReceived payload) initial
        Assert.Equal(expected, updated.Workspace.SequentialSupported)

        Assert.False(
            effects
            |> List.exists (function
                | SendTaskCommand(_, "task_begin", _) -> true
                | _ -> false)
        )


module EndpointToleranceViewTests =
    [<Fact>]
    let ``active tasks keep their guard settings`` () =
        let running = TaskFixtures.started ContinuousTask

        for change in
            [ RemoteTimeoutChanged 100
              LiveTrackingChanged 10
              TableReadyElbowSpeedChanged 0.05
              EndpointJointToleranceChanged 0.1 ] do
            let updated, effects = ControllerState.update change running
            Assert.Equal(running.Settings, updated.Settings)
            Assert.Empty effects

    let ``endpoint setting renders consistently while idle`` () =
        for width, height in [ 1000., 730.; 1360., 940.; 1600., 760. ] do
            for online in [ false; true ] do
                let model =
                    ControllerState.init ConnectionSettings.defaults (LoginSecrets("", "")) true None

                let model =
                    if online then
                        { model with Session = Connected None }
                    else
                        model

                let messages = ResizeArray<Msg>()
                let view = ControllerView.taskCompletionSettings model messages.Add
                let host = ContentControl()
                Avalonia.FuncUI.VirtualDom.VirtualDom.updateRoot (host, None, Some view)
                let window = Window(Content = host, Width = width, Height = height)

                try
                    window.Show()
                    Dispatcher.UIThread.RunJobs()
                    AvaloniaHeadlessPlatform.ForceRenderTimerTick()

                    let choice =
                        window.GetVisualDescendants()
                        |> Seq.pick (function
                            | :? ComboBox as c when c.Name = "EndpointJointTolerance" -> Some c
                            | _ -> None)

                    let speed =
                        window.GetVisualDescendants()
                        |> Seq.pick (function
                            | :? ComboBox as c when c.Name = "TableReadyElbowSpeed" -> Some c
                            | _ -> None)

                    Assert.Equal("0.015", string speed.SelectedItem)
                    Assert.True speed.IsEnabled
                    Assert.Equal("0.60", string choice.SelectedItem)
                    Assert.True choice.IsEnabled
                    Assert.True(choice.Bounds.Width > 0. && choice.Bounds.Height > 0.)
                    Assert.Empty messages

                    speed.SelectedIndex <- 2
                    choice.SelectedIndex <- 13
                    Dispatcher.UIThread.RunJobs()
                    Assert.Contains(TableReadyElbowSpeedChanged 0.020, messages)
                    Assert.Contains(EndpointJointToleranceChanged 0.75, messages)
                finally
                    window.Close()


module IkProgressAuthorityTests =
    [<Fact>]
    let ``Task timeout revokes operator identity and accepts a newly bound read-only failure`` () =
        let initial = TaskFixtures.started ContinuousTask
        let run = initial.Workspace.Run.Value
        let token, request = Guid.NewGuid(), Guid.NewGuid()

        let initial =
            { initial with
                Operator =
                    { initial.Operator with
                        Supported = true
                        GrippersInitialized = true
                        Stage = OperatorReady ArmsMode
                        Token = Some token
                        Intent = Some(StartOperatorTask run.TaskId)
                        Request = Some request
                        PreviewDestination = Some Axol.Motion.TableReadySplayed
                        DepthRequest = Some request } }

        let stopped, effects =
            TaskState.update (TaskClock(run.Started + int64 (float Stopwatch.Frequency * 121.))) initial

        Assert.True(stopped.Workspace.Run.IsNone)
        Assert.Contains(FreezeTaskTransports, effects)
        Assert.Equal(OperatorInactive, stopped.Operator.Stage)
        Assert.True(stopped.Operator.Token.IsNone)
        Assert.True(stopped.Operator.Intent.IsNone)
        Assert.True(stopped.Operator.Request.IsNone)
        Assert.True(stopped.Operator.DepthRequest.IsNone)
        Assert.True(stopped.Operator.PreviewDestination.IsNone)
        Assert.True(stopped.Operator.Supported)
        Assert.True(stopped.Operator.GrippersInitialized)

        let late =
            JsonSerializer.Serialize
                {| kind = "task_operator"
                   version = 1
                   token = string token
                   stage = "ready"
                   mode = "arms"
                   grippers_initialized = true |}

        let ignored, effects = OperatorControls.update (OperatorWire late) stopped
        Assert.Equal(stopped, ignored)
        Assert.Empty effects

        let nextRequest = Guid.NewGuid()

        let waiting =
            { stopped with
                Operator =
                    { stopped.Operator with
                        Request = Some nextRequest
                        PreviewDestination = Some Axol.Motion.TableReadySplayed
                        Notice = "Preparing preview…" } }

        let failure =
            JsonSerializer.Serialize
                {| kind = "task_operator"
                   version = 1
                   token = (null: string | null)
                   stage = "failed"
                   request_id = string nextRequest
                   reason = "Recorded depth rejection" |}

        let failed, effects = OperatorControls.update (OperatorWire failure) waiting
        Assert.Equal(OperatorProblem "Recorded depth rejection", failed.Operator.Stage)
        Assert.Equal("Recorded depth rejection", failed.Operator.Notice)
        Assert.True(failed.Operator.Request.IsNone)
        Assert.True(failed.Operator.Token.IsNone)
        Assert.Empty effects

    [<Fact>]
    let ``Pending preview shows its rejection after operator token changes`` () =
        let initial = TaskFixtures.started ContinuousTask
        let current = Guid.NewGuid()
        let token = Guid.NewGuid()

        let waiting =
            { initial with
                Operator =
                    { initial.Operator with
                        Token = Some token
                        Request = Some current
                        Notice = "Preparing preview…" } }

        let rejected id replyToken =
            JsonSerializer.Serialize
                {| kind = "task_operator"
                   version = 1
                   stage = "failed"
                   token = replyToken
                   request_id = id
                   reason = "Robot rejected the preview" |}

        for replyToken in [ None; Some(Guid.NewGuid()) ] do
            let update id =
                OperatorControls.update (OperatorWire(rejected id replyToken)) waiting

            let failed, effects = update (Some current)
            Assert.Equal(OperatorProblem "Robot rejected the preview", failed.Operator.Stage)
            Assert.Equal("Robot rejected the preview", failed.Operator.Notice)
            Assert.True(failed.Operator.Request.IsNone)
            Assert.Empty effects

            for id in [ None; Some(Guid.NewGuid()) ] do
                let unchanged, effects = update id
                Assert.Equal(waiting, unchanged)
                Assert.Empty effects

    [<Fact>]
    let ``Task rejection clears authority and old preview failures cannot replace a fresh request`` () =
        let initial = TaskFixtures.started ContinuousTask
        let run = initial.Workspace.Run.Value
        let token = Guid.NewGuid()

        let initial =
            { initial with
                Operator =
                    { initial.Operator with
                        Token = Some token
                        Stage = OperatorReady ArmsMode
                        Intent = Some(StartOperatorTask run.TaskId) } }

        let failure =
            JsonSerializer.Serialize
                {| kind = "task_failed"
                   run_id = string run.Id
                   reason = "Recorded validation rejection" |}

        let stopped, effects = TaskState.update (TaskWireReceived failure) initial
        Assert.True(stopped.Operator.Token.IsNone)
        Assert.True(stopped.Operator.Intent.IsNone)
        Assert.Contains(FreezeTaskTransports, effects)
        let current = Guid.NewGuid()

        let waiting =
            { stopped with
                Operator =
                    { stopped.Operator with
                        Request = Some current
                        Notice = "Preparing preview…" } }

        let late =
            JsonSerializer.Serialize
                {| kind = "task_operator"
                   version = 1
                   token = (null: string | null)
                   stage = "failed"
                   request_id = string (Guid.NewGuid())
                   reason = "Old rejection" |}

        let unchanged, effects = OperatorControls.update (OperatorWire late) waiting
        Assert.Equal(waiting, unchanged)
        Assert.Empty effects

    [<Fact>]
    let ``Moving receipts show planned hand distance without claiming achieved motion`` () =
        let initial = TaskFixtures.started ContinuousTask
        let id = Guid.NewGuid()

        let run =
            { initial.Workspace.Run.Value with
                Strategy = ObserveMoveHold
                Cycle = CycleAwaitingAcceptance id }

        let initial =
            { initial with
                Workspace =
                    { initial.Workspace with
                        Run = Some run } }

        let receipt =
            JsonSerializer.Serialize
                {| kind = "task_cycle_receipt"
                   run_id = string run.Id
                   cycle_id = string id
                   stage = "moving"
                   planned_motion = {| displacement_mm = [ 1.2; 3.4 ] |} |}

        let moving, _ = TaskState.update (TaskWireReceived receipt) initial
        Assert.Equal(CycleMoving id, moving.Workspace.Run.Value.Cycle)
        Assert.Contains("planned hands", moving.Workspace.Notice)
        Assert.Contains("1.2 mm", moving.Workspace.Notice)
        Assert.Contains("3.4 mm", moving.Workspace.Notice)
        Assert.Equal(initial.Workspace.CycleReport, moving.Workspace.CycleReport)

module TaskDeadlineTests =
    [<Fact>]
    let ``task deadline fires once while UI is stalled and stale run wake cannot issue effects`` () =
        let model = TaskFixtures.started ContinuousTask
        let run = model.Workspace.Run.Value
        let due = Stopwatch.GetTimestamp() + Stopwatch.Frequency / 20L

        let workspace =
            { model.Workspace with
                Run =
                    Some
                        { run with
                            Pipeline = RetryTaskObservationAt(due, "camera") } }

        use wake = new Threading.AutoResetEvent(false)

        use timer =
            new TaskDeadlineTimer(fun id _ _ ->
                if id = run.Id then
                    wake.Set() |> ignore)

        timer.Update workspace
        Assert.True(wake.WaitOne(TimeSpan.FromSeconds 3.))
        timer.Update workspace
        Assert.False(wake.WaitOne(TimeSpan.FromMilliseconds 150.))
        let current = { model with Workspace = workspace }
        let _, stale = TaskState.update (ScheduledTaskWake(Guid.NewGuid(), due)) current
        Assert.Empty(stale)
        let _, effects = TaskState.update (ScheduledTaskWake(run.Id, due)) current

        Assert.Contains(
            effects,
            fun effect ->
                match effect with
                | CaptureTaskObservation(id, _) -> id = run.Id
                | _ -> false
        )
