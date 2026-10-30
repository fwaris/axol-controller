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
          Workspace =
            { Height = 0.4
              Near = 0.3
              Far = 0.8
              Right = -0.5
              Left = 0.5 } }

module TaskTests =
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

        let states =
            [ "disconnected", ControllerState.init ConnectionSettings.defaults (LoginSecrets("", "")) true None
              "preview",
              { initial with
                  Workspace =
                      { initial.Workspace with
                          Preview = Some TaskFixtures.preview
                          Notice = "Play the validated motion, then execute it." } }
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
                          Notice = "Camera unavailable; holding." } } ]

        for name, model in states do
            for width, height in [ 1360., 940.; 1000., 730. ] do
                let model =
                    { model with
                        Workspace =
                            { model.Workspace with
                                Compact = width < 1200. } }

                let host = ContentControl()
                let canvas = MotionCanvas()
                canvas.Update(model.Workspace.Preview, model.Workspace.PreviewPosition, model.Workspace.MeasuredLinks)

                let cameras =
                    TextBlock(
                        Text = "Head camera · live\n\nLeft wrist · live     Right wrist · live",
                        FontSize = 16.,
                        Margin = Thickness 20.
                    )

                let next = WorkspaceView.view model ignore cameras canvas
                Avalonia.FuncUI.VirtualDom.VirtualDom.updateRoot (host, None, Some(next :> IView))
                let window = Window(Content = host, Width = width, Height = height)

                try
                    window.Show()
                    Dispatcher.UIThread.RunJobs()
                    AvaloniaHeadlessPlatform.ForceRenderTimerTick()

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
