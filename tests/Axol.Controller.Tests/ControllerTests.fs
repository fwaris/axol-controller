namespace Axol.Controller.Tests

open Avalonia.Input
open Axol.Client
open Axol.Controller
open Xunit

module ControllerTests =
    let private armTelemetry phase enabled : ArmTelemetry =
        let pose = ArmPose.ofValues (List.replicate 14 0.0)

        { Generation = System.Guid.NewGuid()
          Epoch = 1L
          Phase = phase
          Enabled = enabled
          ModeActive = enabled
          Measured = pose
          Target = pose
          CapturedAt = System.Diagnostics.Stopwatch.GetTimestamp()
          ModelId = String.replicate 64 "a"
          Simulation = true
          Plan = None
          Fault = None
          Reason = "test"
          LowestParts = None
          MaxErrorRadians = 0.0 }

    let private offlineModel () =
        ControllerState.init
            { ConnectionSettings.defaults with
                Username = "operator" }
            (LoginSecrets("dummy-password", ""))
            false
            None

    [<Fact>]
    let ``partial startup measurements are inspectable but cannot authorize a nudge`` () =
        let reply =
            """{"version":1,"kind":"hello","ok":false,"error":"wrist unresolved","startup_inspection":{"version":1,"active_side":"left","active":[0,1,0,1,0,1,0],"passive_proximal":[0,0,0,0,0,0],"missing_joint":"wrist_3"}}"""

        let parse (json: string) =
            ArmProtocol.tryStartupInspection (System.Text.Encoding.UTF8.GetBytes json)

        let sample = (parse reply).Value
        Assert.Equal(LeftArm, sample.ActiveSide)
        Assert.Equal(7, sample.Active.Length)
        Assert.Equal(6, sample.PassiveProximal.Length)
        Assert.True((parse (reply.Replace("false", "true"))).IsNone)
        Assert.True((parse (reply.Replace("wrist_3", "elbow"))).IsNone)
        Assert.True((parse (reply.Replace("[0,1,0,1,0,1,0]", "[1]"))).IsNone)

        let model =
            { offlineModel () with
                Session = Connected None
                Arms = ArmsInspected("unresolved", sample) }

        Assert.True(model.Arms.Telemetry.IsNone)

        let _, effects =
            ControllerState.update (NudgeJointStep(LeftArm, Wrist1, IncreaseAngle)) model

        Assert.Empty(effects)

    [<Fact>]
    let ``stop feedback updates immediately and older sampled telemetry cannot restore a plan`` () =
        let ready = armTelemetry ReadyArmPlan true

        let initial =
            { offlineModel () with
                Session = Connected None
                Arms = ArmsConnected ready }

        let holding =
            { ready with
                Epoch = ready.Epoch + 1L
                Phase = HoldingArms
                Reason = "Stopped" }

        let stopped, _ = ControllerState.update (ArmStatusReported holding) initial
        Assert.Equal(HoldingArms, stopped.Arms.Telemetry.Value.Phase)

        for message in
            [ ControlsSampled(initial.Runtime, ArmsConnected ready)
              ArmsChanged(ArmsConnected ready)
              ArmStatusReported ready ] do
            let late, _ = ControllerState.update message stopped
            Assert.Equal(holding, late.Arms.Telemetry.Value)

    [<Fact>]
    let ``MathNet selection grants no authority and sends only a translation planning command`` () =
        let initial =
            { offlineModel () with
                Session = Connected None
                Arms = ArmsConnected(armTelemetry HoldingArms true)
                ClearWorkspace = true }

        let selected, effects =
            ControllerState.update (SelectHandPlanner MathNetPlanner) initial

        Assert.Empty effects
        Assert.Equal(MathNetPlanner, selected.HandPlanner)
        let delta = { Forward = 0.; Left = 0.; Up = 0.01 }

        let _, planning =
            ControllerState.update
                ApplyArmProposal
                { selected with
                    ArmProposal = ProposedArmAction(TranslateHand(LeftArm, delta), "test") }

        Assert.Equal<ControllerEffect list>([ SendArmCommand(PlanMathNetTranslation(LeftArm, delta)) ], planning)

        let _, hold =
            ControllerState.update
                ApplyArmProposal
                { selected with
                    ArmProposal = ProposedArmAction(HoldCurrent, "test") }

        Assert.Equal<ControllerEffect list>([ SendArmCommand(PlanArmAction HoldCurrent) ], hold)

        let reduced, checkEffects =
            ControllerState.update (SelectFsIKChecks RequiredChecks) selected

        Assert.Empty checkEffects

        let _, reducedPlan =
            ControllerState.update
                ApplyArmProposal
                { reduced with
                    ArmProposal = ProposedArmAction(TranslateHand(LeftArm, delta), "test") }

        Assert.Equal<ControllerEffect list>(
            [ SendArmCommand(PlanMathNetTranslationWithChecks(LeftArm, delta, RequiredChecks)) ],
            reducedPlan
        )

    [<Fact>]
    let ``planner choice cannot change during planning or motion`` () =
        for phase in [ PlanningArms; MovingArms ] do
            let initial =
                { offlineModel () with
                    Arms = ArmsConnected(armTelemetry phase true) }

            let checks, checkEffects =
                ControllerState.update (SelectFsIKChecks RequiredChecks) initial

            Assert.Equal(FullChecks, checks.HandChecks)
            Assert.Empty checkEffects

            let next, effects =
                ControllerState.update (SelectHandPlanner MathNetPlanner) initial

            Assert.Equal(initial, next)
            Assert.Empty effects

    [<Fact>]
    let ``copy Cosmos chat includes the complete retained transcript without changing control state`` () =
        let history =
            [ for index in 1..10 -> (if index % 2 = 0 then "assistant" else "user"), string index ]

        let model =
            { offlineModel () with
                ArmHistory = history }

        let copied, effects = ControllerState.update CopyCosmosChat model
        Assert.Equal(model, copied)

        match effects with
        | [ CopyTextToClipboard text ] ->
            Assert.StartsWith("user:\n1", text)
            Assert.Contains("assistant:\n10", text)
            Assert.Equal(10, text.Split("\n\n").Length)
        | _ -> failwith "Copy chat must use the clipboard effect only"

    [<Fact>]
    let ``clear Cosmos chat ignores a pending reply and preserves robot and saved pose state`` () =
        let id = System.Guid.NewGuid()
        let telemetry = armTelemetry HoldingArms true

        let model =
            { offlineModel () with
                Arms = ArmsConnected telemetry
                ArmHistory = [ "user", "raise the left hand 2 inches" ]
                ArmText = "raise the left hand 2 inches"
                ArmProposal = InterpretingArmRequest id }

        let cleared, effects = ControllerState.update ClearCosmosChat model
        Assert.Empty effects
        Assert.Empty cleared.ArmHistory
        Assert.Equal("", cleared.ArmText)
        Assert.Equal(NoArmProposal, cleared.ArmProposal)
        Assert.Equal(model.Arms, cleared.Arms)
        Assert.Equal(model.ArmWorkspace, cleared.ArmWorkspace)

        let ignored, effects =
            ControllerState.update
                (CosmosFinished(id, telemetry.Generation, Ok(SuggestArmAction(HoldCurrent, "late reply"))))
                cleared

        Assert.Equal(cleared, ignored)
        Assert.Empty effects

    [<Fact>]
    let ``joint buttons only plan signed steps and never enable or start motion`` () =
        for direction, sign in [ IncreaseAngle, 1.0; DecreaseAngle, -1.0 ] do
            let model =
                { offlineModel () with
                    Session = Connected None
                    Arms = ArmsConnected(armTelemetry HoldingArms true)
                    JointStepDegrees = "0.5"
                    ClearWorkspace = true }

            let planned, effects =
                ControllerState.update (PlanJointStep(RightArm, Wrist2, direction)) model

            let action = AdjustJoint(RightArm, Wrist2, sign * 0.5 * System.Math.PI / 180.0)
            Assert.Equal<ControllerEffect list>([ SendArmCommand(PlanArmAction action) ], effects)

            match planned.ArmProposal with
            | ProposedArmAction(actual, _) -> Assert.Equal(action, actual)
            | _ -> failwith "Joint planning should create an operator proposal"

    [<Fact>]
    let ``joint planning delegates freshness to robot but rejects moving faulted disconnected or invalid input`` () =
        let telemetry = armTelemetry HoldingArms true

        let ready =
            { offlineModel () with
                Session = Connected None
                Arms = ArmsConnected telemetry
                ClearWorkspace = true }

        let stale =
            { telemetry with
                CapturedAt =
                    System.Diagnostics.Stopwatch.GetTimestamp()
                    - System.Diagnostics.Stopwatch.Frequency }

        let informational =
            { ready with
                Arms = ArmsConnected stale }

        let _, queued =
            ControllerState.update (PlanJointStep(LeftArm, Elbow, IncreaseAngle)) informational

        Assert.Contains(SendArmCommand(PlanArmAction(AdjustJoint(LeftArm, Elbow, System.Math.PI / 180.0))), queued)

        let models =
            [ { ready with
                  Arms = ArmsConnected { telemetry with Phase = MovingArms } }
              { ready with
                  Arms =
                      ArmsConnected
                          { telemetry with
                              Fault = Some "SDK fault" } }
              { ready with
                  Arms = ArmsConnected { telemetry with Enabled = false } }
              { ready with
                  Session = SessionSnapshot.offline }
              { ready with ClearWorkspace = false }
              { ready with JointStepDegrees = "NaN" }
              { ready with JointStepDegrees = "0" }
              { ready with JointStepDegrees = "5.01" } ]

        for model in models do
            let rejected, effects =
                ControllerState.update (PlanJointStep(LeftArm, Elbow, IncreaseAngle)) model

            Assert.Empty effects
            Assert.True rejected.Error.IsSome


    [<Fact>]
    let ``copying complete error details preserves errors and robot authority`` () =
        let details =
            "Axol session failed.\nSession refused/failed: Another Axol Rust controller is running"

        let initial =
            { offlineModel () with
                Error = Some details }

        let copying, effects = ControllerState.update (CopyErrorText details) initial
        Assert.Equal(initial.Error, copying.Error)
        Assert.Equal(initial.Session, copying.Session)
        Assert.Equal(initial.Runtime, copying.Runtime)
        Assert.Equal<ControllerEffect list>([ CopyTextToClipboard details ], effects)
        let copied, effects = ControllerState.update (ClipboardFinished(Ok())) copying
        Assert.Equal(initial.Error, copied.Error)
        Assert.Empty effects

        let failed, _ =
            ControllerState.update (ClipboardFinished(Error "Unavailable")) copying

        Assert.Contains(details, failed.Error.Value)
        Assert.Contains("Unavailable", failed.Error.Value)

    [<Fact>]
    let ``connect immediately locks mode selection and creates a typed session effect`` () =
        let initial = offlineModel ()
        let updated, effects = ControllerState.update Connect initial
        Assert.Equal(Starting, updated.Session.Stage)
        Assert.False(ControllerState.canSelectRobotMode updated)
        Assert.Equal(ConnectionState.Offline, initial.Runtime.Connection)

        match effects with
        | [ ConnectSession(settings, secrets, RealRobot) ] ->
            Assert.Equal("operator", settings.Username)
            Assert.Equal("dummy-password", secrets.Password)
        | _ -> failwith "Connect must produce a typed session effect"

    [<Fact>]
    let ``changing robot identity clears the password and stale host pin`` () =
        let initial =
            { offlineModel () with
                Settings =
                    { ConnectionSettings.defaults with
                        Username = "operator"
                        HostKey = "SHA256:old" } }

        let changed, _ =
            ControllerState.update
                (SettingsChanged
                    { initial.Settings with
                        Host = "another-robot" })
                initial

        Assert.Equal("", changed.Secrets.Password)
        Assert.Equal("", changed.Settings.HostKey)

    [<Fact>]
    let ``settings editing is rejected while a robot session owns the base`` () =
        let initial =
            { offlineModel () with
                Session = Connected None }

        let changed, effects = ControllerState.update (PasswordChanged "different") initial
        Assert.Equal(initial.Secrets.Password, changed.Secrets.Password)
        Assert.Empty effects
        let opened, effects = ControllerState.update ToggleSettings initial
        Assert.True opened.SettingsOpen

        match effects with
        | [ StopWheels; StopArms ] -> ()
        | _ -> failwith "Opening Settings must disarm"

    [<Theory>]
    [<InlineData(false, false, false)>]
    [<InlineData(true, true, false)>]
    [<InlineData(true, false, true)>]
    let ``deactivation minimization and text entry prohibit driving`` active minimized editing =
        Assert.False(
            ControllerPolicy.canDrive
                { Active = active
                  Minimized = minimized
                  EditingText = editing }
        )

    [<Fact>]
    let ``active nonediting window permits driving`` () =
        Assert.True(
            ControllerPolicy.canDrive
                { Active = true
                  Minimized = false
                  EditingText = false }
        )

    [<Fact>]
    let ``keys use Jelly left positive conventions`` () =
        Assert.Equal(Some DriveKey.Left, Keyboard.driveKey Key.A)
        Assert.Equal(Some DriveKey.Counterclockwise, Keyboard.driveKey Key.Q)
        Assert.Equal(Some DriveKey.Deadman, Keyboard.driveKey Key.RightShift)

    [<Fact>]
    let ``offline app cannot arm`` () =
        Assert.False(ControllerPolicy.canArm RuntimeSnapshot.offline)

    [<Fact>]
    let ``arm proposals do not enable or execute and base is interlocked`` () =
        let telemetry = armTelemetry HoldingArms true

        let initial =
            { offlineModel () with
                Session = Connected None
                Arms = ArmsConnected telemetry
                ClearWorkspace = true }

        let id = System.Guid.NewGuid()

        let interpreting =
            { initial with
                ArmProposal = InterpretingArmRequest id }

        let proposed, effects =
            ControllerState.update
                (CosmosFinished(id, telemetry.Generation, Ok(SuggestArmAction(HoldCurrent, "hold"))))
                interpreting

        Assert.Empty effects
        let _, effects = ControllerState.update ApplyArmProposal proposed
        Assert.Equal<ControllerEffect list>([ SendArmCommand(PlanArmAction HoldCurrent) ], effects)
        let _, effects = ControllerState.update Arm proposed
        Assert.Empty effects
        let _, effects = ControllerState.update Stop proposed
        Assert.Equal<ControllerEffect list>([ StopWheels; StopArms ], effects)

    [<Fact>]
    let ``late chat result from old generation and disconnected state is ignored`` () =
        let telemetry = armTelemetry ReadOnlyArms false
        let id = System.Guid.NewGuid()

        let initial =
            { offlineModel () with
                Session = Connected None
                Arms = ArmsConnected telemetry
                ArmProposal = InterpretingArmRequest id }

        let stale, effects =
            ControllerState.update
                (CosmosFinished(id, System.Guid.NewGuid(), Ok(SuggestArmAction(HoldCurrent, "stale"))))
                initial

        Assert.Equal(initial, stale)
        Assert.Empty effects
        let disconnected, _ = ControllerState.update Disconnect initial
        Assert.Equal(Stopping, disconnected.Session.Stage)
        Assert.Equal(NoArmProposal, disconnected.ArmProposal)

    [<Fact>]
    let ``enable requires explicit clear workspace`` () =
        let initial =
            { offlineModel () with
                Mode = SimulatedRobot
                Session = Connected None
                Arms = ArmsConnected(armTelemetry ReadOnlyArms false) }

        let _, rejected = ControllerState.update EnableArms initial
        Assert.Empty rejected

        let _, enabled =
            ControllerState.update EnableArms { initial with ClearWorkspace = true }

        Assert.Equal<ControllerEffect list>([ StopWheels; SendArmCommand EnableArmJoints ], enabled)

    [<Fact>]
    let ``disconnected and startup progress updates do not restart camera cleanup`` () =
        let initial = offlineModel ()

        for session in
            [ SessionSnapshot.offline
              Connecting "Signing in"
              Disconnecting "Restoring service" ] do
            let updated, effects = ControllerState.update (SessionChanged session) initial
            Assert.Equal(session, updated.Session)
            Assert.Empty effects

        let stopping, effects =
            ControllerState.update
                (SessionChanged(Disconnecting "Restoring service"))
                { initial with
                    Session = Connected None
                    Video = VideoStreaming Map.empty }

        Assert.Equal<ControllerEffect list>([ StopCameras; StopArms ], effects)

        let offline, effects =
            ControllerState.update (SessionChanged SessionSnapshot.offline) stopping

        Assert.Empty effects
        let _, effects = ControllerState.update Connect offline
        Assert.Contains(ConnectSession(offline.Settings, offline.Secrets, RealRobot), effects)

    [<Fact>]
    let ``mode switch clears stale proposals without granting authority or discarding login`` () =
        let previous =
            { offlineModel () with
                Arms = ArmsConnected(armTelemetry ReadyArmPlan true)
                ArmProposal = ProposedArmAction(TranslateHand(LeftArm, { Forward = 0.; Left = 0.; Up = 0.01 }), "old")
                ClearWorkspace = true
                Video = VideoStreaming Map.empty }

        let changed, effects =
            ControllerState.update (SelectRobotMode SimulatedRobot) previous

        Assert.Equal(SimulatedRobot, changed.Mode)
        Assert.Equal(previous.Secrets.Password, changed.Secrets.Password)
        Assert.Equal(previous.Settings, changed.Settings)
        Assert.False changed.ClearWorkspace
        Assert.Equal(NoArmProposal, changed.ArmProposal)
        Assert.True changed.Arms.Telemetry.IsNone
        Assert.Equal(VideoStopped, changed.Video)
        Assert.Equal<ControllerEffect list>([ StopWheels; StopArms; StopCameras ], effects)
        let starting, effects = ControllerState.update Connect changed
        Assert.Contains(ConnectSession(changed.Settings, changed.Secrets, SimulatedRobot), effects)
        let ignored, effects = ControllerState.update (SelectRobotMode RealRobot) starting
        Assert.Equal(starting, ignored)
        Assert.Empty effects

        let failed, _ =
            ControllerState.update (ConnectRequestFinished(SimulatedRobot, Error "startup failed")) starting

        Assert.True(ControllerState.canSelectRobotMode failed)
        Assert.Equal(Some "startup failed", failed.Error)

        for session in [ Connecting "wait"; Connected None; Disconnecting "wait" ] do
            let active = { changed with Session = session }
            let ignored, effects = ControllerState.update (SelectRobotMode RealRobot) active
            Assert.Equal(active, ignored)
            Assert.Empty effects

    [<Fact>]
    let ``camera startup never arms and session loss clears previews`` () =
        let access: CameraAccess =
            { Endpoint = System.Uri "ws://127.0.0.1:8767/video"
              Token = "test-session" }

        let connected, effects =
            ControllerState.update (SessionChanged(Connected(Some access))) (offlineModel ())

        match effects with
        | [ StartCameras actual; StartArmConnection ] -> Assert.Equal(access, actual)
        | _ -> failwith "Connecting must request only camera startup."

        let _, repeated =
            ControllerState.update (SessionChanged(Connected(Some access))) connected

        Assert.Empty repeated

        let displayed, _ =
            ControllerState.update (VideoChanged(VideoStreaming Map.empty)) connected

        let offline, effects =
            ControllerState.update (SessionChanged SessionSnapshot.offline) displayed

        Assert.Equal(VideoStopped, offline.Video)
        Assert.Contains(StopCameras, effects)

        let ignored, _ =
            ControllerState.update (VideoChanged(VideoStreaming Map.empty)) offline

        Assert.Equal(VideoStopped, ignored.Video)

    [<Fact>]
    let ``apply explains blocked conditions and exact inch proposal queues only planning`` () =
        let telemetry = armTelemetry HoldingArms true

        let action =
            TranslateHand(
                LeftArm,
                { Forward = 0.0
                  Left = 0.0
                  Up = 0.0508 }
            )

        let initial =
            { offlineModel () with
                Session = Connected None
                Arms = ArmsConnected telemetry
                ClearWorkspace = true
                ArmProposal = ProposedArmAction(action, "literal operator request") }

        let blocked =
            [ { initial with ClearWorkspace = false }
              { initial with
                  Session = SessionSnapshot.offline }
              { initial with
                  Arms =
                      ArmsConnected
                          { telemetry with
                              Enabled = false
                              Phase = ReadOnlyArms } }
              { initial with
                  Arms = ArmsConnected { telemetry with Phase = PlanningArms } }
              { initial with
                  Arms =
                      ArmsConnected
                          { telemetry with
                              Fault = Some "motor fault" } }
              { initial with
                  ArmProposal = NoArmProposal } ]

        for model in blocked do
            Assert.True(ControllerState.proposalForPlanning model |> Result.isError)
            let updated, effects = ControllerState.update ApplyArmProposal model
            Assert.True updated.Error.IsSome
            Assert.Empty effects

        let requested, effects = ControllerState.update ApplyArmProposal initial
        Assert.Equal<ControllerEffect list>([ SendArmCommand(PlanArmAction action) ], effects)
        Assert.Contains("5.08", requested.ArmHistory |> List.last |> snd)
        Assert.Contains("No movement yet", requested.ArmHistory |> List.last |> snd)

        let refused, effects =
            ControllerState.update (ArmCommandQueued(PlanArmAction action, Error "Stop is pending")) requested

        Assert.Equal(Some "Stop is pending", refused.Error)
        Assert.Contains("not queued", refused.ArmHistory |> List.last |> snd)
        Assert.Empty effects

    [<Fact>]
    let ``arm diagnostics copies rejection and full proposal without credentials or control changes`` () =
        let telemetry =
            { armTelemetry HoldingArms true with
                Reason = "Plan rejected: IK target unreachable or soft-clamped" }

        let initial =
            { offlineModel () with
                Session = Connected None
                Arms = ArmsConnected telemetry
                Secrets = LoginSecrets("private-login-secret", "private-sudo-secret")
                Workspace =
                    { TaskWorkspace.empty with
                        Status = WorkspaceAttention "Task response rejected"
                        Notice = "Unsupported joint prediction correction policy" }
                ArmText = "raise left hand 2 inches"
                ArmProposal =
                    ProposedArmAction(
                        TranslateHand(
                            LeftArm,
                            { Forward = 0.0
                              Left = 0.0
                              Up = 0.0508 }
                        ),
                        "Parsed locally"
                    )
                ArmHistory = [ "user", "raise left hand 2 inches"; "controller", "Planning requested" ] }

        let copied, effects = ControllerState.update CopyArmDiagnostics initial
        Assert.Equal(initial, copied)

        match effects with
        | [ CopyTextToClipboard text ] ->
            Assert.Contains(telemetry.Reason, text)
            Assert.Contains("0.0508", text)
            Assert.Contains("raise left hand 2 inches", text)
            Assert.Contains("Measured", text)
            Assert.Contains(string telemetry.Generation, text)
            Assert.Contains("Planning requested", text)
            Assert.Contains("Task response rejected", text)
            Assert.Contains("Task message: Unsupported joint prediction correction policy", text)
            Assert.DoesNotContain("private-login-secret", text)
            Assert.DoesNotContain("private-sudo-secret", text)
        | _ -> failwith "Diagnostics must only copy text"

    [<Fact>]
    let ``planner rejection survives later stop status and ignores old session reports`` () =
        let telemetry = armTelemetry HoldingArms true

        let initial =
            { offlineModel () with
                Session = Connected None
                Arms = ArmsConnected telemetry }

        let rejected, effects =
            ControllerState.update
                (ArmStatusReported
                    { telemetry with
                        Reason = "Plan rejected: IK target unreachable" })
                initial

        Assert.Empty effects

        let stopped, _ =
            ControllerState.update
                (ArmStatusReported
                    { telemetry with
                        Epoch = 2L
                        Reason = "Stopped; arm torque retained" })
                rejected

        let stopped, _ =
            ControllerState.update (ControlStopObserved TextEntryFocused) stopped

        let report = ControllerState.armDiagnostics stopped
        Assert.Contains("Plan rejected: IK target unreachable", report)
        Assert.Contains("Stopped; arm torque retained", report)
        Assert.Contains("TextEntryFocused", report)

        let stale, _ =
            ControllerState.update
                (ArmStatusReported
                    { telemetry with
                        Generation = System.Guid.NewGuid()
                        Reason = "old session" })
                stopped

        Assert.Equal<string list>(stopped.ArmJournal, stale.ArmJournal)


    [<Fact>]
    let ``arm diagnostics retain transport loss cause after session goes offline`` () =
        let connected =
            { offlineModel () with
                Session = Connected None }

        let ended =
            Disconnected(SessionSnapshot.feedback "Previous service restored" (Some "Base reply timed out") None)

        let offline, _ = ControllerState.update (SessionChanged ended) connected
        let report = ControllerState.armDiagnostics offline
        Assert.Contains("Session error: Base reply timed out", report)
        Assert.Contains("Session message: Previous service restored", report)
        Assert.Contains("Ready → Offline: Base reply timed out", report)
        let afterStop, _ = ControllerState.update Stop offline
        Assert.Contains("Session error: Base reply timed out", ControllerState.armDiagnostics afterStop)

    [<Fact>]
    let ``planner selection with idle review preserves arm state and grants no authority`` () =
        let initial =
            { offlineModel () with
                Arms = ArmsConnected(armTelemetry ReadyArmPlan true) }

        let selected, effects =
            ControllerState.update (SelectHandPlanner MathNetPlanner) initial

        Assert.Equal(MathNetPlanner, selected.HandPlanner)
        Assert.Equal(initial.Arms, selected.Arms)
        Assert.Empty effects

        let checks, effects =
            ControllerState.update (SelectFsIKChecks RequiredChecks) selected

        Assert.Equal(RequiredChecks, checks.HandChecks)
        Assert.Equal(selected.Arms, checks.Arms)
        Assert.Empty effects

    let private policyModel stage armPhase =
        { offlineModel () with
            Session = Connected None
            Arms = ArmsConnected(armTelemetry armPhase true)
            ClearWorkspace = true
            Workspace =
                { TaskWorkspace.empty with
                    TableMode = MeasuredTable }
            Policy =
                { PolicyTrial.empty with
                    Stage = stage
                    TableHeight = "0.7"
                    TableFootprint = "1.2 1.8 -0.5 0.5" } }

    let private policyPlan () : PolicyPlan =
        { Id = System.Guid.NewGuid()
          Digest = String.replicate 64 "d"
          ModelId = String.replicate 64 "a"
          Epoch = 1L
          Json = "{}" }

    [<Fact>]
    let policyInitializationDoesNotStartTrajectory () =
        let _, denied = ControllerState.update PolicyInitialize (offlineModel ())
        Assert.Empty denied

        let updated, effects =
            ControllerState.update PolicyInitialize (policyModel PolicyDisconnected ReadOnlyArms)

        Assert.Equal(PolicyInitializing, updated.Policy.Stage)
        Assert.Equal<ControllerEffect list>([ StopWheels; SendArmCommand(PolicyCommand InitializePolicy) ], effects)

    [<Fact>]
    let simulatorCompletionRequestsMatchingReceiptWithoutExecution () =
        let plan = policyPlan ()
        let initial = policyModel (PolicyPreviewing plan) ReadyArmPlan

        let unchanged, stale =
            ControllerState.update (PolicyPreviewChecked(System.Guid.NewGuid(), Ok())) initial

        Assert.Empty stale
        Assert.Equal(initial.Policy, unchanged.Policy)

        let updated, effects =
            ControllerState.update (PolicyPreviewChecked(plan.Id, Ok())) initial

        Assert.Equal(PolicyPreviewing plan, updated.Policy.Stage)

        Assert.Equal<ControllerEffect list>(
            [ SendArmCommand(PolicyCommand(ConfirmPolicyPreview(plan.Id, plan.Digest))) ],
            effects
        )

    [<Fact>]
    let reviewedPolicyRequiresSceneConfirmationAndExplicitStart () =
        let plan = policyPlan ()
        let initial = policyModel (PolicyPreviewing plan) ReadyArmPlan

        let payload =
            System.Text.Json.JsonSerializer.Serialize
                {| kind = "previewed"
                   id = string plan.Id
                   digest = plan.Digest |}

        let reviewed, reviewEffects =
            ControllerState.update (PolicyDataReceived payload) initial

        Assert.Empty reviewEffects
        Assert.Equal(PolicyReviewed plan, reviewed.Policy.Stage)
        Assert.False reviewed.Policy.SceneClear
        let _, refused = ControllerState.update PolicyRunSegment reviewed
        Assert.Empty refused
        let confirmed, _ = ControllerState.update (PolicySceneClearChanged true) reviewed
        let running, effects = ControllerState.update PolicyRunSegment confirmed
        Assert.Equal(PolicyExecuting plan.Id, running.Policy.Stage)
        Assert.False running.Policy.SceneClear

        Assert.Equal<ControllerEffect list>(
            [ SendArmCommand(PolicyCommand(ExecutePolicySegment(plan.Id, plan.Digest))) ],
            effects
        )

        let _, genericStart = ControllerState.update StartReviewedPlan confirmed
        Assert.Empty genericStart

    [<Fact>]
    let policyCompletionRepeatsObservationWithoutMovement () =
        let id = System.Guid.NewGuid()
        let initial = policyModel (PolicyExecuting id) HoldingArms

        let payload =
            System.Text.Json.JsonSerializer.Serialize
                {| kind = "segment_complete"
                   id = string id |}

        let updated, effects = ControllerState.update (PolicyDataReceived payload) initial

        match updated.Policy.Stage, effects with
        | PolicyCapturing request, [ CapturePolicyCameras captured ] -> Assert.Equal(request, captured)
        | _ -> failwithf "Expected only a new observation, got %A" effects

        Assert.False updated.Policy.SceneClear

    [<Fact>]
    let stopAndChangedTaskDiscardLatePolicyInference () =
        let id = System.Guid.NewGuid()
        let initial = policyModel (PolicyPredicting(id, "{}", "Old task")) HoldingArms
        let stopped, _ = ControllerState.update Stop initial

        let late, effects =
            ControllerState.update (PolicyPredictionReady(id, Ok([], []))) stopped

        Assert.Empty effects
        Assert.Equal(PolicyIdle, late.Policy.Stage)

        let changed, stopEffects =
            ControllerState.update (PolicyTaskChanged "New task") initial

        Assert.Contains(StopArms, stopEffects)

        let _, lateEffects =
            ControllerState.update (PolicyPredictionReady(id, Ok([], []))) changed

        Assert.Empty lateEffects

    [<Fact>]
    let simulatorFocusRetainsPreviewAndExecutionFocusLossInvalidatesCycle () =
        let plan = policyPlan ()
        let initial = policyModel (PolicyPreviewing plan) ReadyArmPlan

        let retained, _ =
            ControllerState.update (ControlStopObserved WindowDeactivated) initial

        Assert.Equal(PolicyPreviewing plan, retained.Policy.Stage)

        let executing =
            { initial with
                Policy =
                    { initial.Policy with
                        Stage = PolicyExecuting plan.Id } }

        let stopped, _ =
            ControllerState.update (ControlStopObserved WindowDeactivated) executing

        Assert.Equal(PolicyIdle, stopped.Policy.Stage)

    [<Fact>]
    let cameraLossInvalidatesPolicyReviewAndStops () =
        let initial = policyModel (PolicyReviewed(policyPlan ())) ReadyArmPlan

        let updated, effects =
            ControllerState.update (VideoChanged(VideoFailed "camera lost")) initial

        match updated.Policy.Stage with
        | PolicyFailed _ -> ()
        | other -> failwithf "Review retained after camera loss: %A" other

        Assert.Contains(StopArms, effects)
        Assert.False updated.Policy.SceneClear

    [<Fact>]
    let newConnectionGenerationDiscardsPolicyReview () =
        let initial = policyModel (PolicyReviewed(policyPlan ())) ReadyArmPlan

        let updated, _ =
            ControllerState.update (ArmsChanged(ArmsConnected(armTelemetry HoldingArms true))) initial

        Assert.Equal(PolicyDisconnected, updated.Policy.Stage)
        Assert.False updated.Policy.SceneClear

    [<Fact>]
    let ``remote timeout change persists while idle and cannot grant motion`` () =
        let initial = offlineModel ()
        let changed, effects = ControllerState.update (RemoteTimeoutChanged 2000) initial
        Assert.Equal(2000, changed.Settings.RemoteTimeoutMilliseconds)

        Assert.True(
            effects
            |> List.exists (function
                | SavePreferences _ -> true
                | _ -> false)
        )

        Assert.False(
            effects
            |> List.exists (function
                | SendArmCommand _
                | ArmWheels -> true
                | _ -> false)
        )

        let online =
            { changed with
                Session = Connected None }

        let ignored, effects = ControllerState.update (RemoteTimeoutChanged 250) online
        Assert.Equal(250, ignored.Settings.RemoteTimeoutMilliseconds)
        Assert.Single effects |> ignore
        let invalid, effects = ControllerState.update (RemoteTimeoutChanged 2001) initial
        Assert.Equal(500, invalid.Settings.RemoteTimeoutMilliseconds)
        Assert.True(invalid.Error.IsSome)
        Assert.Empty effects


    [<Fact>]
    let ``endpoint tolerance saves while connected and idle without granting authority`` () =
        let initial = offlineModel ()

        let changed, effects =
            ControllerState.update (EndpointJointToleranceChanged 0.75) initial

        Assert.Equal(0.75, changed.Settings.EndpointJointToleranceDegrees)

        Assert.True(
            effects
            |> List.exists (function
                | SavePreferences _ -> true
                | _ -> false)
        )

        Assert.False(
            effects
            |> List.exists (function
                | SendArmCommand _
                | ArmWheels -> true
                | _ -> false)
        )

        let online =
            { changed with
                Session = Connected None }

        let ignored, effects =
            ControllerState.update (EndpointJointToleranceChanged 0.90) online

        Assert.Equal(0.90, ignored.Settings.EndpointJointToleranceDegrees)
        Assert.Single effects |> ignore

        let invalid, effects =
            ControllerState.update (EndpointJointToleranceChanged 1.01) initial

        Assert.Equal(0.60, invalid.Settings.EndpointJointToleranceDegrees)
        Assert.True invalid.Error.IsSome
        Assert.Empty effects

    let private pendingNudge () =
        let arm = armTelemetry HoldingArms true

        let initial =
            { offlineModel () with
                Session = Connected None
                Arms = ArmsConnected arm
                ClearWorkspace = true
                JointStepDegrees = "0.5" }

        let pending, effects =
            ControllerState.update (NudgeJointStep(LeftArm, Wrist1, IncreaseAngle)) initial

        let request = pending.JointNudge.Value.Request

        let target =
            { arm.Measured with
                Left =
                    arm.Measured.Left
                    |> List.mapi (fun i q -> if i = 4 then q + request.Delta else q) }

        let plan: ArmPlanPreview =
            { Id = System.Guid.NewGuid()
              Epoch = arm.Epoch
              ModelId = arm.ModelId
              Planner = AppFSharpPlanner
              Start = arm.Measured
              Target = target
              Duration = System.TimeSpan.FromSeconds 1.
              TipStart = []
              ElapsedSeconds = None
              TipTarget = [] }

        initial, pending, request, plan, effects

    [<Fact>]
    let ``one click requests exactly one nudge without enabling or bypassing validation`` () =
        let _, pending, request, _, effects = pendingNudge ()

        Assert.Equal<ControllerEffect list>(
            [ SendJointNudgeCommand(request.Id, PlanArmAction(AdjustJoint(LeftArm, Wrist1, request.Delta))) ],
            effects
        )

        let again, queued =
            ControllerState.update (NudgeJointStep(LeftArm, Wrist1, IncreaseAngle)) pending

        Assert.Empty queued
        Assert.Equal(pending.JointNudge, again.JointNudge)

    let private nudgePlanning pending =
        let arm = pending.Arms.Telemetry.Value

        ControllerState.update (ArmStatusReported { arm with Phase = PlanningArms }) pending
        |> fst

    let private nudgeReady pending plan =
        let arm = pending.Arms.Telemetry.Value

        ControllerState.update
            (ArmStatusReported
                { arm with
                    Phase = ReadyArmPlan
                    Plan = Some plan })
            pending

    [<Fact>]
    let ``only the matching accepted joint step starts once`` () =
        let _, pending, request, plan, _ = pendingNudge ()
        let _, tooEarly = nudgeReady pending plan
        Assert.Empty tooEarly
        let planning = nudgePlanning pending
        let starting, effects = nudgeReady planning plan
        Assert.Equal<ControllerEffect list>([ SendJointNudgeCommand(request.Id, StartArmPlan plan.Id) ], effects)
        let _, repeated = nudgeReady starting plan
        Assert.Empty repeated

        match starting.JointNudge with
        | Some(StartingJointNudge(actual, id)) ->
            Assert.Equal(request, actual)
            Assert.Equal(plan.Id, id)
        | _ -> failwith "Accepted nudge should await execution acknowledgement"

    [<Fact>]
    let ``changed target other joints and model cannot gain nudge authority`` () =
        let _, pending, _, plan, _ = pendingNudge ()

        let variants =
            [ { plan with Target = plan.Start }
              { plan with
                  Target =
                      { plan.Target with
                          Right = 0.01 :: List.tail plan.Target.Right } }
              { plan with
                  Start =
                      { plan.Start with
                          Left = 0.1 :: List.tail plan.Start.Left } }
              { plan with
                  ModelId = String.replicate 64 "b" }
              { plan with Epoch = plan.Epoch + 1L } ]

        for replacement in variants do
            let rejected, effects = nudgeReady (nudgePlanning pending) replacement
            Assert.True rejected.JointNudge.IsNone
            Assert.True rejected.Error.IsSome
            Assert.Equal<ControllerEffect list>([ StopArms ], effects)

    [<Fact>]
    let ``stop focus loss disconnect and edits cancel nudges and late plans stay idle`` () =
        let _, pending, _, plan, _ = pendingNudge ()

        for message in
            [ Stop
              Disconnect
              ControlStopObserved WindowDeactivated
              ControlStopObserved TextEntryFocused
              JointStepDegreesChanged "1" ] do
            let cancelled, _ = ControllerState.update message (nudgePlanning pending)
            Assert.True cancelled.JointNudge.IsNone
            let late, effects = nudgeReady cancelled plan
            Assert.True late.JointNudge.IsNone

            Assert.DoesNotContain(
                effects,
                fun effect ->
                    match effect with
                    | SendJointNudgeCommand(_, StartArmPlan _) -> true
                    | _ -> false
            )

    [<Fact>]
    let ``nudge binding rejects new epochs geometry and scene settings`` () =
        let _, pending, _, _, _ = pendingNudge ()
        let arm = pending.Arms.Telemetry.Value

        for changed in
            [ { pending with
                  Arms = ArmsConnected { arm with Epoch = arm.Epoch + 1L } }
              { pending with
                  Arms =
                      ArmsConnected
                          { arm with
                              Generation = System.Guid.NewGuid() } }
              { pending with
                  Workspace =
                      { pending.Workspace with
                          TipHeightEnabled = not pending.Workspace.TipHeightEnabled } }
              { pending with
                  Policy =
                      { pending.Policy with
                          TableHeight = "0.9" } }
              { pending with
                  Operator =
                      { pending.Operator with
                          Token = Some(System.Guid.NewGuid()) } } ] do
            let stopped, effects = ControllerState.update SynchronizeJointNudge changed
            Assert.True stopped.JointNudge.IsNone
            Assert.Equal<ControllerEffect list>([ StopArms ], effects)

    [<Fact>]
    let ``nudge rejection and expired intent report failure without starting`` () =
        let _, pending, request, _, _ = pendingNudge ()
        let planning = nudgePlanning pending
        let arm = planning.Arms.Telemetry.Value

        let rejected, effects =
            ControllerState.update
                (ArmStatusReported
                    { arm with
                        Phase = HoldingArms
                        Reason = "Plan rejected: collision" })
                planning

        Assert.True rejected.JointNudge.IsNone
        Assert.Equal(Some "Plan rejected: collision", rejected.Error)
        Assert.Equal<ControllerEffect list>([ StopArms ], effects)

        let stale =
            { request with
                RequestedAt = request.RequestedAt - 31L * System.Diagnostics.Stopwatch.Frequency }

        let expired, effects =
            ControllerState.update
                SynchronizeJointNudge
                { pending with
                    JointNudge = Some(PlanningJointNudge(stale, false)) }

        Assert.True expired.JointNudge.IsNone
        Assert.Contains("timed out", expired.Error.Value)
        Assert.Equal<ControllerEffect list>([ StopArms ], effects)

    [<Fact>]
    let ``nudge tracks robot movement then returns to holding without scheduling another`` () =
        let _, pending, _, plan, _ = pendingNudge ()
        let starting, _ = nudgeReady (nudgePlanning pending) plan
        let arm = starting.Arms.Telemetry.Value

        let moving, effects =
            ControllerState.update (ArmStatusReported { arm with Phase = MovingArms }) starting

        Assert.Empty effects

        Assert.True(
            moving.JointNudge
            |> Option.exists (function
                | MovingJointNudge _ -> true
                | _ -> false)
        )

        let held, effects =
            ControllerState.update
                (ArmStatusReported
                    { arm with
                        Phase = HoldingArms
                        Plan = None
                        Reason = "Target reached; holding" })
                moving

        Assert.True held.JointNudge.IsNone
        Assert.True held.Error.IsNone
        Assert.Empty effects

    [<Fact>]
    let ``stale command callbacks cannot cancel a later nudge`` () =
        let _, pending, request, _, _ = pendingNudge ()

        let unchanged, effects =
            ControllerState.update (JointNudgeCommandQueued(System.Guid.NewGuid(), Error "late")) pending

        Assert.Equal(pending.JointNudge, unchanged.JointNudge)
        Assert.Empty effects

        let failed, effects =
            ControllerState.update (JointNudgeCommandQueued(request.Id, Error "channel closed")) pending

        Assert.True failed.JointNudge.IsNone
        Assert.Equal(Some "channel closed", failed.Error)
        Assert.Equal<ControllerEffect list>([ StopArms ], effects)

    [<Fact>]
    let ``joint readiness explains stopped wheels rather than silently disabling controls`` () =
        let initial, _, _, _, _ = pendingNudge ()

        let wheelsStopped =
            { initial with
                ClearWorkspace = false
                Operator =
                    { initial.Operator with
                        Supported = true
                        Stage = OperatorProblem "Wheels stopped" } }

        match ControllerState.jointNudgeStep wheelsStopped with
        | Error reason -> Assert.Contains("Enable joint controls", reason)
        | Ok _ -> failwith "Stopped wheels must not silently authorize arm nudges"

        let ready =
            { wheelsStopped with
                Operator =
                    { wheelsStopped.Operator with
                        Stage = OperatorReady ArmsMode } }

        Assert.True(ControllerState.jointNudgeStep ready |> Result.isOk)

    [<Fact>]
    let ``joint enable retries offline feedback without granting motion authority`` () =
        let initial =
            { offlineModel () with
                Session = Connected None
                Arms = ArmsOffline "Wrist reference unresolved" }

        Assert.Equal(Some ReconnectArmTelemetry, OperatorControls.jointEnableAction initial)
        let _, effects = ControllerState.update ReconnectArmTelemetry initial
        Assert.Equal<ControllerEffect list>([ StartArmConnection ], effects)
        Assert.True(ControllerState.jointNudgeStep initial |> Result.isError)
        Assert.True((OperatorControls.jointEnableAction { initial with Arms = ArmsConnecting }).IsNone)

        let connected =
            { initial with
                Arms = ArmsConnected(armTelemetry ReadOnlyArms false) }

        Assert.Equal(Some(Operator PrepareJointControls), OperatorControls.jointEnableAction connected)

    [<Fact>]
    let ``enable joint controls uses Arms handshake and preserves the current panel`` () =
        let initial, _, _, _, _ = pendingNudge ()

        for page, isOpen in [ SetupPage, false; TasksPage, true ] do
            let initial =
                { initial with
                    ClearWorkspace = false
                    Workspace = { initial.Workspace with Page = page }
                    PosePanel =
                        { initial.PosePanel with
                            IsOpen = isOpen
                            Tab = AdvancedPosesTab }
                    Operator =
                        { initial.Operator with
                            Supported = true } }

            let prepared, effects = OperatorControls.update PrepareJointControls initial
            Assert.Equal(page, prepared.Workspace.Page)
            Assert.Equal(initial.PosePanel, prepared.PosePanel)
            Assert.Equal(OperatorParking ArmsMode, prepared.Operator.Stage)
            Assert.Equal(Some(SelectOperatorMode ArmsMode), prepared.Operator.Intent)

            Assert.Equal<WorkspaceEffect list>(
                [ CancelTaskRequests; ParkForOperator prepared.Operator.Token.Value ],
                effects
            )

            Assert.True prepared.JointNudge.IsNone

    [<Fact>]
    let torqueRecoveryInPreviewKeepsTelemetryAndSession () =
        let initial = offlineModel ()

        let ready =
            { initial with
                Session = Connected None
                Operator =
                    { initial.Operator with
                        NamedPosePreviewOnly = true }
                TorqueReleaseConfirmed = true }

        for message in
            [ ConfirmTorqueRelease true
              ReleaseArmTorque
              ReleaseSingleArm LeftArm
              ReleaseSingleArm RightArm
              RestoreArmPair ] do
            let result, effects = ControllerState.update message ready
            Assert.Empty effects
            Assert.False result.TorqueReleasePending
            Assert.Equal(Ready, result.Session.Stage)

    [<Theory>]
    [<InlineData(false)>]
    [<InlineData(true)>]
    let ``torque recovery requires confirmation and keeps the robot session`` jetson =
        let initial = offlineModel ()

        let ready =
            { initial with
                Session = Connected None
                Operator =
                    { initial.Operator with
                        JetsonNamedPoses = jetson } }

        let _, denied = ControllerState.update ReleaseArmTorque ready
        Assert.Empty denied
        let confirmed, _ = ControllerState.update (ConfirmTorqueRelease true) ready
        let pending, effects = ControllerState.update ReleaseArmTorque confirmed
        Assert.True pending.TorqueReleasePending
        Assert.False pending.TorqueReleaseConfirmed
        Assert.Equal<ControllerEffect list>([ ReleaseArmTorqueOnRobot ], effects)
        let _, duplicate = ControllerState.update ReleaseArmTorque pending
        Assert.Empty duplicate
        let finished, effects = ControllerState.update (TorqueReleaseFinished(Ok())) pending
        Assert.Empty effects
        Assert.Equal(Ready, finished.Session.Stage)
        let _, reconnect = ControllerState.update ReconnectArmTelemetry finished
        Assert.Equal<ControllerEffect list>([ StartArmConnection ], reconnect)

    [<Fact>]
    let ``single arm controls require a matching torque acknowledgement`` () =
        let ready =
            { offlineModel () with
                Session = Connected None }

        let _, effects = ControllerState.update (ReleaseSingleArm RightArm) ready
        Assert.Empty effects
        let supported, _ = ControllerState.update (ConfirmTorqueRelease true) ready
        let pending, effects = ControllerState.update (ReleaseSingleArm RightArm) supported
        Assert.False pending.ArmScopeVerified
        let request = pending.ArmScopeChange.Value
        Assert.Equal<ControllerEffect list>([ ChangeArmPairOnRobot(request, Some RightArm) ], effects)

        let ignored, _ =
            ControllerState.update (ArmPairChanged(System.Guid.NewGuid(), Some RightArm, Ok())) pending

        Assert.False ignored.ArmScopeVerified

        let failed, _ =
            ControllerState.update (ArmPairChanged(request, Some RightArm, Error "no acknowledgement")) pending

        let _, recoveryEffects = ControllerState.update ReconnectArmTelemetry failed
        Assert.Empty recoveryEffects

        let released, releaseEffects =
            ControllerState.update (ArmPairChanged(request, Some RightArm, Ok())) pending

        Assert.True released.ArmScopeVerified
        Assert.Equal(Some RightArm, released.ReleasedArm)
        Assert.Equal<ControllerEffect list>([ StartArmConnection ], releaseEffects)

        let readOnly =
            { released with
                Arms = ArmsConnected(armTelemetry ReadOnlyArms false)
                Operator =
                    { released.Operator with
                        Supported = true } }

        let _, releasedSideEffects =
            OperatorControls.update (PrepareSingleArmJoints RightArm) readOnly

        Assert.Empty releasedSideEffects

        let leftPrepared, poweredSideEffects =
            OperatorControls.update (PrepareSingleArmJoints LeftArm) readOnly

        Assert.Equal(Some(SelectOperatorMode ArmsMode), leftPrepared.Operator.Intent)
        Assert.NotEmpty poweredSideEffects

        let _, nudgeEffects =
            ControllerState.update (NudgeJointStep(RightArm, Wrist1, IncreaseAngle)) released

        Assert.Empty nudgeEffects
        let restoring, effects = ControllerState.update RestoreArmPair released
        let restoration = restoring.ArmScopeChange.Value
        Assert.Equal<ControllerEffect list>([ ChangeArmPairOnRobot(restoration, None) ], effects)

        let restored, _ =
            ControllerState.update (ArmPairChanged(restoration, None, Ok())) restoring

        Assert.True restored.ArmScopeVerified
        Assert.Equal(None, restored.ReleasedArm)

    [<Fact>]
    let ``native Jog only starts from a trusted disconnected real session`` () =
        let initial = offlineModel ()

        let offline =
            { initial with
                Mode = RealRobot
                Settings =
                    { initial.Settings with
                        HostKey = "SHA256:trusted" } }

        for blocked in
            [ initial
              { offline with Mode = SimulatedRobot }
              { offline with
                  Session = Connected None }
              { offline with
                  Session = Disconnecting "Releasing hardware" }
              { offline with
                  TorqueReleasePending = true } ] do
            let _, effects = ControllerState.update StartNativeJog blocked
            Assert.Empty effects

        let pending, effects = ControllerState.update StartNativeJog offline
        Assert.True pending.JogPending
        Assert.Equal<ControllerEffect list>([ StartNativeJogOnRobot(offline.Settings, offline.Secrets) ], effects)

        for action in [ StartNativeJog; Connect; Disconnect ] do
            let ignored, effects = ControllerState.update action pending
            Assert.True ignored.JogPending
            Assert.Equal(Offline, ignored.Session.Stage)
            Assert.Empty effects

        let refused, _ =
            ControllerState.update (NativeJogFinished(Error "Motor fault")) pending

        Assert.False refused.JogPending
        Assert.Equal(Some "Motor fault", refused.JogStatus)
        Assert.Equal(Some "Motor fault", refused.Error)

        let accepted, _ = ControllerState.update (NativeJogFinished(Ok())) pending
        Assert.False accepted.JogPending
        Assert.Contains("Jog is ready", accepted.JogStatus.Value)
        Assert.Equal(Offline, accepted.Session.Stage)
