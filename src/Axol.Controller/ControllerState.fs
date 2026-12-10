namespace Axol.Controller

open System
open System.Diagnostics
open System.Globalization
open Axol.Client
open Elmish

type InputContext =
    { Active: bool
      Minimized: bool
      EditingText: bool }

module ControllerPolicy =
    let canDrive context =
        context.Active && not context.Minimized && not context.EditingText

    let canArm snapshot =
        snapshot.Connection = ConnectionState.Connected
        && (snapshot.Robot
            |> Option.exists (fun robot -> not robot.Armed && robot.Fault.IsNone))

type JointStepDirection =
    | IncreaseAngle
    | DecreaseAngle

type ControlStopCause =
    | KeyboardStop
    | WindowDeactivated
    | TextEntryFocused
    | ReadOnlyTextSelectedDuringMovement
    | WindowClosing

module JointControl =
    let stepRadians (text: string) =
        match Double.TryParse(text, NumberStyles.Float, CultureInfo.InvariantCulture) with
        | true, degrees when Double.IsFinite degrees && degrees > 0.0 && degrees <= 5.0 -> Ok(degrees * Math.PI / 180.0)
        | _ -> Error "Enter a joint step greater than zero and at most 5 degrees."

    let canPlan (value: ArmTelemetry) =
        // Request planning from the latest robot readings; do not flicker UI
        // buttons on telemetry timing. The adapter validates freshness at request.
        value.Enabled
        && value.Fault.IsNone
        && (value.Phase = HoldingArms || value.Phase = ReadyArmPlan)

type PosePanelTab =
    | PosesTab
    | PositionRobotTab
    | AdvancedPosesTab

type PoseSceneChecks =
    | CheckPoseScene
    | OverridePoseScene

type PosePanelMessage =
    | OpenPosePanel of PosePanelTab option
    | ClosePosePanel
    | SelectPosePanelTab of PosePanelTab
    | SelectDefaultPose of Axol.Motion.DefaultPose
    | SetTableReadySplay of bool
    | SetPoseSceneChecks of PoseSceneChecks
    | ExpandPoseSection of string * bool
    | EditPoseTable
    | ReturnToPosePanel

type PosePanelState =
    { IsOpen: bool
      ReturnPage: WorkspacePage
      EditingTable: bool
      Tab: PosePanelTab
      PreparationPlanId: Guid option
      Selected: Axol.Motion.DefaultPose option
      SplayTableReady: bool
      SceneChecks: PoseSceneChecks
      Expanded: Set<string> }

module PosePanelState =
    let empty =
        { IsOpen = false
          ReturnPage = TasksPage
          EditingTable = false
          Tab = PosesTab
          PreparationPlanId = None
          Selected = None
          SplayTableReady = false
          SceneChecks = CheckPoseScene
          Expanded = Set.empty }

    let tableReady (panel: PosePanelState) =
        if panel.SplayTableReady then
            Axol.Motion.TableReadySplayed
        else
            Axol.Motion.TableReady

    let locked (preparation: PreparationState) (arms: ArmSnapshot) =
        match preparation.Stage with
        | PlanningPreparation _
        | ReviewingPreparation
        | ExecutingPreparation _
        | CarryReady
        | EnteringPositioning
        | PositioningHold _
        | ParkingPositioning _
        | ConfirmPreparationGeometry _ -> true
        | _ ->
            arms.Telemetry
            |> Option.exists (fun arm ->
                List.contains arm.Phase [ PlanningArms; ReadyArmPlan; MovingArms; PositioningHoldingArms ])

    let activeTab (preparation: PreparationState) (arms: ArmSnapshot) fallback =
        match preparation.Stage with
        | PlanningPreparation(MoveToDefault _)
        | ExecutingPreparation(MoveToDefault _)
        | DefaultPoseReached _ -> PosesTab
        | PreparationInterrupted when preparation.Plan.IsNone -> fallback
        | PreparationIdle ->
            if
                arms.Telemetry
                |> Option.exists (fun arm -> arm.Plan.IsSome || arm.Phase = PlanningArms || arm.Phase = MovingArms)
            then
                AdvancedPosesTab
            else
                fallback
        | PreparationComplete ->
            match preparation.Plan |> Option.map _.Kind with
            | Some(MoveToDefault _) -> PosesTab
            | _ -> PositionRobotTab
        | _ ->
            match preparation.Plan |> Option.map _.Kind with
            | Some(MoveToDefault _) -> PosesTab
            | _ -> PositionRobotTab

module PositioningInput =
    let permitted
        (context: InputContext)
        (panel: PosePanelState)
        (workspace: TaskWorkspace)
        (arms: ArmSnapshot)
        : bool =
        ControllerPolicy.canDrive context
        && panel.IsOpen
        && panel.Tab = PositionRobotTab
        && (match Preparation.binding workspace.Preparation, arms.Telemetry with
            | Some binding, Some arm ->
                arm.Phase = PositioningHoldingArms
                && arm.Fault.IsNone
                && binding.ArmGeneration = arm.Generation
                && binding.ArmEpoch = arm.Epoch
                && binding.ModelId = arm.ModelId
            | _ -> false)

type OperatorMode =
    | ArmsMode
    | WheelsMode

type OperatorIntent =
    | SelectOperatorMode of OperatorMode
    | MoveOperatorPose of Axol.Motion.DefaultPose
    | PreviewOperatorPose of Axol.Motion.DefaultPose
    | ReviewStereoRoute of reducedMargin: bool
    | HoldForStereoReview of reducedMargin: bool
    | AdjustTableHeight
    | MoveReviewedStereo of planId: Guid
    | LiftForClearance of execute: bool
    | PreviewElbowSplay
    | MoveReviewedElbowSplay of Guid
    | StartOperatorTask of Guid

type OperatorStage =
    | OperatorInactive
    | OperatorAwaitSupport of OperatorMode
    | OperatorCheckingModels of TaskCard
    | OperatorParking of OperatorMode
    | OperatorPreparing of OperatorMode
    | OperatorWaitingNeutral of HeldPoseBinding
    | OperatorAdjustingHeight of HeldPoseBinding
    | OperatorReady of OperatorMode
    | OperatorProblem of string

type OperatorState =
    { Supported: bool
      RecoverySupported: bool
      NamedPosePreviewOnly: bool
      JetsonNamedPoses: bool
      ElbowSplaySupported: bool
      SplayedTableReadySupported: bool
      SceneOverrideSupported: bool
      StereoReviewSupported: bool
      DepthSupported: bool
      RetractionSupported: bool
      Stage: OperatorStage
      Token: Guid option
      Intent: OperatorIntent option
      Request: Guid option
      ExecutingPoseId: Guid option
      PreviewDestination: Axol.Motion.DefaultPose option
      DepthRequest: Guid option
      GrippersInitialized: bool
      Notice: string }

module OperatorStateDefaults =
    let empty =
        { Supported = false
          RecoverySupported = false
          NamedPosePreviewOnly = false
          JetsonNamedPoses = false
          ElbowSplaySupported = false
          SplayedTableReadySupported = false
          SceneOverrideSupported = false
          StereoReviewSupported = false
          DepthSupported = false
          RetractionSupported = false
          Stage = OperatorInactive
          Token = None
          Intent = None
          Request = None
          ExecutingPoseId = None
          PreviewDestination = None
          DepthRequest = None
          GrippersInitialized = false
          Notice = "Select Arms or Wheels." }

type OperatorMessage =
    | PrepareJointControls
    | PrepareSingleArmJoints of ArmSide
    | RequestOperator of OperatorIntent
    | OperatorParked of Guid * Result<RobotStatus, string>
    | OperatorModelsChecked of Guid * string * string * string * ServiceReadiness * Result<unit, string>
    | OperatorBasePrepared of Guid * Result<unit, string>
    | OperatorWire of string
    | OperatorTransportFailed of Guid * string
    | OperatorMotionStopped of request: Guid * generation: Guid * reason: string
    | OpenOperatorDetails
    | OperatorRetry
    | SaveOperatorTable
    | StartOperatorDraft
    | PreviewOperatorDraft

type JointNudgeRequest =
    { Id: Guid
      Generation: Guid
      Epoch: int64
      ModelId: string
      Side: ArmSide
      Joint: ArmJoint
      Delta: float
      Measured: ArmPose
      RequestedAt: int64
      OperatorToken: Guid option
      TableMode: TaskTableMode
      HeightEnabled: bool
      TableHeight: string
      TableFootprint: string }

type JointNudgeState =
    | PlanningJointNudge of JointNudgeRequest * planningObserved: bool
    | StartingJointNudge of JointNudgeRequest * planId: Guid
    | MovingJointNudge of JointNudgeRequest * planId: Guid

    member this.Request =
        match this with
        | PlanningJointNudge(request, _)
        | StartingJointNudge(request, _)
        | MovingJointNudge(request, _) -> request

type RobotSection =
    | RobotJoints
    | RobotPoses
    | RobotBaseAndLift
    | RobotRecovery

type Model =
    { Operator: OperatorState
      Settings: ConnectionSettings
      Secrets: LoginSecrets
      PosePanel: PosePanelState
      RobotSection: RobotSection
      SelectedJointArm: ArmSide
      SettingsOpen: bool
      Mode: RobotConnectionMode
      Session: SessionSnapshot
      Runtime: RuntimeSnapshot
      Video: VideoState
      Policy: PolicyTrial
      Workspace: TaskWorkspace
      Arms: ArmSnapshot
      ArmWorkspace: ArmWorkspaceState
      ArmText: string
      JointStepDegrees: string
      JointNudge: JointNudgeState option
      AppPlanningProgress: Axol.Motion.PlanningUpdate option
      HandPlanner: ArmPlanner
      HandChecks: FsIKChecks
      ArmProposal: ArmProposal
      ArmHistory: (string * string) list
      LatestCpuPlanning: CpuPlanningTiming option
      ArmJournal: string list
      Navigation: NavigationModel
      TorqueReleaseConfirmed: bool
      TorqueReleasePending: bool
      ReleasedArm: ArmSide option
      ArmScopeVerified: bool
      ArmScopeChange: Guid option
      JogPending: bool
      JogStatus: string option
      ClearWorkspace: bool
      Error: string option }

    member this.Simulation = this.Mode.IsSimulation

module PolicyBackendSelection =
    let canChange (model: Model) =
        model.Workspace.Run.IsNone
        && (match model.Policy.Stage with
            | PolicyExecuting _ -> false
            | _ -> true)

module OperatorPolicy =
    let armsReady (model: Model) =
        model.Operator.Supported && model.Operator.Stage = OperatorReady ArmsMode

    let active (model: Model) =
        model.Operator.Supported
        && model.Operator.Token.IsSome
        && model.Operator.Intent.IsSome

type Msg =
    | OpenRobotSection of RobotSection
    | SelectJointArm of ArmSide
    | Operator of OperatorMessage
    | PoseControls of PosePanelMessage
    | Work of WorkspaceMessage
    | PolicyInitialize
    | PolicyObserve
    | PolicyTaskChanged of string
    | PolicyEndpointChanged of string
    | PolicyTableHeightChanged of string
    | PolicyTableFootprintChanged of string
    | PolicyRepeatChanged of bool
    | PolicySceneClearChanged of bool
    | PolicyCamerasCaptured of Guid * Result<string, string>
    | PolicyPredictionReady of Guid * Result<float list * float list list, string>
    | PolicyDataReceived of string
    | PolicyPreviewLoaded of Guid * Result<unit, string>
    | PolicyCheckPreview
    | PolicyPreviewChecked of Guid * Result<unit, string>
    | PolicyRunSegment
    | PolicyStartServer
    | PolicyServerStarted of Result<string, string>
    | SettingsChanged of ConnectionSettings
    | RemoteTimeoutChanged of int
    | TableReadyElbowSpeedChanged of float
    | LiveTrackingChanged of int
    | EndpointJointToleranceChanged of float
    | HostChanged of string
    | UsernameChanged of string
    | UseSshPasswordForSudoChanged of bool
    | RememberPasswordChanged of bool
    | PasswordChanged of string
    | SudoPasswordChanged of string
    | ToggleSettings
    | SaveSettings
    | TrustHostKey
    | SessionChanged of SessionSnapshot
    | AppPlanningProgressChanged of Axol.Motion.PlanningUpdate
    | RuntimeChanged of RuntimeSnapshot
    | VideoChanged of VideoState
    | ActionFinished of Result<unit, string>
    | CopyErrorText of string
    | ClipboardFinished of Result<unit, string>
    | Connect
    | SelectRobotMode of RobotConnectionMode
    | ConnectRequestFinished of RobotConnectionMode * Result<unit, string>
    | Arm
    | Stop
    | Disconnect
    | InputRejected of string
    | ArmsChanged of ArmSnapshot
    | ArmStatusReported of ArmTelemetry
    | ControlStopObserved of ControlStopCause
    | ControlsSampled of RuntimeSnapshot * ArmSnapshot
    | WorkspaceLoaded of ArmWorkspaceState
    | ArmChatSettingsChanged of ArmChatSettings
    | ArmChatBaseUrlChanged of string
    | ArmChatModelChanged of string
    | SaveArmSettings
    | ArmTextChanged of string
    | CopyCosmosChat
    | CpuPlanningMeasured of CpuPlanningTiming
    | CopyArmDiagnostics
    | ClearCosmosChat
    | JointStepDegreesChanged of string
    | SelectHandPlanner of ArmPlanner
    | SelectFsIKChecks of FsIKChecks
    | PlanTrainingReadyPose
    | PlanJointStep of ArmSide * ArmJoint * JointStepDirection
    | NudgeJointStep of ArmSide * ArmJoint * JointStepDirection
    | JointNudgeCommandQueued of Guid * Result<unit, string>
    | SynchronizeJointNudge
    | CancelJointNudge
    | WorkspaceClearChanged of bool
    | AskCosmos
    | CosmosFinished of Guid * Guid * Result<ArmChatReply, string>
    | EnableArms
    | ConfirmTorqueRelease of bool
    | ReleaseArmTorque
    | ReleaseSingleArm of ArmSide
    | RestoreArmPair
    | ArmPairChanged of Guid * ArmSide option * Result<unit, string>
    | TorqueReleaseFinished of Result<unit, string>
    | ReconnectArmTelemetry
    | StartNativeJog
    | NativeJogFinished of Result<unit, string>
    | ApplyArmProposal
    | ArmCommandQueued of ArmCommand * Result<unit, string>
    | StartReviewedPlan
    | CaptureNavigationPose
    | SelectNavigationPose of Guid
    | PrepareNavigation
    | EnterNavigation
    | PrepareNavigationWheels
    | ExitNavigation
    | NavigationDestinationChanged of string
    | NavigationTargetPicked of NavigationTarget
    | NavigationClearanceChanged of bool
    | ObserveNavigation
    | NavigationObserved of Guid * Guid * NavigationTarget * Result<NavigationReply, string>
    | StartNavigationStep
    | NavigationCommandFinished of Result<unit, string>
    | CopyNavigationChat
    | ClearNavigationChat
    | ConfirmNavigationArrival

type ControllerEffect =
    | CapturePolicyCameras of Guid
    | PredictPolicy of Guid * string * string * string * string
    | OpenPolicyPreview of PolicyPlan
    | CheckPolicyPreview of PolicyPlan
    | StartPolicyModelServer
    | SavePreferences of ConnectionSettings * LoginSecrets
    | ConnectSession of ConnectionSettings * LoginSecrets * RobotConnectionMode
    | DisconnectSession
    | ArmWheels
    | StopWheels
    | StartCameras of CameraAccess
    | StopCameras
    | StartArmConnection
    | StopArms
    | ReleaseArmTorqueOnRobot
    | ChangeArmPairOnRobot of Guid * ArmSide option
    | StartNativeJogOnRobot of ConnectionSettings * LoginSecrets
    | SendArmCommand of ArmCommand
    | SendJointNudgeCommand of Guid * ArmCommand
    | SaveArmWorkspace of ArmWorkspaceState
    | InterpretArmRequest of Guid * ArmChatSettings * ArmChatRequest
    | CopyTextToClipboard of string
    | InterpretNavigation of Guid * Guid * ArmChatSettings * string * NavigationTarget
    | ExecuteNavigationStep of NavigationStep
    | PrepareNavigationBase of Guid * Guid


module PolicyState =
    let private fail error (model: Model) =
        { model with
            Policy =
                { model.Policy with
                    Stage = PolicyFailed error
                    SceneClear = false
                    Message = error }
            Error = Some error },
        []

    let private observe (model: Model) =
        match model.Arms.Telemetry, PolicyTrial.workspace model.Policy with
        | Some arms, Ok _ when
            model.Session.Stage = Ready
            && (model.ClearWorkspace || OperatorPolicy.armsReady model)
            && JointControl.canPlan arms
            ->
            let id = Guid.NewGuid()

            { model with
                Policy =
                    { model.Policy with
                        Stage = PolicyCapturing id
                        SceneClear = false
                        Message = "Capturing four fresh policy views..." }
                Error = None },
            [ CapturePolicyCameras id ]
        | _, Error error -> fail error model
        | _ -> fail "Policy observation requires initialized, holding arms and a clear stationary workspace." model

    let private configure change (model: Model) =
        let value = change model.Policy
        let active = model.Policy.Stage <> PolicyDisconnected

        { model with
            Policy =
                { value with
                    Stage = (if active then PolicyIdle else PolicyDisconnected)
                    SceneClear = false
                    Message = "Settings changed; observe again before preview." } },
        (if active then [ StopArms ] else [])

    let tryUpdate message (model: Model) =
        let update () =
            match message with
            | PolicyTaskChanged value -> configure (fun p -> { p with Task = value }) model
            | PolicyTableHeightChanged value -> configure (fun p -> { p with TableHeight = value }) model
            | PolicyTableFootprintChanged value -> configure (fun p -> { p with TableFootprint = value }) model
            | PolicyRepeatChanged value ->
                { model with
                    Policy = { model.Policy with Repeat = value } },
                []
            | PolicySceneClearChanged value ->
                { model with
                    Policy = { model.Policy with SceneClear = value } },
                []
            | PolicyStartServer -> model, [ StartPolicyModelServer ]
            | PolicyServerStarted result ->
                let text =
                    match result with
                    | Ok text -> "Model server: " + text
                    | Error error -> error

                { model with
                    Policy = { model.Policy with Message = text } },
                []
            | PolicyInitialize ->
                match model.Arms.Telemetry, TaskTableMode.workspace model.Workspace.TableMode model.Policy with
                | _, _ when model.Workspace.TableMode = ModelLed && not model.Workspace.ModelLedSupported ->
                    fail "Reconnect the matching robot adapter before preparing model-led tasks." model
                | Some arm, Ok _ when
                    model.Session.Stage = Ready
                    && (model.ClearWorkspace || OperatorPolicy.armsReady model)
                    && arm.Fault.IsNone
                    && (arm.Phase = ReadOnlyArms || JointControl.canPlan arm)
                    ->
                    { model with
                        Policy =
                            { model.Policy with
                                Stage = PolicyInitializing
                                SceneClear = false
                                Message = "Initializing full arms and grippers; cold grippers may open..." }
                        Error = None },
                    [ StopWheels; SendArmCommand(PolicyCommand InitializePolicy) ]
                | _, Error error -> fail error model
                | _ ->
                    fail
                        "Connect stationary, fault-free arms and confirm the clear workspace before initializing policy hold."
                        model
            | PolicyObserve when
                model.Policy.Stage <> PolicyDisconnected
                && model.Policy.Stage <> PolicyInitializing
                ->
                observe model
            | PolicyObserve -> fail "Initialize policy hold first." model
            | PolicyCamerasCaptured(id, result) ->
                match model.Policy.Stage, result with
                | PolicyCapturing current, Ok raw when current = id ->
                    { model with
                        Policy =
                            { model.Policy with
                                Stage = PolicyAwaitingState raw
                                Message = "Binding camera frames to measured joints..." } },
                    [ SendArmCommand(PolicyCommand(ObservePolicy(PolicyClient.cameraMetadata raw))) ]
                | PolicyCapturing current, Error error when current = id -> fail error model
                | _ -> model, []
            | PolicyPredictionReady(id, result) ->
                match model.Policy.Stage, result, PolicyTrial.workspace model.Policy with
                | PolicyPredicting(current, _, task), Ok(state, actions), Ok workspace when current = id ->
                    { model with
                        Policy =
                            { model.Policy with
                                Stage = PolicyValidating
                                Message =
                                    "Checking limits, the parked right arm, table clearance, and a 0.5-second prefix..." } },
                    [ SendArmCommand(PolicyCommand(ReviewPolicy(id, task, state, actions, workspace))) ]
                | PolicyPredicting(current, _, _), Error error, _ when current = id -> fail error model
                | _ -> model, []
            | PolicyDataReceived raw ->
                try
                    use document = System.Text.Json.JsonDocument.Parse raw
                    let value = document.RootElement

                    match value.GetProperty("kind").GetString(), model.Policy.Stage with
                    | "initialized", PolicyInitializing ->
                        { model with
                            Policy =
                                { model.Policy with
                                    Stage = PolicyIdle
                                    Message = "Policy hold initialized. Observe to propose the first segment." } },
                        []
                    | "observation", PolicyAwaitingState cameras ->
                        let observation = value.GetProperty("observation")

                        let id =
                            Guid.Parse(
                                observation.GetProperty("id").GetString()
                                |> Option.ofObj
                                |> Option.defaultValue ""
                            )

                        use expected =
                            System.Text.Json.JsonDocument.Parse(PolicyClient.cameraMetadata cameras)

                        if
                            not (
                                System.Text.Json.JsonElement.DeepEquals(
                                    expected.RootElement,
                                    observation.GetProperty("cameras")
                                )
                            )
                        then
                            fail "Observation does not match this camera snapshot." model
                        else
                            { model with
                                Policy =
                                    { model.Policy with
                                        Stage = PolicyPredicting(id, observation.GetRawText(), model.Policy.Task)
                                        Message = "Fine-tuned Cosmos is predicting 32 native action rows..." } },
                            [ PredictPolicy(
                                  id,
                                  model.Policy.Endpoint,
                                  model.Policy.Task,
                                  observation.GetRawText(),
                                  cameras
                              ) ]
                    | "plan", PolicyValidating ->
                        let plan = PolicyTrial.plan (value.GetProperty("plan"))

                        if model.Arms.Telemetry |> Option.exists (fun arms -> arms.ModelId = plan.ModelId) then
                            { model with
                                Policy =
                                    { model.Policy with
                                        Stage = PolicyPreviewing plan
                                        Message = "Play this segment in the simulator, then check its review." } },
                            [ OpenPolicyPreview plan ]
                        else
                            fail "Policy plan belongs to a different robot model." model
                    | "previewed", PolicyPreviewing plan when
                        value.GetProperty("digest").GetString() = plan.Digest
                        && value.GetProperty("id").GetString() = string plan.Id
                        ->
                        { model with
                            Policy =
                                { model.Policy with
                                    Stage = PolicyReviewed plan
                                    SceneClear = false
                                    Message =
                                        "Simulator review complete. Confirm the live scene, then explicitly run this segment." } },
                        []
                    | "segment_complete", PolicyExecuting id when value.GetProperty("id").GetString() = string id ->
                        let held =
                            { model with
                                Policy =
                                    { model.Policy with
                                        Stage = PolicyIdle
                                        SceneClear = false
                                        Message = "Segment complete; holding measured pose." } }

                        if model.Policy.Repeat then observe held else held, []
                    | _ -> model, []
                with error ->
                    fail ("Invalid policy response: " + error.Message) model
            | PolicyPreviewLoaded(id, Error error) ->
                match model.Policy.Stage with
                | PolicyPreviewing plan when plan.Id = id -> fail error model
                | _ -> model, []
            | PolicyPreviewLoaded _ -> model, []
            | PolicyCheckPreview ->
                match model.Policy.Stage with
                | PolicyPreviewing plan -> model, [ CheckPolicyPreview plan ]
                | _ -> model, []
            | PolicyPreviewChecked(id, result) ->
                match model.Policy.Stage, result with
                | PolicyPreviewing plan, Ok() when plan.Id = id ->
                    model, [ SendArmCommand(PolicyCommand(ConfirmPolicyPreview(plan.Id, plan.Digest))) ]
                | PolicyPreviewing plan, Error error when plan.Id = id ->
                    { model with
                        Policy = { model.Policy with Message = error } },
                    []
                | _ -> model, []
            | PolicyRunSegment ->
                match model.Policy.Stage, model.Arms.Telemetry with
                | PolicyReviewed plan, Some arms when
                    (model.ClearWorkspace || OperatorPolicy.armsReady model)
                    && model.Policy.SceneClear
                    && JointControl.canPlan arms
                    && arms.Phase = ReadyArmPlan
                    ->
                    { model with
                        Policy =
                            { model.Policy with
                                Stage = PolicyExecuting plan.Id
                                SceneClear = false
                                Message = "Executing approved segment; app focus and fresh authority are required." }
                        Error = None },
                    [ SendArmCommand(PolicyCommand(ExecutePolicySegment(plan.Id, plan.Digest))) ]
                | _ ->
                    fail "A completed current simulator review and a fresh live-scene confirmation are required." model
            | _ -> model, []

        match message with
        | PolicyInitialize
        | PolicyObserve
        | PolicyTaskChanged _
        | PolicyTableHeightChanged _
        | PolicyTableFootprintChanged _
        | PolicyRepeatChanged _
        | PolicySceneClearChanged _
        | PolicyCamerasCaptured _
        | PolicyPredictionReady _
        | PolicyDataReceived _
        | PolicyPreviewLoaded _
        | PolicyCheckPreview
        | PolicyPreviewChecked _
        | PolicyRunSegment
        | PolicyStartServer
        | PolicyServerStarted _ -> Some(update ())
        | _ -> None

/// Pure immutable application update. Only the effect interpreter touches resources.
module ControllerState =
    let robotIdentity (model: Model) =
        if model.Simulation then
            "simulation:" + model.Settings.Host
        else
            model.Settings.Host

    let availableStartPoses (model: Model) : SavedArmPose list =
        let modelId =
            model.Arms.Telemetry
            |> Option.map _.ModelId
            |> Option.defaultValue TrainingReadyPose.reference.ModelId

        match TrainingReadyPose.forRobot (robotIdentity model) modelId with
        | Ok pose when model.ArmWorkspace.Poses |> List.forall (fun saved -> saved.Id <> pose.Id) ->
            model.ArmWorkspace.Poses @ [ pose ]
        | _ -> model.ArmWorkspace.Poses

    let init settings (secrets: LoginSecrets) simulation (error: string option) =
        let needsSetup =
            not simulation
            && (error.IsSome || (ConnectionSettings.validate settings secrets |> Result.isError))

        { Operator = OperatorStateDefaults.empty
          Settings = settings
          Secrets = secrets
          PosePanel = PosePanelState.empty
          RobotSection = RobotJoints
          SelectedJointArm = LeftArm
          SettingsOpen = needsSetup
          Mode = if simulation then SimulatedRobot else RealRobot
          Session = SessionSnapshot.offline
          Runtime = RuntimeSnapshot.offline
          Video = VideoStopped
          Policy = PolicyTrial.empty
          Workspace =
            { TaskWorkspace.empty with
                Page = if needsSetup then SetupPage else TasksPage }
          Arms = ArmsOffline "Connect to read measured arm positions"
          ArmWorkspace =
            { Chat = ArmChatSettings.defaults
              Poses = [] }
          ArmText = ""
          JointStepDegrees = "1"
          JointNudge = None
          AppPlanningProgress = None
          HandPlanner = AppFSharpPlanner
          HandChecks = FullChecks
          ArmProposal = NoArmProposal
          ArmHistory = []
          LatestCpuPlanning = None
          ArmJournal = []
          Navigation = Navigation.empty
          TorqueReleaseConfirmed = false
          TorqueReleasePending = false
          ReleasedArm = None
          ArmScopeVerified = true
          ArmScopeChange = None
          JogPending = false
          JogStatus = None
          ClearWorkspace = false
          Error = error }

    let canSelectRobotMode (model: Model) =
        model.Session.Stage = Offline
        && model.Runtime.Connection = ConnectionState.Offline
        && not model.JogPending

    let canStartNativeJog (model: Model) =
        canSelectRobotMode model
        && not model.Simulation
        && not model.TorqueReleasePending

    let private acceptsArmTelemetry (current: ArmSnapshot) (incoming: ArmTelemetry) =
        current.Telemetry
        |> Option.forall (fun previous ->
            incoming.Generation = previous.Generation
            && (incoming.Epoch > previous.Epoch
                || (incoming.Epoch = previous.Epoch && incoming.CapturedAt >= previous.CapturedAt)))

    let private freshArms (current: ArmSnapshot) (incoming: ArmSnapshot) : ArmSnapshot =
        match incoming.Telemetry with
        | Some telemetry when not (acceptsArmTelemetry current telemetry) -> current
        | _ -> incoming

    let jointNudgeStep (model: Model) : Result<float, string> =
        if model.Session.Stage <> Ready then
            Error "Connect to Axol first."
        elif model.TorqueReleasePending || not model.ArmScopeVerified then
            Error "Confirm the arm torque configuration before using joint controls."
        elif model.JointNudge.IsSome then
            Error "Wait for this joint step to finish, or press Freeze / Hold."
        elif model.Workspace.Run.IsSome || model.Policy.Stage <> PolicyDisconnected then
            Error "Stop the task before using joint controls."
        elif Preparation.blocksTasks model.Workspace.Preparation then
            Error "Finish or cancel the current pose operation first."
        else
            match model.Arms.Telemetry with
            | None -> Error "Waiting for arm feedback."
            | Some arm when arm.Fault.IsSome -> Error("Arm fault: " + arm.Fault.Value)
            | Some _ when not (model.ClearWorkspace || OperatorPolicy.armsReady model) ->
                Error "Joint control is off. Enable joint controls to hold the current pose."
            | Some arm when not arm.Enabled || arm.Phase = ReadOnlyArms ->
                Error "Enable joint controls to hold the current pose."
            | Some arm when arm.Phase = ReadyArmPlan || arm.Plan.IsSome ->
                Error "A plan is waiting. Press Freeze / Hold to discard it before nudging."
            | Some arm when arm.Phase <> HoldingArms -> Error "Wait for the arms to finish preparing or moving."
            | Some _ -> JointControl.stepRadians model.JointStepDegrees

    let proposalForPlanning (model: Model) =
        if model.Session.Stage <> Ready then
            Error "Connect to the robot before applying a proposal."
        elif not (model.ClearWorkspace || OperatorPolicy.armsReady model) then
            Error "Check the clear-workspace confirmation above Enable Arms / Hold."
        else
            match model.Arms.Telemetry, model.ArmProposal with
            | None, _ -> Error "Wait for the arm connection and measured joints."
            | Some telemetry, _ when telemetry.Fault.IsSome -> Error("Arm fault: " + telemetry.Fault.Value)
            | Some telemetry, _ when not telemetry.Enabled ->
                Error "Press Enable Arms / Hold, then wait for holding status."
            | Some telemetry, _ when telemetry.Phase = PlanningArms ->
                Error "Planning is running; initial IK warmup may take several minutes."
            | Some telemetry, _ when not (JointControl.canPlan telemetry) ->
                Error "Wait for fresh, stationary holding status before applying a proposal."
            | Some telemetry, ProposedArmAction(action, _) ->
                ArmAction.validate (robotIdentity model) telemetry.ModelId action
                |> Result.map (fun () -> action)
            | _ -> Error "Ask Cosmos or select a pose to create a proposal first."

    let recordArmEvent text (model: Model) =
        { model with
            ArmJournal = (model.ArmJournal @ [ text ]) |> List.rev |> List.truncate 50 |> List.rev }

    let canSelectHandPlanner (model: Model) =
        match model.Arms with
        | ArmsInspected _
        | ArmsOffline _ -> true
        | ArmsConnected value ->
            value.Phase = ReadOnlyArms
            || value.Phase = HoldingArms
            || value.Phase = ReadyArmPlan
        | ArmsConnecting -> false

    let armDiagnostics (model: Model) =
        let transcript =
            model.ArmHistory
            |> List.map (fun (role, text) -> role + ":\n" + text)
            |> String.concat "\n\n"

        let age =
            model.Arms.Telemetry
            |> Option.map (fun value ->
                sprintf "%.0f ms" (Stopwatch.GetElapsedTime(value.CapturedAt).TotalMilliseconds))
            |> Option.defaultValue "unavailable"

        String.concat
            "\n\n"
            [ "Axol arm diagnostics (joint angles in radians; tip positions in metres)"
              "Mode: " + (if model.Simulation then "simulation" else "real")
              "Robot: " + model.Settings.Host
              sprintf
                  "Session: %A; workspace confirmed: %b"
                  model.Session.Stage
                  (model.ClearWorkspace || OperatorPolicy.armsReady model)
              "Session message: " + model.Session.Progress
              "Session error: " + Option.defaultValue "none" model.Session.Error
              "Base transport error: " + Option.defaultValue "none" model.Runtime.Error
              sprintf "Navigation: %A" model.Navigation.Stage
              "UI error: " + Option.defaultValue "none" model.Error
              sprintf "Task status: %A" model.Workspace.Status
              "Task message: " + model.Workspace.Notice
              "Arm telemetry age: " + age
              "Hand translation planner: " + ArmPlanner.name model.HandPlanner
              sprintf "FsIK extra geometry audit: %b" (model.HandChecks = FullChecks)
              sprintf "Arm status:\n%A" model.Arms
              sprintf "Base status:\n%A" model.Runtime.Robot
              "Current request: " + model.ArmText
              sprintf "Current proposal:\n%A" model.ArmProposal
              "Retained arm status / Stop events (oldest first):\n"
              + String.concat "\n" model.ArmJournal
              match model.LatestCpuPlanning with
              | None -> ()
              | Some t ->
                  let mode = if t.Preview then "preview" else "task"
                  let result = if t.Accepted then "passed" else "failed"

                  sprintf
                      "Latest workstation CPU %s preflight %s (observation %O)\nPlanning %.1f ms, including IK and retargeting %.1f ms and preflight %.1f ms"
                      mode
                      result
                      t.ObservationId
                      t.PlanningMs
                      t.IkAndRetargetMs
                      t.PreflightMs
              "Task timing / authority diagnostics:\n"
              + String.concat "\n" model.Workspace.TaskDiagnostics
              "Recent chat / planning feedback:\n" + transcript ]

    let private synchronizeNavigation (runtime: RuntimeSnapshot) (arms: ArmSnapshot) (model: Model) =
        let nav = model.Navigation

        let set value effects =
            { model with Navigation = value }, effects

        match nav.Stage, arms.Telemetry with
        | PreparingNavigation pose, Some arm when
            Navigation.poseReached pose arm && arm.Reason.StartsWith("Target reached")
            ->
            set
                { nav with
                    Stage = NavigationPosePrepared pose
                    History =
                        nav.History
                        @ [ "Camera pose reached. Verify the forward view and enter Navigation hold." ] }
                []
        | PreparingNavigation _, Some arm when arm.Reason.StartsWith("Plan rejected") || arm.Fault.IsSome ->
            set
                { nav with
                    Stage = NavigationFault arm.Reason }
                [ StopWheels ]
        | EnteringNavigation pose, Some arm when arm.Phase = NavigationHoldingArms ->
            set
                { nav with
                    Stage = ReadyForObservation
                    HeldPose = Some pose
                    Target = None
                    ClearanceConfirmed = false
                    EarliestFrameAt = Stopwatch.GetTimestamp() }
                [ PrepareNavigationBase(arm.Generation, pose.Id) ]
        | _, Some arm when nav.HeldPose.IsSome && (arm.Phase <> NavigationHoldingArms || arm.Fault.IsSome) ->
            set (Navigation.stop ("Navigation hold ended: " + arm.Reason) nav) [ StopWheels ]
        | _, None when nav.HeldPose.IsSome -> set (Navigation.stop "Arm connection lost" nav) [ StopWheels ]
        | (StartingNavigation proposal | MovingNavigation proposal), _ ->
            match runtime.Robot with
            | Some robot when
                not robot.Armed
                && robot.Generation = proposal.Step.BaseGeneration
                && robot.Epoch > proposal.Step.BaseEpoch
                && not (robot.Reason.StartsWith("Navigation step completed"))
                ->
                set (Navigation.stop ("Step stopped: " + robot.Reason) nav) [ StopWheels; StopArms ]
            | Some robot when
                not robot.Armed
                && robot.Generation = proposal.Step.BaseGeneration
                && robot.Epoch > proposal.Step.BaseEpoch
                ->
                set
                    { nav with
                        Stage = ReadyForObservation
                        Target = None
                        ClearanceConfirmed = false
                        EarliestFrameAt = Stopwatch.GetTimestamp()
                        History =
                            nav.History
                            @ [ "Step stopped. Select a fresh image and review the next step; confirm doorway passage or arrival yourself." ] }
                    []
            | Some robot when robot.Armed ->
                set
                    { nav with
                        Stage = MovingNavigation proposal }
                    []
            | _ when runtime.Error.IsSome || runtime.Connection <> ConnectionState.Connected ->
                set (Navigation.stop (runtime.Error |> Option.defaultValue "Base connection lost") nav) [ StopWheels ]
            | _ -> model, []
        | _ -> model, []

    let private saveGuardSettings (model: Model) settings =
        { model with Settings = settings }, [ SavePreferences(settings, model.Secrets) ]

    let rec updateCore message (model: Model) : Model * ControllerEffect list =
        match message with
        | SelectJointArm side ->
            { model with
                SelectedJointArm = side
                RobotSection = RobotJoints
                Workspace =
                    { model.Workspace with
                        Page = ManualPage }
                PosePanel =
                    { model.PosePanel with
                        IsOpen = false
                        EditingTable = false } },
            []
        | OpenRobotSection section ->
            { model with
                RobotSection = section
                Workspace =
                    { model.Workspace with
                        Page = ManualPage }
                PosePanel =
                    { model.PosePanel with
                        IsOpen = false
                        EditingTable = false
                        ReturnPage = ManualPage } },
            []
        | Work _ -> model, []
        | PoseControls action ->
            let ui = model.PosePanel
            let prep = model.Workspace.Preparation

            let next, page =
                match action with
                | OpenPosePanel tab ->
                    { ui with
                        IsOpen = true
                        EditingTable = false
                        ReturnPage =
                            if ui.IsOpen || ui.EditingTable then
                                ui.ReturnPage
                            else
                                model.Workspace.Page
                        Tab =
                            tab
                            |> Option.defaultWith (fun () -> PosePanelState.activeTab prep model.Arms ui.Tab) },
                    model.Workspace.Page
                | ClosePosePanel ->
                    { ui with
                        IsOpen = false
                        EditingTable = false },
                    ui.ReturnPage
                | SelectPosePanelTab tab -> { ui with Tab = tab }, model.Workspace.Page
                | SelectDefaultPose pose when
                    model.Operator.Request.IsNone && not (PosePanelState.locked prep model.Arms)
                    ->
                    { ui with Selected = Some pose }, model.Workspace.Page
                | SetTableReadySplay enabled when
                    enabled <> ui.SplayTableReady
                    && model.Operator.Request.IsNone
                    && model.Operator.Intent.IsNone
                    && not (PosePanelState.locked prep model.Arms)
                    ->
                    let changed = { ui with SplayTableReady = enabled }

                    { changed with
                        Selected =
                            if ui.Selected |> Option.exists Axol.Motion.DefaultPose.isTable then
                                Some(PosePanelState.tableReady changed)
                            else
                                ui.Selected },
                    model.Workspace.Page
                | SetPoseSceneChecks checks when
                    model.Operator.Request.IsNone
                    && model.Operator.Intent.IsNone
                    && model.Workspace.Run.IsNone
                    && not (PosePanelState.locked prep model.Arms)
                    ->
                    { ui with SceneChecks = checks }, model.Workspace.Page
                | ExpandPoseSection(name, expanded) ->
                    { ui with
                        Expanded =
                            if expanded then
                                Set.add name ui.Expanded
                            else
                                Set.remove name ui.Expanded },
                    model.Workspace.Page
                | EditPoseTable ->
                    { ui with
                        IsOpen = false
                        EditingTable = true
                        Expanded = Set.add "SetupAdvanced" ui.Expanded },
                    SetupPage
                | ReturnToPosePanel ->
                    { ui with
                        IsOpen = true
                        EditingTable = false },
                    ui.ReturnPage
                | _ -> ui, model.Workspace.Page

            let changedPose =
                next.Selected <> ui.Selected
                || next.SplayTableReady <> ui.SplayTableReady
                || next.SceneChecks <> ui.SceneChecks

            let oldPosePreview =
                changedPose
                && (model.Operator.PreviewDestination.IsSome
                    || (prep.Plan
                        |> Option.exists (fun plan ->
                            match plan.Kind with
                            | MoveToDefault _ -> true
                            | _ -> false)))

            let preparation =
                if
                    oldPosePreview
                    || (changedPose
                        && (match prep.Stage with
                            | DefaultPoseReached _
                            | PreparationComplete -> true
                            | _ -> false))
                then
                    { prep with
                        Stage = PreparationIdle
                        Plan = None
                        EnvelopeClear = false }
                else
                    prep

            { model with
                PosePanel = next
                Operator =
                    if oldPosePreview then
                        { model.Operator with
                            PreviewDestination = None
                            DepthRequest = None
                            Notice = "" }
                    else
                        model.Operator
                Workspace =
                    { model.Workspace with
                        Page = page
                        Preparation = preparation
                        Visualization =
                            if oldPosePreview then
                                NoVisualization
                            else
                                model.Workspace.Visualization
                        PreviewPlaying = not oldPosePreview && model.Workspace.PreviewPlaying } },
            []
        | CaptureNavigationPose ->
            match model.Arms.Telemetry with
            | Some arm when
                arm.Phase = HoldingArms
                && arm.Fault.IsNone
                && ArmPose.valid arm.Measured
                && Stopwatch.GetElapsedTime(arm.CapturedAt).TotalMilliseconds <= 100.
                && model.ArmWorkspace.Poses.Length < 100
                ->
                let pose =
                    { Id = Guid.NewGuid()
                      Name = "Navigation camera pose"
                      RobotHost = robotIdentity model
                      ModelId = arm.ModelId
                      Pose = arm.Measured }

                let saved =
                    { model.ArmWorkspace with
                        Poses = model.ArmWorkspace.Poses @ [ pose ] }

                { model with
                    ArmWorkspace = saved
                    Navigation =
                        { model.Navigation with
                            SelectedPose = Some pose.Id }
                    Error = None },
                [ SaveArmWorkspace saved ]
            | _ ->
                { model with
                    Error =
                        Some
                            "Aim the left wrist camera using joint controls, verify its live view, and capture from fresh holding arms." },
                []
        | SelectNavigationPose id when model.Navigation.HeldPose.IsNone ->
            { model with
                Navigation =
                    { model.Navigation with
                        SelectedPose = Some id } },
            []
        | PrepareNavigation ->
            let selected =
                model.ArmWorkspace.Poses
                |> List.tryFind (fun p -> Some p.Id = model.Navigation.SelectedPose)

            match selected, model.Arms.Telemetry with
            | Some pose, Some arms when
                model.Session.Stage = Ready
                && (model.ClearWorkspace || OperatorPolicy.armsReady model)
                && JointControl.canPlan arms
                && ArmAction.validate (robotIdentity model) arms.ModelId (MoveToSavedPose pose) = Ok()
                ->
                let nav =
                    { model.Navigation with
                        Stage = PreparingNavigation pose
                        HeldPose = None
                        Target = None
                        ClearanceConfirmed = false }

                { model with
                    Navigation = nav
                    ArmProposal =
                        ProposedArmAction(
                            MoveToSavedPose pose,
                            "Prepare navigation camera pose; review and explicitly Start"
                        )
                    Error = None },
                [ StopWheels; SendArmCommand(PlanArmAction(MoveToSavedPose pose)) ]
            | _ ->
                { model with
                    Error =
                        Some "Select a matching camera pose, confirm the workspace and enable arms before preparation." },
                []
        | EnterNavigation ->
            match model.Navigation.Stage, model.Arms.Telemetry with
            | NavigationPosePrepared pose, Some arms when
                model.Navigation.ClearanceConfirmed && Navigation.poseReached pose arms
                ->
                { model with
                    Navigation =
                        { model.Navigation with
                            Stage = EnteringNavigation pose
                            ClearanceConfirmed = false }
                    Error = None },
                [ SendArmCommand(EnterNavigationHold pose) ]
            | _ ->
                { model with
                    Error =
                        Some
                            "Reach the reviewed camera pose, verify the forward view and confirm clearance before Navigation hold." },
                []
        | PrepareNavigationWheels ->
            match model.Navigation.HeldPose, model.Arms.Telemetry with
            | Some pose, Some arms when arms.Phase = NavigationHoldingArms ->
                model, [ PrepareNavigationBase(arms.Generation, pose.Id) ]
            | _ ->
                { model with
                    Error = Some "Enter Navigation hold before stationary wheel preparation" },
                []
        | ExitNavigation ->
            { model with
                Navigation = Navigation.stop "Returning to arm manipulation after base stop" model.Navigation },
            [ StopWheels; SendArmCommand ExitNavigationHold ]
        | NavigationDestinationChanged text ->
            { model with
                Navigation =
                    { model.Navigation with
                        Destination = text
                        Stage =
                            (if model.Navigation.HeldPose.IsSome then
                                 ReadyForObservation
                             else
                                 model.Navigation.Stage)
                        ClearanceConfirmed = false
                        Target = None } },
            [ StopWheels ]
        | NavigationTargetPicked target when
            model.Navigation.HeldPose.IsSome
            && Navigation.frameFresh target.Frame
            && target.Frame.ReceivedAt >= model.Navigation.EarliestFrameAt
            && Double.IsFinite target.X
            && Double.IsFinite target.Y
            && target.X >= 0.
            && target.X <= 1.
            && target.Y >= 0.
            && target.Y <= 1.
            ->
            { model with
                Navigation =
                    { model.Navigation with
                        Target = Some target
                        Stage = ReadyForObservation
                        ClearanceConfirmed = false }
                Error = None },
            [ StopWheels ]
        | NavigationTargetPicked _ ->
            { model with
                Error =
                    Some "Enter Navigation hold and select a fresh left wrist frame captured after the previous step." },
            []
        | NavigationClearanceChanged value ->
            { model with
                Navigation =
                    { model.Navigation with
                        ClearanceConfirmed = value } },
            (if value then [] else [ StopWheels ])
        | ObserveNavigation ->
            match model.Navigation.Stage, model.Navigation.Target, model.Arms.Telemetry with
            | ReadyForObservation, Some target, Some arms when
                arms.Phase = NavigationHoldingArms
                && Navigation.frameFresh target.Frame
                && not (String.IsNullOrWhiteSpace model.Navigation.Destination)
                && model.Navigation.Destination.Length <= 500
                ->
                let id = Guid.NewGuid()

                let nav =
                    { model.Navigation with
                        Stage = ObservingNavigation id
                        ClearanceConfirmed = false
                        History =
                            model.Navigation.History
                            @ [ "Destination: "
                                + model.Navigation.Destination
                                + sprintf "; frame %d, target (%.3f, %.3f)" target.Frame.Sequence target.X target.Y ] }

                { model with
                    Navigation = nav
                    Error = None },
                [ InterpretNavigation(id, arms.Generation, model.ArmWorkspace.Chat, nav.Destination, target) ]
            | _ ->
                { model with
                    Error = Some "Enter a destination, click a fresh left wrist image and remain in Navigation hold." },
                []
        | NavigationObserved(id, generation, target, reply) when
            model.Navigation.Stage = ObservingNavigation id
            && (model.Arms.Telemetry
                |> Option.exists (fun arm -> arm.Generation = generation && arm.Phase = NavigationHoldingArms))
            ->
            let nav = model.Navigation

            match reply, nav.HeldPose with
            | Ok(RecommendNavigationStep(direction, evidence)), Some pose when
                model.Runtime.Robot.IsSome
                && Stopwatch.GetElapsedTime(target.Frame.ReceivedAt).TotalSeconds <= 5.
                ->
                let step =
                    { ProposalId = Guid.NewGuid()
                      BaseGeneration = model.Runtime.Robot.Value.Generation
                      BaseEpoch = model.Runtime.Robot.Value.Epoch
                      ArmGeneration = generation
                      PoseId = pose.Id
                      CameraSource = target.Frame.SourceId
                      CameraSequence = target.Frame.Sequence
                      ObservedAt = target.Frame.ReceivedAt
                      Direction = direction }

                { model with
                    Navigation =
                        { nav with
                            Stage =
                                ReviewingNavigation
                                    { Step = step
                                      Evidence = evidence
                                      Target = target }
                            History = nav.History @ [ evidence ] } },
                []
            | Ok(NavigationStop text), _
            | Ok(NavigationClarification text), _ ->
                { model with
                    Navigation =
                        { nav with
                            Stage = ReadyForObservation
                            Target = None
                            History = nav.History @ [ text ] } },
                [ StopWheels ]
            | Error error, _ ->
                { model with
                    Navigation =
                        { nav with
                            Stage = NavigationFault error
                            History = nav.History @ [ error ] }
                    Error = Some error },
                [ StopWheels ]
            | _ ->
                { model with
                    Navigation =
                        { nav with
                            Stage = ReadyForObservation
                            Target = None
                            History = nav.History @ [ "Observation expired during inference; select a fresh image." ] } },
                []
        | StartNavigationStep ->
            match model.Navigation.Stage, model.Arms.Telemetry with
            | ReviewingNavigation proposal, Some arms when
                model.Session.Stage = Ready
                && (model.ClearWorkspace || OperatorPolicy.armsReady model)
                && model.Navigation.ClearanceConfirmed
                && Navigation.proposalFresh proposal
                && arms.Phase = NavigationHoldingArms
                && arms.Generation = proposal.Step.ArmGeneration
                ->
                { model with
                    Navigation =
                        { model.Navigation with
                            Stage = StartingNavigation proposal }
                    Error = None },
                [ ExecuteNavigationStep proposal.Step ]
            | _ ->
                { model with
                    Error =
                        Some
                            "Review a fresh proposal and confirm floor, doorway and surrounding clearance for this step." },
                []
        | NavigationCommandFinished(Error error) ->
            { model with
                Navigation =
                    { model.Navigation with
                        Stage = NavigationFault error }
                Error = Some error },
            [ StopWheels ]
        | NavigationCommandFinished(Ok()) -> model, []
        | CopyNavigationChat -> model, [ CopyTextToClipboard(String.concat "\n\n" model.Navigation.History) ]
        | ClearNavigationChat ->
            { model with
                Navigation = { model.Navigation with History = [] } },
            []
        | ConfirmNavigationArrival ->
            { model with
                Navigation = Navigation.stop "Operator confirmed doorway passage / arrival" model.Navigation },
            [ StopWheels; StopArms ]
        | SelectRobotMode mode when canSelectRobotMode model && mode <> model.Mode ->
            let progress =
                if mode.IsSimulation then
                    "Local simulator selected. Connect to view camera test images."
                else
                    "Real Axol selected. Connect uses the saved SSH login."

            { model with
                Mode = mode
                Session = Disconnected(SessionSnapshot.feedback progress None None)
                Runtime = RuntimeSnapshot.offline
                Video = VideoStopped
                Arms = ArmsOffline "Connect to read measured arm positions"
                ArmProposal = NoArmProposal
                ClearWorkspace = false
                SettingsOpen = not mode.IsSimulation && model.Secrets.Password = ""
                Error = None },
            [ StopWheels; StopArms; StopCameras ]
        | SelectRobotMode _ -> model, []
        | ConnectRequestFinished(mode, Error error) when mode = model.Mode && model.Session.Stage = Starting ->
            { model with
                Session =
                    Disconnected(
                        SessionSnapshot.feedback "Connection could not start. Retry Connect." (Some error) None
                    )
                Error = Some error },
            []
        | ConnectRequestFinished _ -> model, []
        | SelectHandPlanner value when canSelectHandPlanner model -> { model with HandPlanner = value }, []
        | SelectHandPlanner _ -> model, []
        | SelectFsIKChecks value when canSelectHandPlanner model -> { model with HandChecks = value }, []
        | SelectFsIKChecks _ -> model, []
        | RemoteTimeoutChanged value when model.Workspace.Run.IsNone ->
            match RemoteLinkTimeout.create value with
            | Error reason -> { model with Error = Some reason }, []
            | Ok _ ->
                saveGuardSettings
                    model
                    { model.Settings with
                        RemoteTimeoutMilliseconds = value }
        | TableReadyElbowSpeedChanged value when
            model.Workspace.Run.IsNone
            && List.contains value Axol.Motion.TableReadyElbowSpeed.choices
            ->
            saveGuardSettings
                model
                { model.Settings with
                    TableReadyElbowRadPerSec = value }
        | LiveTrackingChanged value when model.Workspace.Run.IsNone && value >= 10 && value <= 30 ->
            saveGuardSettings
                model
                { model.Settings with
                    LiveTrackingTenths = value }
        | EndpointJointToleranceChanged value when model.Workspace.Run.IsNone ->
            match EndpointJointTolerance.create value with
            | Error reason -> { model with Error = Some reason }, []
            | Ok _ ->
                saveGuardSettings
                    model
                    { model.Settings with
                        EndpointJointToleranceDegrees = value }
        | HostChanged value -> updateCore (SettingsChanged { model.Settings with Host = value }) model
        | UsernameChanged value -> updateCore (SettingsChanged { model.Settings with Username = value }) model
        | UseSshPasswordForSudoChanged value ->
            updateCore
                (SettingsChanged
                    { model.Settings with
                        SameSudoPassword = value })
                model
        | RememberPasswordChanged value ->
            updateCore
                (SettingsChanged
                    { model.Settings with
                        RememberPassword = value })
                model
        | CopyErrorText text when not (String.IsNullOrWhiteSpace text) -> model, [ CopyTextToClipboard text ]
        | CpuPlanningMeasured timing ->
            { model with
                LatestCpuPlanning = Some timing },
            []
        | CopyArmDiagnostics -> model, [ CopyTextToClipboard(armDiagnostics model) ]
        | ClipboardFinished(Ok()) -> model, []
        | ClipboardFinished(Error error) ->
            { model with
                Error =
                    Some(
                        [ model.Error; Some("Could not copy error details: " + error) ]
                        |> List.choose id
                        |> String.concat "\n"
                    ) },
            []
        | SettingsChanged value when model.Session.Stage = Offline ->
            let identityChanged =
                value.Host <> model.Settings.Host
                || value.Username <> model.Settings.Username
                || value.SshPort <> model.Settings.SshPort

            let settings =
                if value.Host <> model.Settings.Host || value.SshPort <> model.Settings.SshPort then
                    { value with HostKey = "" }
                else
                    value

            { model with
                Settings = settings
                Secrets =
                    if identityChanged then
                        LoginSecrets("", "")
                    else
                        model.Secrets },
            []
        | PasswordChanged value when model.Session.Stage = Offline ->
            { model with
                Secrets = LoginSecrets(value, model.Secrets.SudoPassword) },
            []
        | SudoPasswordChanged value when model.Session.Stage = Offline ->
            { model with
                Secrets = LoginSecrets(model.Secrets.Password, value) },
            []
        | ToggleSettings ->
            { model with
                SettingsOpen = not model.SettingsOpen },
            [ StopWheels; StopArms ]
        | SaveSettings when model.Session.Stage = Offline -> model, [ SavePreferences(model.Settings, model.Secrets) ]
        | TrustHostKey when model.Session.Stage = Offline ->
            match model.Session.HostKey with
            | Some challenge when challenge.Host = model.Settings.Host ->
                let settings =
                    { model.Settings with
                        HostKey = challenge.Fingerprint }

                { model with
                    Settings = settings
                    Session =
                        Disconnected(SessionSnapshot.feedback "SSH host trusted. Click Connect to sign in." None None)
                    Error = None },
                [ SavePreferences(settings, model.Secrets) ]
            | _ ->
                { model with
                    Error = Some "No SSH host fingerprint is awaiting approval." },
                []
        | AppPlanningProgressChanged value ->
            match model.Arms.Telemetry with
            | Some arm when
                model.Session.Stage = Ready
                && arm.Generation = value.Generation
                && arm.Epoch = value.Epoch
                && arm.Phase = PlanningArms
                ->
                { model with
                    AppPlanningProgress = Some value },
                []
            | _ -> model, []
        | RuntimeChanged value -> { model with Runtime = value }, []
        | VideoChanged value when model.Session.Stage = Ready -> { model with Video = value }, []
        | ArmsChanged value when model.Session.Stage = Ready ->
            { model with
                Arms = freshArms model.Arms value
                AppPlanningProgress =
                    match (freshArms model.Arms value).Telemetry, model.AppPlanningProgress with
                    | Some arm, Some progress when
                        arm.Phase = PlanningArms
                        && arm.Generation = progress.Generation
                        && arm.Epoch = progress.Epoch
                        ->
                        Some progress
                    | _ -> None },
            []
        | ArmStatusReported value when model.Session.Stage = Ready && acceptsArmTelemetry model.Arms value ->
            let recorded =
                recordArmEvent
                    (sprintf "Robot %A (epoch %d): %s" value.Phase value.Epoch value.Reason)
                    { model with
                        Arms = ArmsConnected value }

            if
                model.Policy.Stage <> PolicyDisconnected
                && (value.Fault.IsSome
                    || (value.Reason.StartsWith("Command rejected:")
                        || value.Reason.StartsWith("Plan rejected:")
                        || value.Reason.StartsWith("Motion paused:")
                        || value.Reason.StartsWith("Policy segment tracking")
                        || value.Reason.StartsWith("Policy joint tracking")))
            then
                { recorded with
                    Policy =
                        { recorded.Policy with
                            Stage = PolicyFailed value.Reason
                            SceneClear = false
                            Message = value.Reason }
                    Error = Some value.Reason },
                []
            else
                recorded, []
        | ControlStopObserved cause ->
            let nav = model.Navigation

            let canceled =
                if nav.HeldPose.IsSome then
                    { nav with
                        Stage = ReadyForObservation
                        Target = None
                        ClearanceConfirmed = false
                        EarliestFrameAt = Stopwatch.GetTimestamp() }
                else
                    nav

            recordArmEvent (sprintf "UI Stop: %A" cause) { model with Navigation = canceled }, []
        | ControlsSampled(runtime, arms) ->
            let arms =
                if model.Session.Stage = Ready then
                    freshArms model.Arms arms
                else
                    model.Arms

            synchronizeNavigation
                runtime
                arms
                { model with
                    Runtime = runtime
                    Arms = arms }
        | WorkspaceLoaded value -> { model with ArmWorkspace = value }, []
        | ArmTextChanged value -> { model with ArmText = value }, []
        | CopyCosmosChat when not model.ArmHistory.IsEmpty ->
            let transcript =
                model.ArmHistory
                |> List.map (fun (role, text) -> role + ":\n" + text)
                |> String.concat "\n\n"

            model, [ CopyTextToClipboard transcript ]
        | ClearCosmosChat ->
            { model with
                ArmHistory = []
                ArmText = ""
                ArmProposal = NoArmProposal },
            []
        | JointStepDegreesChanged value -> { model with JointStepDegrees = value }, []
        | PlanTrainingReadyPose when model.Policy.Stage = PolicyDisconnected && model.Workspace.Run.IsNone ->
            let result =
                model.Arms.Telemetry
                |> Option.map (fun arms -> TrainingReadyPose.forRobot (robotIdentity model) arms.ModelId)
                |> Option.defaultValue (Error "Connect to read the arm model before planning the training ready pose.")

            match result with
            | Error error -> { model with Error = Some error }, []
            | Ok pose ->
                let proposed =
                    { model with
                        ArmProposal =
                            ProposedArmAction(
                                MoveToSavedPose pose,
                                "Recorded raised working posture: episode 0, frame 352. Grippers remain unchanged."
                            ) }

                match proposalForPlanning proposed with
                | Ok action ->
                    { proposed with
                        Error = None
                        ArmHistory =
                            model.ArmHistory
                            @ [ "controller",
                                "Training ready pose requested; review both arms and the tabletop before explicit Start." ] },
                    [ SendArmCommand(PlanArmAction action) ]
                | Error error -> { model with Error = Some error }, []
        | PlanTrainingReadyPose ->
            { model with
                Error = Some "Finish the active task or policy operation before planning the ready pose." },
            []
        | NudgeJointStep(side, joint, direction) when model.JointNudge.IsNone && model.ReleasedArm <> Some side ->
            match model.Arms.Telemetry, jointNudgeStep model with
            | Some arm, Ok step ->
                let delta = if direction = IncreaseAngle then step else -step

                let request =
                    { Id = Guid.NewGuid()
                      Generation = arm.Generation
                      Epoch = arm.Epoch
                      ModelId = arm.ModelId
                      Side = side
                      Joint = joint
                      Delta = delta
                      Measured = arm.Measured
                      RequestedAt = Stopwatch.GetTimestamp()
                      OperatorToken = model.Operator.Token
                      TableMode = model.Workspace.TableMode
                      HeightEnabled = model.Workspace.TipHeightEnabled
                      TableHeight = model.Policy.TableHeight
                      TableFootprint = model.Policy.TableFootprint }

                let action = AdjustJoint(side, joint, delta)

                { model with
                    JointNudge = Some(PlanningJointNudge(request, false))
                    Error = None
                    ArmProposal = ProposedArmAction(action, "One-click joint step") },
                [ SendJointNudgeCommand(request.Id, PlanArmAction action) ]
            | _, Error reason -> { model with Error = Some reason }, []
            | _ ->
                { model with
                    Error = Some "Select Arms and wait for holding arms before nudging a joint." },
                []
        | NudgeJointStep _ -> model, []
        | JointNudgeCommandQueued(id, Error reason) when
            model.JointNudge |> Option.exists (fun value -> value.Request.Id = id)
            ->
            { model with
                JointNudge = None
                Error = Some reason },
            [ StopArms ]
        | PlanJointStep(side, joint, direction) ->
            match model.Arms.Telemetry, JointControl.stepRadians model.JointStepDegrees with
            | Some telemetry, Ok step when
                model.Session.Stage = Ready
                && (model.ClearWorkspace || OperatorPolicy.armsReady model)
                && JointControl.canPlan telemetry
                ->
                let delta = if direction = IncreaseAngle then step else -step
                let action = AdjustJoint(side, joint, delta)

                { model with
                    ArmProposal = ProposedArmAction(action, "Operator joint step; review targets before starting")
                    Error = None },
                [ SendArmCommand(PlanArmAction action) ]
            | _, Error error -> { model with Error = Some error }, []
            | _ ->
                { model with
                    Error =
                        Some
                            "Joint planning requires enabled, holding arms with fresh readings and a confirmed clear workspace." },
                []
        | WorkspaceClearChanged value -> { model with ClearWorkspace = value }, (if value then [] else [ StopArms ])
        | ArmChatSettingsChanged value ->
            { model with
                ArmWorkspace = { model.ArmWorkspace with Chat = value } },
            []
        | ArmChatBaseUrlChanged value ->
            { model with
                ArmWorkspace =
                    { model.ArmWorkspace with
                        Chat =
                            { model.ArmWorkspace.Chat with
                                BaseUrl = value } } },
            []
        | ArmChatModelChanged value ->
            { model with
                ArmWorkspace =
                    { model.ArmWorkspace with
                        Chat =
                            { model.ArmWorkspace.Chat with
                                Model = value } } },
            []
        | SaveArmSettings -> model, [ SaveArmWorkspace model.ArmWorkspace ]
        | AskCosmos ->
            match model.Arms.Telemetry, model.ArmProposal with
            | Some telemetry, proposal when
                not (String.IsNullOrWhiteSpace model.ArmText)
                && (match proposal with
                    | InterpretingArmRequest _ -> false
                    | _ -> true)
                ->
                let id = Guid.NewGuid()

                let request =
                    { Text = model.ArmText
                      RobotHost = robotIdentity model
                      Telemetry = telemetry
                      SavedPoses = model.ArmWorkspace.Poses
                      History =
                        model.ArmHistory
                        |> List.filter (fun (role, _) -> role = "user" || role = "assistant")
                      Images = [] }

                { model with
                    ArmProposal = InterpretingArmRequest id
                    ArmHistory =
                        (model.ArmHistory @ [ "user", model.ArmText ])
                        |> List.rev
                        |> List.truncate 12
                        |> List.rev },
                [ InterpretArmRequest(id, model.ArmWorkspace.Chat, request) ]
            | _ ->
                { model with
                    Error = Some "Connect arms and enter a request first." },
                []
        | CosmosFinished(id, generation, result) ->
            match model.ArmProposal, model.Arms.Telemetry with
            | InterpretingArmRequest active, Some telemetry when active = id && telemetry.Generation = generation ->
                let proposal, text =
                    match result with
                    | Ok(SuggestArmAction(action, explanation)) -> ProposedArmAction(action, explanation), explanation
                    | Ok(ClarifyArmRequest text) -> ArmClarification text, text
                    | Ok(RejectArmRequest text) -> RejectedArmProposal text, text
                    | Error text -> RejectedArmProposal text, text

                { model with
                    ArmProposal = proposal
                    ArmHistory = model.ArmHistory @ [ "assistant", text ] },
                []
            | _ -> model, []
        | (ConfirmTorqueRelease _ | ReleaseArmTorque | ReleaseSingleArm _ | RestoreArmPair) when
            model.Operator.NamedPosePreviewOnly
            ->
            model, []
        | ConfirmTorqueRelease value when model.Session.Stage = Ready && not model.TorqueReleasePending ->
            { model with
                TorqueReleaseConfirmed = value },
            []
        | ReleaseArmTorque when
            model.Session.Stage = Ready
            && not model.Simulation
            && model.TorqueReleaseConfirmed
            && not model.TorqueReleasePending
            && model.ReleasedArm.IsNone
            ->
            { model with
                TorqueReleaseConfirmed = false
                TorqueReleasePending = true },
            [ ReleaseArmTorqueOnRobot ]
        | ReleaseSingleArm side when
            model.Session.Stage = Ready
            && not model.Simulation
            && model.TorqueReleaseConfirmed
            && not model.TorqueReleasePending
            && (model.ReleasedArm.IsNone || model.ReleasedArm = Some side)
            ->
            let request = Guid.NewGuid()

            { model with
                ReleasedArm = Some side
                ArmScopeVerified = false
                ArmScopeChange = Some request
                TorqueReleaseConfirmed = false
                TorqueReleasePending = true },
            [ ChangeArmPairOnRobot(request, Some side) ]
        | RestoreArmPair when
            model.Session.Stage = Ready
            && model.ReleasedArm.IsSome
            && not model.TorqueReleasePending
            ->
            let request = Guid.NewGuid()

            { model with
                TorqueReleasePending = true
                ArmScopeChange = Some request
                ArmScopeVerified = false },
            [ ChangeArmPairOnRobot(request, None) ]
        | ArmPairChanged(request, side, result) when model.Session.Stage = Ready && model.ArmScopeChange = Some request ->
            { model with
                TorqueReleasePending = false
                ArmScopeChange = None
                ReleasedArm = if Result.isOk result then side else model.ReleasedArm
                RobotSection =
                    match result, side, model.RobotSection with
                    | Ok(), Some _, RobotRecovery -> RobotJoints
                    | _ -> model.RobotSection
                SelectedJointArm =
                    match result, side with
                    | Ok(), Some LeftArm -> RightArm
                    | Ok(), Some RightArm -> LeftArm
                    | _ -> model.SelectedJointArm
                ArmScopeVerified = Result.isOk result
                Error =
                    match result, side with
                    | Ok(), Some _ -> Some "Arm released. Reconnecting read-only telemetry for joint controls."
                    | Ok(), None -> Some "Both-arm controls restored. Reconnect telemetry before enabling hold."
                    | Error reason, _ -> Some reason },
            (match result, side with
             | Ok(), Some _ -> [ StartArmConnection ]
             | _ -> [])
        | TorqueReleaseFinished result ->
            let error =
                match result with
                | Ok() ->
                    Some "Arm torque released. Reconnect arm telemetry when the wrists are away from the end stops."
                | Error reason -> Some("Torque release unconfirmed: " + reason)

            { model with
                TorqueReleasePending = false
                Error = error },
            []
        | ReconnectArmTelemetry when
            model.Session.Stage = Ready
            && not model.TorqueReleasePending
            && model.ArmScopeVerified
            ->
            model, [ StartArmConnection ]
        | StartNativeJog when canStartNativeJog model ->
            if String.IsNullOrWhiteSpace model.Settings.HostKey then
                { model with
                    Error = Some "Connect and verify the robot’s SSH host key before using Jog." },
                []
            else
                { model with
                    JogPending = true
                    JogStatus = None
                    Error = None },
                [ StartNativeJogOnRobot(model.Settings, model.Secrets) ]
        | NativeJogFinished result when model.JogPending ->
            { model with
                JogPending = false
                JogStatus =
                    match result with
                    | Ok() -> Some "Jog is ready. Use Operations → Jog in the Almond web panel to drive and stop it."
                    | Error reason -> Some reason
                Error =
                    match result with
                    | Ok() -> None
                    | Error reason -> Some reason },
            []
        | EnableArms when
            model.Session.Stage = Ready
            && (model.ClearWorkspace || OperatorPolicy.armsReady model)
            ->
            match model.Arms.Telemetry with
            | Some telemetry when telemetry.Phase = ReadOnlyArms && telemetry.Fault.IsNone ->
                model, [ StopWheels; SendArmCommand EnableArmJoints ]
            | _ ->
                { model with
                    Error = Some "Wait for fault-free read-only arm telemetry." },
                []
        | EnableArms ->
            { model with
                Error = Some "Confirm the supervised workspace is clear before enabling arms." },
            []
        | ApplyArmProposal ->
            match proposalForPlanning model with
            | Ok action ->
                let command =
                    match model.HandPlanner, action with
                    | MathNetPlanner, TranslateHand(side, delta) ->
                        if model.HandChecks = FullChecks then
                            PlanMathNetTranslation(side, delta)
                        else
                            PlanMathNetTranslationWithChecks(side, delta, RequiredChecks)
                    | _ -> PlanArmAction action

                { model with
                    Error = None
                    ArmHistory =
                        model.ArmHistory
                        @ [ "controller",
                            "Planning requested: "
                            + ArmAction.describe action
                            + ". No movement yet; wait for the plan preview, then press Start reviewed plan." ] },
                [ SendArmCommand command ]
            | Error error -> { model with Error = Some error }, []
        | ArmCommandQueued(PolicyCommand _, Error error) ->
            { model with
                Policy =
                    { model.Policy with
                        Stage = PolicyFailed error
                        SceneClear = false
                        Message = error }
                Error = Some error },
            []
        | ArmCommandQueued(_, Error error) ->
            { model with
                Error = Some error
                ArmHistory = model.ArmHistory @ [ "controller", "Arm command was not queued: " + error ] },
            []
        | ArmCommandQueued(_, Ok()) -> model, []
        | StartReviewedPlan when
            model.JointNudge.IsNone
            && (model.ClearWorkspace || OperatorPolicy.armsReady model)
            && not (Preparation.blocksTasks model.Workspace.Preparation)
            ->
            match model.Arms.Telemetry with
            | Some telemetry when telemetry.Phase = ReadyArmPlan ->
                match telemetry.Plan with
                | Some plan when model.PosePanel.PreparationPlanId <> Some plan.Id ->
                    model, [ SendArmCommand(StartArmPlan plan.Id) ]
                | Some _ -> model, []
                | None -> model, []
            | _ -> model, []
        | SessionChanged value ->
            let model =
                if value.Stage <> model.Session.Stage then
                    let details =
                        value.Error
                        |> Option.orElse model.Runtime.Error
                        |> Option.defaultValue value.Progress

                    recordArmEvent $"Session {model.Session.Stage} → {value.Stage}: {details}" model
                else
                    model

            let effects =
                match value with
                | Connected(Some access) when model.Session.Stage <> Ready ->
                    [ StartCameras access; StartArmConnection ]
                | Connected None when model.Session.Stage <> Ready -> [ StartArmConnection ]
                | Connected _ -> []
                | _ when model.Session.Stage = Ready || model.Video <> VideoStopped -> [ StopCameras; StopArms ]
                | _ -> []

            { model with
                Session = value
                TorqueReleaseConfirmed = value.Stage = Ready && model.TorqueReleaseConfirmed
                ReleasedArm = if value.Stage = Ready then model.ReleasedArm else None
                ArmScopeVerified = value.Stage <> Ready || model.ArmScopeVerified
                ArmScopeChange = if value.Stage = Ready then model.ArmScopeChange else None
                TorqueReleasePending = value.Stage = Ready && model.TorqueReleasePending
                Navigation =
                    if value.Stage = Ready then
                        model.Navigation
                    else
                        Navigation.stop "Session ended; prepare navigation again" model.Navigation
                Video = if value.Stage = Ready then model.Video else VideoStopped
                Arms =
                    if value.Stage = Ready then
                        model.Arms
                    else
                        ArmsOffline "Robot session ended; reconnect reads only"
                ArmProposal =
                    if value.Stage = Ready then
                        model.ArmProposal
                    else
                        NoArmProposal
                ClearWorkspace =
                    if value.Stage = Ready then
                        (model.ClearWorkspace || OperatorPolicy.armsReady model)
                    else
                        false
                SettingsOpen = (model.SettingsOpen && value.Stage = Offline) || value.HostKey.IsSome },
            effects
        | InputRejected error
        | ActionFinished(Error error) -> { model with Error = Some error }, []
        | ActionFinished(Ok()) -> model, []
        | Connect when model.Session.Stage = Offline && not model.JogPending ->
            let valid =
                if model.Simulation then
                    Ok()
                else
                    ConnectionSettings.validate model.Settings model.Secrets

            match valid with
            | Error error ->
                { model with
                    Error = Some error
                    SettingsOpen = true },
                []
            | Ok() ->
                { model with
                    Error = None
                    JogStatus = None
                    Session = Connecting "Connecting…" },
                [ ConnectSession(model.Settings, model.Secrets, model.Mode) ]
        | Arm when model.Session.Stage = Ready && not model.Arms.ModeActive -> model, [ ArmWheels ]
        | Arm ->
            { model with
                Error = Some "Connect first; wheel driving is blocked while arm control is active." },
            []
        | Stop ->
            recordArmEvent
                "UI Stop: operator pressed Stop / Hold"
                { model with
                    Error = None
                    Navigation = Navigation.stop "Stopped by operator" model.Navigation },
            [ StopWheels; StopArms ]
        | Disconnect when not model.JogPending ->
            { model with
                Navigation = Navigation.stop "Disconnected" model.Navigation
                Session = Disconnecting "Ending arm/base sessions and restoring Axol service…"
                ArmProposal = NoArmProposal
                ClearWorkspace = false },
            [ StopWheels; StopArms; DisconnectSession ]
        | _ -> model, []

    let private synchronizeJointNudge message (model: Model) effects =
        match model.JointNudge with
        | None -> model, effects
        | Some pending ->
            let request = pending.Request

            let cancel reason =
                { model with
                    JointNudge = None
                    Error = reason |> Option.orElse model.Error },
                (if List.contains StopArms effects then
                     effects
                 else
                     StopArms :: effects)

            let cancelled =
                match message with
                | CancelJointNudge
                | Stop
                | Disconnect
                | ControlStopObserved _
                | SelectRobotMode _
                | PlanJointStep _
                | ApplyArmProposal
                | PlanTrainingReadyPose
                | JointStepDegreesChanged _ -> true
                | _ -> false

            let environmentChanged =
                model.Operator.Token <> request.OperatorToken
                || model.Workspace.TableMode <> request.TableMode
                || model.Workspace.TipHeightEnabled <> request.HeightEnabled
                || model.Policy.TableHeight <> request.TableHeight
                || model.Policy.TableFootprint <> request.TableFootprint

            if cancelled || List.contains StopArms effects then
                cancel None
            elif model.Session.Stage <> Ready || model.Workspace.Run.IsSome || environmentChanged then
                cancel None
            else
                match model.Arms.Telemetry with
                | None -> cancel None
                | Some arm when
                    arm.Generation <> request.Generation
                    || arm.Epoch <> request.Epoch
                    || arm.ModelId <> request.ModelId
                    || not arm.Enabled
                    || arm.Fault.IsSome
                    ->
                    cancel (Some arm.Reason)
                | Some arm ->
                    let waiting =
                        match pending with
                        | MovingJointNudge _ -> false
                        | _ -> true

                    if waiting && Stopwatch.GetElapsedTime(request.RequestedAt).TotalSeconds > 30. then
                        cancel (Some "Joint step timed out before movement; click again to retry.")
                    else
                        match pending, arm.Phase, arm.Plan with
                        | PlanningJointNudge(_, _), PlanningArms, _ ->
                            { model with
                                JointNudge = Some(PlanningJointNudge(request, true)) },
                            effects
                        | PlanningJointNudge(_, true), ReadyArmPlan, Some plan ->
                            let index = ArmJoint.index request.Joint + (if request.Side = LeftArm then 0 else 7)
                            let observed = ArmPose.values request.Measured
                            let start = ArmPose.values plan.Start
                            let target = ArmPose.values plan.Target

                            let matches =
                                plan.Epoch = request.Epoch
                                && plan.ModelId = request.ModelId
                                && List.forall2 (fun a b -> abs (a - b) <= 0.2 * Math.PI / 180.) observed start
                                && (List.zip start target
                                    |> List.mapi (fun i (a, b) ->
                                        abs ((b - a) - (if i = index then request.Delta else 0.)) <= 1e-7)
                                    |> List.forall id)

                            if matches then
                                { model with
                                    JointNudge = Some(StartingJointNudge(request, plan.Id)) },
                                effects @ [ SendJointNudgeCommand(request.Id, StartArmPlan plan.Id) ]
                            else
                                cancel (Some "Joint step plan changed; movement cancelled. Click again to retry.")
                        | PlanningJointNudge(_, true), HoldingArms, _ -> cancel (Some arm.Reason)
                        | StartingJointNudge(_, planId), MovingArms, Some plan when plan.Id = planId ->
                            { model with
                                JointNudge = Some(MovingJointNudge(request, planId)) },
                            effects
                        | StartingJointNudge _, HoldingArms, _ -> cancel (Some arm.Reason)
                        | MovingJointNudge _, HoldingArms, None ->
                            let error =
                                if arm.Reason.StartsWith("Target reached", StringComparison.Ordinal) then
                                    model.Error
                                else
                                    Some arm.Reason

                            { model with
                                JointNudge = None
                                Error = error },
                            effects
                        | _, phase, _ when
                            List.contains
                                phase
                                [ ReadOnlyArms
                                  EnablingArms
                                  FaultedArms
                                  OperatorWheelHold
                                  NavigationHoldingArms
                                  PositioningHoldingArms ]
                            ->
                            cancel (Some arm.Reason)
                        | _ -> model, effects

    let update message model =
        let updated, effects =
            PolicyState.tryUpdate message model
            |> Option.defaultWith (fun () -> updateCore message model)

        let updated, effects = synchronizeJointNudge message updated effects

        let reset =
            match message with
            | Disconnect
            | SelectRobotMode _ -> true
            | ArmsChanged(ArmsInspected _)
            | ArmsChanged(ArmsOffline _) -> true
            | ArmsChanged(ArmsConnected value) ->
                model.Arms.Telemetry
                |> Option.exists (fun previous -> previous.Generation <> value.Generation)
            | ControlsSampled(_, snapshot) ->
                match model.Arms.Telemetry, snapshot.Telemetry with
                | Some previous, Some value -> previous.Generation <> value.Generation
                | _ -> false
            | SessionChanged value when value.Stage <> Ready -> true
            | _ -> false

        let stopped =
            match message with
            | ControlStopObserved KeyboardStop
            | ControlStopObserved WindowClosing -> true
            | ControlStopObserved _ ->
                match model.Policy.Stage with
                | PolicyExecuting _ -> true
                | _ -> false
            | _ -> effects |> List.contains StopArms

        let cameraLost =
            match message with
            | VideoChanged VideoStopped
            | VideoChanged(VideoFailed _) -> true
            | VideoChanged(VideoStreaming feeds) ->
                CameraSlot.all
                |> List.exists (fun slot ->
                    feeds
                    |> Map.tryFind slot
                    |> Option.forall (fun feed -> feed.Condition <> LiveCamera))
            | _ -> false

        if reset then
            { updated with
                Policy =
                    { updated.Policy with
                        Stage = PolicyDisconnected
                        SceneClear = false } },
            effects
        elif cameraLost && updated.Policy.Stage <> PolicyDisconnected then
            let reason = "Policy camera unavailable; observe again after all cameras are live."

            { updated with
                Policy =
                    { updated.Policy with
                        Stage = PolicyFailed reason
                        SceneClear = false
                        Message = reason } },
            StopArms :: effects
        elif stopped && updated.Policy.Stage <> PolicyDisconnected then
            { updated with
                Policy =
                    { updated.Policy with
                        Stage = PolicyIdle
                        SceneClear = false
                        Message = "Stopped; observe again." } },
            effects
        else
            updated, effects

module ControllerEffects =
    let initialize (repository: SettingsRepository) simulation () =
        let settings, secrets, error =
            try
                let settings, secrets = repository.Load() in settings, secrets, None
            with failure ->
                ConnectionSettings.defaults, LoginSecrets("", ""), Some failure.Message

        let env name fallback =
            Environment.GetEnvironmentVariable name
            |> Option.ofObj
            |> Option.filter ((<>) "")
            |> Option.defaultValue fallback

        let envPort name fallback =
            match Int32.TryParse(env name (string fallback)) with
            | true, value -> value
            | _ -> fallback

        let host = env "AXOL_HOST" settings.Host

        let seeded =
            { settings with
                Host = host
                HostKey = if host = settings.Host then settings.HostKey else ""
                Username = env "AXOL_USERNAME" settings.Username
                LocalPort = envPort "AXOL_LOCAL_PORT" settings.LocalPort
                RemotePort = envPort "AXOL_REMOTE_PORT" settings.RemotePort
                SdkPython = env "AXOL_SDK_PYTHON" settings.SdkPython
                AlmondHome = env "AXOL_ALMOND_HOME" settings.AlmondHome }

        let secrets =
            if ConnectionSettings.credentialTarget seeded = ConnectionSettings.credentialTarget settings then
                secrets
            else
                LoginSecrets("", "")

        ControllerState.init seeded secrets simulation error, Cmd.none

    let update
        (runtime: ControllerRuntime)
        (connection: ManagedConnection)
        (repository: SettingsRepository)
        (video: VideoRuntime)
        (arms: ArmRuntime)
        (workspace: ArmWorkspace)
        (chat: IArmChat)
        (copyText: string -> Threading.Tasks.Task)
        message
        model
        =
        let model, effects = ControllerState.update message model

        let command effect =
            match effect with
            | CapturePolicyCameras id ->
                Cmd.OfTask.perform
                    (fun () -> PolicyClient.capture video.PolicyAccess model.Simulation)
                    ()
                    (fun result -> PolicyCamerasCaptured(id, result))
            | PredictPolicy(id, endpoint, task, observation, cameras) ->
                Cmd.OfTask.perform (fun () -> PolicyClient.predict endpoint task observation cameras) () (fun result ->
                    PolicyPredictionReady(id, result))
            | OpenPolicyPreview plan ->
                Cmd.OfTask.perform PolicyPreview.openPlan plan (fun result -> PolicyPreviewLoaded(plan.Id, result))
            | CheckPolicyPreview plan ->
                Cmd.OfTask.perform PolicyPreview.completed plan (fun result -> PolicyPreviewChecked(plan.Id, result))
            | StartPolicyModelServer -> Cmd.OfTask.perform PolicyPreview.startServer () PolicyServerStarted
            | ConnectSession(settings, secrets, mode) ->
                Cmd.OfTask.perform
                    (fun () ->
                        task {
                            try
                                if not mode.IsSimulation then
                                    repository.Save(settings, secrets)

                                return connection.Connect(settings, secrets, mode = mode)
                            with error ->
                                return Error error.Message
                        })
                    ()
                    (fun result -> ConnectRequestFinished(mode, result))
            | CopyTextToClipboard text ->
                Cmd.OfTask.perform
                    (fun () ->
                        task {
                            try
                                do! copyText text
                                return Ok()
                            with error ->
                                return Error error.Message
                        })
                    ()
                    ClipboardFinished
            | InterpretNavigation(id, generation, settings, destination, target) ->
                Cmd.OfTask.perform
                    (fun () ->
                        task {
                            use http = new Net.Http.HttpClient()
                            return! Navigation.observe http settings destination target
                        })
                    ()
                    (fun result -> NavigationObserved(id, generation, target, result))
            | PrepareNavigationBase(generation, pose) ->
                Cmd.ofMsg (NavigationCommandFinished(runtime.PrepareNavigation(generation, pose)))
            | ExecuteNavigationStep step -> Cmd.ofMsg (NavigationCommandFinished(runtime.StartNavigation step))
            | ReleaseArmTorqueOnRobot
            | ChangeArmPairOnRobot _ ->
                let action, finished =
                    match effect with
                    | ChangeArmPairOnRobot(request, Some side) ->
                        ArmRecovery.releaseSingleArm side, (fun result -> ArmPairChanged(request, Some side, result))
                    | ChangeArmPairOnRobot(request, None) ->
                        ArmRecovery.restorePair, (fun result -> ArmPairChanged(request, None, result))
                    | _ -> ArmRecovery.releaseTorque, TorqueReleaseFinished

                Cmd.OfTask.perform
                    (fun () ->
                        task {
                            try
                                match connection.Snapshot.Stage, connection.ArmAccess with
                                | Ready, Some access ->
                                    runtime.Stop()
                                    do! arms.DisconnectAsync()

                                    if connection.Snapshot.Stage = Ready && connection.ArmAccess = Some access then
                                        return! action access
                                    else
                                        return Error "Robot session changed before torque release"
                                | _ -> return Error "Robot session ended before torque release"
                            with error ->
                                return Error error.Message
                        })
                    ()
                    finished
            | StartNativeJogOnRobot(settings, secrets) ->
                Cmd.OfTask.perform
                    (fun () ->
                        task {
                            try
                                if connection.Snapshot.Stage = Offline then
                                    return! NativeJog.start settings secrets
                                else
                                    return Error "Disconnect the desktop session before starting Jog."
                            with error ->
                                return
                                    Error
                                        $"Jog request unconfirmed. Check Almond Operations before retrying. {error.Message}"
                        })
                    ()
                    NativeJogFinished
            | SendArmCommand _
            | SendJointNudgeCommand _ ->
                let armCommand, completed =
                    match effect with
                    | SendJointNudgeCommand(id, armCommand) ->
                        armCommand, (fun result -> JointNudgeCommandQueued(id, result))
                    | SendArmCommand armCommand -> armCommand, (fun result -> ArmCommandQueued(armCommand, result))
                    | _ -> failwith "Arm command effect expected"

                let planned =
                    match armCommand with
                    | PlanArmAction action -> Some(action, SdkPlanner, FullChecks)
                    | PlanMathNetTranslation(side, delta) ->
                        Some(TranslateHand(side, delta), MathNetPlanner, FullChecks)
                    | PlanMathNetTranslationWithChecks(side, delta, checks) ->
                        Some(TranslateHand(side, delta), MathNetPlanner, checks)
                    | _ -> None

                match planned, model.Operator.Token with
                | Some(action, planner, checks), Some token when OperatorPolicy.armsReady model ->
                    match
                        TaskTableMode.workspace model.Workspace.TableMode model.Policy,
                        TaskWorkspace.minimumTipHeight model.Workspace model.Policy
                    with
                    | _, _ when model.Workspace.TipHeightEnabled && not model.Workspace.TipHeightSupported ->
                        Cmd.ofMsg (
                            completed (Error "Reconnect the matching adapter for scene height clearance support.")
                        )
                    | Error reason, _
                    | _, Error reason -> Cmd.ofMsg (completed (Error reason))
                    | Ok table, Ok minimum ->
                        let table = if model.Workspace.TableMode = ModelLed then None else table

                        let wire =
                            PlanOperatorAction
                                { Action = action
                                  Workspace = table
                                  MinimumTipHeight = minimum
                                  Token = token
                                  Planner = planner
                                  Checks = checks }

                        Cmd.OfAsync.perform arms.TrySubmitAsync wire completed
                | Some _, _ when model.Workspace.TipHeightEnabled ->
                    Cmd.ofMsg (completed (Error "Select Arms mode before planning with scene height clearance."))
                | _ -> Cmd.OfAsync.perform arms.TrySubmitAsync armCommand completed
            | InterpretArmRequest(id, settings, request) ->
                Cmd.OfTask.perform
                    (fun () ->
                        task {
                            try
                                let images =
                                    video.PeekFrames() |> Map.toList |> List.map (fun (_, frame) -> frame.Jpeg)

                                return!
                                    chat.ProposeAsync(
                                        settings,
                                        { request with Images = images },
                                        Threading.CancellationToken.None
                                    )
                            with error ->
                                return Error("Cosmos request failed: " + error.Message)
                        })
                    ()
                    (fun result -> CosmosFinished(id, request.Telemetry.Generation, result))
            | _ ->
                Cmd.OfTask.perform
                    (fun () ->
                        task {
                            try
                                match effect with
                                | SavePreferences(settings, secrets) ->
                                    repository.Save(settings, secrets)
                                    return Ok()
                                | ConnectSession _ -> return Ok()
                                | DisconnectSession ->
                                    runtime.Stop()
                                    arms.Stop()
                                    do! arms.DisconnectAsync()
                                    do! video.StopAsync()
                                    do! connection.DisconnectAsync()
                                    return Ok()
                                | StartCameras access ->
                                    do! video.StopAsync()

                                    match connection.Snapshot with
                                    | Connected(Some current) when current = access -> video.Start(access)
                                    | _ -> ()

                                    return Ok()
                                | StopCameras ->
                                    if connection.Snapshot.Stage <> Ready then
                                        do! video.StopAsync()

                                    return Ok()
                                | ArmWheels -> return runtime.Arm()
                                | StopWheels ->
                                    runtime.Stop()
                                    return Ok()
                                | StartArmConnection ->
                                    if connection.Snapshot.Stage = Ready then
                                        connection.ArmAccessAndTimeout
                                        |> Option.iter (fun (access, timeout) ->
                                            arms.Connect(
                                                access,
                                                connection.Simulation,
                                                remoteTimeoutMilliseconds = RemoteLinkTimeout.milliseconds timeout
                                            ))

                                    return Ok()
                                | StopArms ->
                                    arms.Stop()
                                    return Ok()
                                | ReleaseArmTorqueOnRobot
                                | ChangeArmPairOnRobot _
                                | StartNativeJogOnRobot _
                                | SendArmCommand _
                                | SendJointNudgeCommand _ -> return Ok()
                                | SaveArmWorkspace value ->
                                    workspace.Save value
                                    return Ok()
                                | InterpretArmRequest _
                                | InterpretNavigation _
                                | PrepareNavigationBase _
                                | ExecuteNavigationStep _ -> return Ok()
                                | CapturePolicyCameras _
                                | PredictPolicy _
                                | OpenPolicyPreview _
                                | CheckPolicyPreview _
                                | StartPolicyModelServer
                                | CopyTextToClipboard _ -> return Ok()
                            with error ->
                                return Error error.Message
                        })
                    ()
                    ActionFinished

        model, effects |> List.map command |> Cmd.batch
