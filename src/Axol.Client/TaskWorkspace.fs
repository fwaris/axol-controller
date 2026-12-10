namespace Axol.Client

open System
open System.Diagnostics
open System.IO
open System.Text.Json

type TaskExecutionMode =
    | ReviewInference
    | ContinuousTask

type TaskCompletionMode =
    | StopOrTimeLimit
    | DetectCompletion

/// Optional environment model for learned-policy tasks, never motor authority.
type TaskTableMode =
    | MeasuredTable
    | ModelLed

module TaskTableMode =
    let wire (mode: TaskTableMode) : string =
        match mode with
        | MeasuredTable -> "measured"
        | ModelLed -> "model_led"

    let parse (value: string) : TaskTableMode =
        match value with
        | "measured" -> MeasuredTable
        | "model_led" -> ModelLed
        | _ -> invalidArg "table_mode" "Unsupported task table mode"

    let workspace (mode: TaskTableMode) (policy: PolicyTrial) : Result<PolicyWorkspace option, string> =
        match mode with
        | MeasuredTable -> PolicyTrial.workspace policy |> Result.map Some
        | ModelLed -> Ok(PolicyTrial.workspace policy |> Result.toOption)

type WorkspacePage =
    | TasksPage
    | ManualPage
    | SetupPage

type TaskCardStatus =
    | PendingTask
    | ActiveTask
    | PausedTask
    | CompleteTask
    | StoppedTask
    | AttentionTask
    | InterruptedTask

type TaskCard =
    { Id: Guid
      Instruction: string
      DoneWhen: string
      LimitSeconds: int
      Mode: TaskExecutionMode
      Status: TaskCardStatus
      Evidence: string }

type TaskContinuation =
    | ReplaceInMotion
    | ObserveAfterHold

type TaskPredictionExtent =
    | FullPrediction
    | PredictionPrefix of step: int * scale: float

type MotionPreview =
    { Id: Guid
      Digest: string
      ModelId: string
      Duration: float
      Rate: float
      Joints: float list list
      Links: float list list list
      Continuation: TaskContinuation
      PredictionExtent: TaskPredictionExtent
      JointCorrections: int
      TableMode: TaskTableMode
      MinimumTipHeight: float option
      Workspace: PolicyWorkspace option }

/// Display geometry has no trajectory digest, execution plan, or measured table.
type SurfaceAudit =
    { FirstStep: int option
      Part: string
      Height: float
      Minimum: float
      Status: string }

type StereoRouteReview =
    { PlanId: Guid
      Digest: string
      Capture: Guid
      Generation: Guid
      Epoch: int64
      Held: bool
      ExpiresAt: int64
      ReducedMargin: bool
      RaisedReady: bool
      Conflicts: float list list }

type PoseDepthOverlay =
    { Grid: Axol.Motion.PoseDepthGrid
      Blocked: float list option
      PostureOnly: bool
      HeightOverrideAvailable: bool
      Review: StereoRouteReview option }

type VisualizationPreview =
    { Generation: Guid
      ModelId: string
      Duration: float
      Links: float list list list
      GrippersMeasured: bool
      IllustratedPose: Axol.Motion.DefaultPose option
      Depth: PoseDepthOverlay option
      SurfaceAudit: SurfaceAudit option
      CorrectedLinks: float list list list }

type TaskExecutionStrategy =
    | ObserveMoveHold
    | ExperimentalStreaming

type VisualizationRequest =
    { Id: Guid
      TaskId: Guid
      Generation: Guid
      Epoch: int64
      ModelId: string
      Instruction: string
      Endpoint: string
      MinimumTipHeight: float option
      TableMode: TaskTableMode
      Table: PolicyWorkspace option
      Strategy: TaskExecutionStrategy
      Started: int64 }

/// Native model output retained only for inspection, never an execution plan.
type TaskActionChunk =
    { RequestId: Guid
      ObservationId: Guid
      TaskId: Guid
      Generation: Guid
      InputState: float list
      Actions: float list list
      GrippersMeasured: bool option }

type TaskVisualization =
    | NoVisualization
    | CapturingVisualization of VisualizationRequest
    | ObservingVisualization of VisualizationRequest * cameras: string
    | PredictingVisualization of VisualizationRequest * observationId: Guid
    | RenderingVisualization of VisualizationRequest
    | VisualizationReady of VisualizationPreview
    | VisualizationError of string

type TaskPipeline =
    | PipelineIdle
    | CapturingTask of Guid
    | AwaitingTaskObservation of string
    | PredictingTask of Guid * cameras: string * started: int64
    | ValidatingTask of observationId: Guid
    | AwaitingReplacement
    | SubmittingPrediction of observationId: Guid
    | RetryPredictionAt of timestamp: int64
    | RetryTaskObservationAt of timestamp: int64 * reason: string

type TaskMotion =
    | NoTaskMotion
    | ReviewingMotion of MotionPreview * played: bool
    | RunningMotion of MotionPreview

type TaskSuccessor =
    | NoSuccessor
    | ValidatingSuccessor of observationId: Guid
    | ScheduledSuccessor of MotionPreview

type CompletionVerdict =
    | StillWorking
    | CompletionCandidate
    | CannotVerify
    | CompletionFailed

type CompletionEvidence =
    { Verdict: CompletionVerdict
      Evidence: string }

type VerificationState =
    | NotChecking
    | Checking of Guid
    | WaitingForCompletionHold
    | CheckingStationary of Guid

type TaskCycleState =
    | CycleObserving
    | CyclePredicting of Guid
    | CyclePlanning of Guid
    | CycleAwaitingAcceptance of Guid
    | CycleMoving of Guid
    | CycleVerifying of Guid
    | CycleHolding
    | CycleBlocked of string

type TaskRun =
    { Id: Guid
      Generation: Guid
      TaskId: Guid
      Remaining: Guid list
      Mode: TaskExecutionMode
      CompletionMode: TaskCompletionMode
      TableMode: TaskTableMode
      MinimumTipHeight: float option
      Started: int64
      Pipeline: TaskPipeline
      Stitching: bool
      Strategy: TaskExecutionStrategy
      Cycle: TaskCycleState
      Successor: TaskSuccessor
      ObservationMetadata: string option
      Motion: TaskMotion
      Verification: VerificationState
      NextCheck: int64
      Latency: float list
      Returning: bool
      ReturnName: string
      Accepted: bool
      PlanningRejections: int }

type WorkspaceStatus =
    | WorkspaceIdle
    | WorkspaceActive
    | WorkspacePaused
    | FreezeRequested of generation: Guid option * epoch: int64
    | FreezeForReturn of SavedArmPose * generation: Guid * epoch: int64
    | WorkspaceFrozen
    | HoldUnconfirmed
    | WorkspaceAttention of string
    | WorkspaceAtStart

type ServiceReadiness =
    | NotChecked
    | CheckingService
    | ServiceReady
    | ServiceSingleChunk
    | ServiceCartesianContinuous
    | ServicePreviewOnly of string
    | ServiceUnavailable of string

type DiagnosticVerbosity =
    | LogOff
    | LogError
    | LogWarning
    | LogInformation
    | LogDebug
    | LogTrace

module DiagnosticVerbosity =
    let choices =
        [ LogOff, "Off"
          LogError, "Error"
          LogWarning, "Warning"
          LogInformation, "Information"
          LogDebug, "Debug"
          LogTrace, "Trace" ]

    let name level =
        choices |> List.find (fst >> (=) level) |> snd

    let parse text =
        choices
        |> List.tryPick (fun (level, name) -> if name = text then Some level else None)
        |> Option.defaultValue LogInformation

type TaskProgressGuards =
    { MeasuredResponse: bool
      Negligible: bool
      Reversing: bool
      Rejections: bool }

module TaskProgressGuards =
    let defaults =
        { MeasuredResponse = true
          Negligible = true
          Reversing = true
          Rejections = true }

    let wire guards =
        {| version = 2
           measured_response = guards.MeasuredResponse
           negligible = guards.Negligible
           reversing = guards.Reversing
           rejections = guards.Rejections |}

module CycleGuardSettings =
    // Wire values are integers in the units shown, so settings survive JSON round trips exactly.
    let controls =
        [ "pose_gap_ms", "Maximum joint feedback gap across exposure (ms)", [ 50; 75; 100 ], 100
          "pose_offset_ms", "Maximum camera-to-joint sample offset (ms)", [ 25; 50 ], 50
          "progress_cycles", "Cycles before evaluating motion progress", [ 2; 3 ], 3
          "response_percent", "Minimum measured response (% of commanded movement)", [ 20; 30; 40 ], 20
          "rejection_count", "Consecutive rejected plans before pausing", [ 1; 2; 3 ], 3
          "extra_body_mm", "Additional swept body and cross-arm clearance (mm)", [ 0; 2; 5 ], 0
          "camera_skew_ms", "Maximum camera exposure skew (ms)", [ 75; 100; 150 ], 150
          "capture_age_ms", "Maximum age of live camera feedback (ms)", [ 250; 400; 500 ], 500
          "transfer_ms", "Maximum camera snapshot transfer age (ms)", [ 2000; 3500; 5000 ], 5000
          "cycle_seconds", "Maximum cycle duration (seconds)", [ 4; 6; 8 ], 8
          "travel_mm", "Maximum hand travel per cycle (mm)", [ 10; 20; 30 ], 30
          "jaw_permille", "Maximum endpoint jaw error (% of full travel)", [ 5; 10 ], 10
          "reserve_mm", "Minimum endpoint clearance above the scene margin (mm)", [ 5; 8; 10 ], 5
          "stable_ms", "Continuous in-tolerance feedback (ms)", [ 200; 300; 500 ], 200
          "age_s", "Maximum observation age (seconds)", [ 10; 20; 30 ], 30
          "start_joint_mdeg", "Maximum start joint drift (degrees)", [ 250; 500 ], 500
          "start_jaw_permille", "Maximum start jaw drift (% of full travel)", [ 10; 20 ], 20 ]

    let displayValue key (value: int) =
        match key with
        | "jaw_permille"
        | "start_jaw_permille" -> sprintf "%g" (float value / 10.)
        | "start_joint_mdeg" -> sprintf "%g" (float value / 1000.)
        | _ -> string value

    let defaults =
        controls |> List.map (fun (key, _, _, value) -> key, value) |> Map.ofList

type TaskWorkspace =
    { Page: WorkspacePage
      Preparation: PreparationState
      FormTaskId: Guid option
      Draft: string
      DoneWhen: string
      LimitText: string
      DraftMode: TaskExecutionMode
      CompletionMode: TaskCompletionMode
      TableMode: TaskTableMode
      TipHeightEnabled: bool
      TipHeightSupported: bool
      ModelLedSupported: bool
      ContinuitySupported: bool
      CartesianSupported: bool
      CartesianContinuitySupported: bool
      ProgressGuards: TaskProgressGuards
      ProgressGuardsSupported: bool
      CycleGuards: Map<string, int>
      EndpointPositionMm: int
      TaskGuardLimitsSupported: bool
      SequentialSupported: bool
      CartesianStrategy: TaskExecutionStrategy
      CycleReport: string
      Cards: TaskCard list
      Run: TaskRun option
      Status: WorkspaceStatus
      StartPose: Guid option
      StartPoseSimulation: bool option
      VerifierUrl: string
      VerifierModel: string
      RobotReady: bool
      MotionReady: ServiceReadiness
      VerifierReady: ServiceReadiness
      VerifierSeconds: float
      Preview: MotionPreview option
      Visualization: TaskVisualization
      MeasuredLinks: float list list
      MeasuredAt: int64
      PreviewPosition: float
      PreviewPlaying: bool
      PreviewStarted: int64
      PreviewSpeed: float
      PreviewCompleted: bool
      Compact: bool
      ShowSimulation: bool
      ShowVisualization: bool
      ShowRawActions: bool
      ActionChunk: TaskActionChunk option
      Notice: string
      TaskDiagnostics: string list
      DiagnosticVerbosity: DiagnosticVerbosity }

type WorkspaceMessage =
    | PolicyBackends of PolicyBackendAction
    | Preparation of PreparationMessage
    | SelectWorkspacePage of WorkspacePage
    | TaskDraftChanged of string
    | TaskConditionChanged of string
    | TaskLimitChanged of string
    | TaskModeChanged of TaskExecutionMode
    | TaskCardModeChanged of Guid * TaskExecutionMode
    | TaskMotionChecked of string * ServiceReadiness
    | TaskTableModeChanged of TaskTableMode
    | TipHeightEnabledChanged of bool
    | TaskCompletionModeChanged of TaskCompletionMode
    | DiagnosticVerbosityChanged of DiagnosticVerbosity
    | AddTask
    | RemoveTask of Guid
    | MoveTask of Guid * int
    | EditTask of Guid
    | StartTaskFlow
    | StartPreparedTask of Guid
    | StartSingleTask of Guid
    | PreviewContinuousTask of Guid
    | CycleGuardChanged of string * int
    | EndpointPositionChanged of int
    | TaskProgressGuardsChanged of TaskProgressGuards
    | TaskStrategyChanged of TaskExecutionStrategy
    | CycleEvidenceWritten of Result<unit, string>
    | VisualizeTask of Guid
    | PreviewTrainingReadyPose
    | VisualizationCaptured of Guid * Result<string, string>
    | VisualizationPredicted of Guid * Result<float list * float list list, string>
    | SolvedVisualizationPredicted of Guid * PolicyPreviewPrediction * JsonElement
    | VersionedVisualizationPredicted of Guid * Result<PolicyPreviewPrediction, string>
    | PauseTask
    | ResumeTask
    | FreezeRobot
    | ReturnToStart
    | ChooseStartPose of Guid option * bool
    | VerifierUrlChanged of string
    | VerifierModelChanged of string
    | CheckTaskServices
    | TaskServicesChecked of string * string * string * ServiceReadiness * Result<unit, string>
    | WorkspaceDisplayClock of int64
    | ScheduledTaskWake of run: Guid * timestamp: int64
    | TaskClock of int64
    | TaskWireReceived of string
    | TaskCommandQueued of Guid * string * Result<unit, string>
    | TaskCameraPrepared of Guid * Guid * Result<string * string, string>
    | TaskCameraCaptured of Guid * Guid * Result<string, string>
    | TaskInferenceReady of Guid * Guid * float * Result<float list * float list list, string>
    | DesktopTaskInferenceReady of Guid * Guid * float * Result<float list * float list list, string>
    | CartesianTaskInferenceReady of Guid * Guid * float * Result<PolicyPreviewPrediction, string>
    | DesktopTaskSubmissionFinished of Guid * Guid * Result<unit, string>
    | TaskVerificationReady of Guid * Guid * bool * float * Result<CompletionEvidence, string>
    | TaskStorageFailed of string
    | PlayTaskPreview
    | PauseTaskPreviewAt of float
    | ScrubTaskPreview of float
    | SetTaskPreviewSpeed of float
    | ExecuteTaskPreview
    | WorkspaceWidthChanged of bool
    | ShowSimulationChanged of bool
    | ShowVisualizationChanged of bool
    | ShowRawActionsChanged of bool

type WorkspaceEffect =
    | ParkForOperator of Guid
    | PrepareLiftBase of HeldPoseBinding
    | PrepareOperatorBase of HeldPoseBinding
    | DispatchWorkspace of WorkspaceMessage
    | PreparePositioningBase of PositioningBinding
    | ArmPositioningBase of PositioningBinding
    | ParkPositioningBase
    | StopPositioningBase
    | SendTaskCommand of Guid * string * string
    | CaptureTaskObservation of Guid * Guid
    | InferTask of Guid * Guid * string * string * string * string
    | SubmitDesktopTask of
        run: Guid *
        observation: Guid *
        generation: Guid *
        actions: float list list *
        latency: float *
        inferenceSeconds: float
    | VerifyTask of Guid * Guid * bool * string * string * string
    | RecordCycleReceipt of string
    | SubmitCartesianTask of Guid * Guid * Guid * PolicyPreviewPrediction * float * float
    | ProbeTaskMotion of string
    | ProbeOperatorModels of Guid * string * string * string * bool
    | ProbeTaskServices of string * string * string
    | CancelTaskRequests
    | CaptureVisualization of Guid
    | InferVisualization of Guid * string * string * string * string
    | FreezeTaskTransports
    | SaveTaskWorkspace

module TaskWorkspace =
    [<Literal>]
    let JointTargetPolicy = "range_margin_10pct_v1"

    let completionCondition (instruction: string) (doneWhen: string) =
        if String.IsNullOrWhiteSpace doneWhen then
            instruction.Trim()
        else
            doneWhen.Trim()

    let motionPrompt (card: TaskCard) =
        let instruction = card.Instruction.Trim()
        let condition = completionCondition instruction card.DoneWhen

        if condition = instruction then
            instruction
        else
            $"{instruction}\nDone when: {condition}"

    let requiresVerifier (mode: TaskExecutionMode) (completion: TaskCompletionMode) : bool =
        mode = ContinuousTask && completion = DetectCompletion

    let completionDescription =
        function
        | StopOrTimeLimit -> "Runs until Stop / Freeze or the time limit."
        | DetectCompletion -> "Automatic goal detection enabled."

    let visualizationRequest =
        function
        | CapturingVisualization request
        | ObservingVisualization(request, _)
        | PredictingVisualization(request, _)
        | RenderingVisualization request -> Some request
        | _ -> None

    let hasPreview (workspace: TaskWorkspace) =
        workspace.Preview.IsSome
        || (match workspace.Visualization with
            | VisualizationReady _ -> true
            | _ -> false)

    let visualizationWarning =
        "Visualization only: table clearance, collisions, actuator limits and motion timing are not validated. Execution is disabled."

    let visualizationPreview generation (value: JsonElement) grippersMeasured : VisualizationPreview =
        let links =
            value.GetProperty("links").EnumerateArray()
            |> Seq.map (fun frame ->
                frame.EnumerateArray()
                |> Seq.map (fun point -> point.EnumerateArray() |> Seq.map _.GetDouble() |> Seq.toList)
                |> Seq.toList)
            |> Seq.toList

        let modelId =
            value.GetProperty("model_id").GetString()
            |> Option.ofObj
            |> Option.defaultValue ""

        let duration = value.GetProperty("duration").GetDouble()

        if
            not (value.GetProperty("visualization_only").GetBoolean())
            || modelId.Length <> 64
            || not (Double.IsFinite duration)
            || duration <= 0.
            || duration > 24.
            || links.Length <> 33
            || links
               |> List.exists (fun frame ->
                   frame.Length <> 18
                   || frame
                      |> List.exists (fun point ->
                          point.Length <> 3
                          || point |> List.exists (fun x -> not (Double.IsFinite x) || abs x > 3.)))
        then
            invalidArg "value" "Invalid display-only visualization"

        { Generation = generation
          ModelId = modelId
          Duration = duration
          Links = links
          GrippersMeasured = grippersMeasured
          SurfaceAudit =
            match value.TryGetProperty "surface_audit" with
            | true, audit when audit.ValueKind = JsonValueKind.Object ->
                let step =
                    match audit.TryGetProperty "first_step" with
                    | true, s when s.ValueKind = JsonValueKind.Number -> Some(s.GetInt32())
                    | _ -> None

                let height, minimum =
                    audit.GetProperty("height").GetDouble(), audit.GetProperty("minimum").GetDouble()

                if
                    not (Double.IsFinite height && Double.IsFinite minimum)
                    || step |> Option.exists (fun i -> i < -1 || i > 31)
                then
                    invalidArg "value" "Invalid surface preview audit"

                Some
                    { FirstStep = step
                      Part =
                        audit.GetProperty("part").GetString()
                        |> Option.ofObj
                        |> Option.defaultValue "unknown"
                      Height = height
                      Minimum = minimum
                      Status =
                        audit.GetProperty("status").GetString()
                        |> Option.ofObj
                        |> Option.defaultValue "" }
            | _ -> None
          IllustratedPose = None
          Depth = None
          CorrectedLinks =
            match value.TryGetProperty "corrected_links" with
            | true, corrected ->
                let points =
                    corrected.EnumerateArray()
                    |> Seq.map (fun frame ->
                        frame.EnumerateArray()
                        |> Seq.map (fun point -> point.EnumerateArray() |> Seq.map _.GetDouble() |> Seq.toList)
                        |> Seq.toList)
                    |> Seq.toList

                if
                    points.IsEmpty
                    || points.Length > 250
                    || points
                       |> List.exists (fun frame ->
                           frame.Length <> 18
                           || frame
                              |> List.exists (fun p ->
                                  p.Length <> 3
                                  || p |> List.exists (fun n -> not (Double.IsFinite n) || abs n > 3.)))
                then
                    invalidArg "value" "Invalid corrected preview geometry"

                points
            | _ -> [] }

    let minimumTipHeight (workspace: TaskWorkspace) (policy: PolicyTrial) : Result<float option, string> =
        if workspace.TipHeightEnabled then
            PolicyTrial.minimumTipHeight policy |> Result.map Some
        else
            Ok None

    let empty =
        { Page = TasksPage
          Preparation = Preparation.empty
          FormTaskId = None
          Draft = ""
          DoneWhen = ""
          LimitText = "120"
          DraftMode = ReviewInference
          CompletionMode = StopOrTimeLimit
          TableMode = ModelLed
          TipHeightEnabled = false
          TipHeightSupported = false
          ModelLedSupported = false
          ContinuitySupported = false
          CartesianSupported = false
          CartesianContinuitySupported = false
          ProgressGuards = TaskProgressGuards.defaults
          ProgressGuardsSupported = false
          CycleGuards = CycleGuardSettings.defaults
          EndpointPositionMm = 4
          TaskGuardLimitsSupported = false
          SequentialSupported = false
          CartesianStrategy = ObserveMoveHold
          CycleReport = ""
          Cards = []
          Run = None
          Status = WorkspaceIdle
          StartPose = None
          StartPoseSimulation = None
          VerifierUrl = "http://127.0.0.1:8000/v1"
          VerifierModel = "nvidia/Cosmos3-Edge"
          RobotReady = false
          MotionReady = NotChecked
          VerifierReady = NotChecked
          VerifierSeconds = 0.
          Preview = None
          Visualization = NoVisualization
          MeasuredLinks = []
          MeasuredAt = 0L
          PreviewPosition = 0.
          PreviewPlaying = false
          PreviewStarted = 0L
          PreviewSpeed = 1.
          PreviewCompleted = false
          Compact = false
          ShowSimulation = true
          ShowVisualization = true
          ShowRawActions = false
          ActionChunk = None
          Notice = "Describe a task, then preview it or start a continuous flow."
          TaskDiagnostics = []
          DiagnosticVerbosity = LogInformation }

    let modeName =
        function
        | ReviewInference -> "One chunk"
        | ContinuousTask -> "Continuous"

    let cardStatus =
        function
        | PendingTask -> "Pending"
        | ActiveTask -> "Running"
        | PausedTask -> "Paused"
        | CompleteTask -> "Complete"
        | StoppedTask -> "Stopped"
        | AttentionTask -> "Needs attention"
        | InterruptedTask -> "Interrupted"

    let status workspace =
        match workspace.Status with
        | WorkspaceIdle -> "Ready"
        | WorkspaceActive ->
            match workspace.Run with
            | Some run when run.Returning -> "Returning to start"
            | Some run when run.Strategy = ObserveMoveHold ->
                match run.Cycle with
                | CycleObserving -> "Observing"
                | CyclePredicting _ -> "Predicting"
                | CyclePlanning _ -> "Planning"
                | CycleAwaitingAcceptance _ -> "Awaiting robot acceptance"
                | CycleMoving _ -> "Moving"
                | CycleVerifying _ -> "Verifying measured movement"
                | CycleHolding -> "Holding"
                | CycleBlocked reason -> reason
            | Some { Verification = WaitingForCompletionHold | CheckingStationary _ } -> "Checking result"
            | Some { Motion = ReviewingMotion(_, false) } -> "Preview ready"
            | Some { Motion = ReviewingMotion(_, true) } -> "Ready to execute"
            | Some { Motion = RunningMotion _
                     Stitching = true } -> "Moving · predicting next motion"
            | Some { Successor = ValidatingSuccessor _
                     Stitching = true } -> "Planning next motion"
            | Some { Pipeline = PredictingTask _ } -> "Predicting next motion"
            | Some { Pipeline = ValidatingTask _ } -> "Validating motion"
            | _ -> "Running"
        | WorkspacePaused -> "Paused"
        | FreezeRequested _
        | FreezeForReturn _ -> "Freeze requested"
        | WorkspaceFrozen -> "Holding confirmed"
        | HoldUnconfirmed -> "Hold unconfirmed"
        | WorkspaceAttention _ -> "Needs attention"
        | WorkspaceAtStart -> "At start · stopped"

    let background workspace =
        match workspace.Status, workspace.Run with
        | WorkspaceActive, Some run -> run.Returning || run.Mode = ContinuousTask
        | FreezeForReturn _, _ -> true
        | _ -> false

    let permitsAuthority focused minimized workspace =
        background workspace
        || (focused && not minimized && workspace.Status = WorkspaceActive)

    let preview (value: JsonElement) =
        let rows (v: JsonElement) =
            v.EnumerateArray()
            |> Seq.map (fun r -> r.EnumerateArray() |> Seq.map _.GetDouble() |> Seq.toList)
            |> Seq.toList

        let links =
            value.GetProperty("links").EnumerateArray() |> Seq.map rows |> Seq.toList

        let joints = rows (value.GetProperty("preview16"))

        let mode =
            match value.TryGetProperty "table_mode" with
            | true, mode ->
                mode.GetString()
                |> Option.ofObj
                |> Option.defaultValue ""
                |> TaskTableMode.parse
            | _ -> MeasuredTable

        let table =
            match mode, value.TryGetProperty "workspace" with
            | ModelLed, (false, _) -> None
            | ModelLed, (true, table) when table.ValueKind = JsonValueKind.Null -> None
            | _, (true, table) when table.ValueKind = JsonValueKind.Object ->
                Some
                    { Height = table.GetProperty("height").GetDouble()
                      Near = table.GetProperty("near").GetDouble()
                      Far = table.GetProperty("far").GetDouble()
                      Right = table.GetProperty("right").GetDouble()
                      Left = table.GetProperty("left").GetDouble() }
            | _ -> invalidArg "value" "Task table mode and workspace do not match"

        let duration = value.GetProperty("duration").GetDouble()

        let digest =
            (value.GetProperty("digest").GetString()
             |> Option.ofObj
             |> Option.defaultValue "")

        let model =
            (value.GetProperty("model_id").GetString()
             |> Option.ofObj
             |> Option.defaultValue "")

        if
            duration <= 0.
            || duration > 24.
            || digest.Length <> 64
            || model.Length <> 64
            || joints.Length <> links.Length
            || joints.Length < 2
            || joints
               |> List.exists (fun r -> r.Length <> 16 || r |> List.exists (Double.IsFinite >> not))
            || links
               |> List.exists (fun f ->
                   f.Length <> 18
                   || f
                      |> List.exists (fun p -> p.Length <> 3 || p |> List.exists (Double.IsFinite >> not)))
        then
            invalidArg "value" "Invalid bounded motion preview"

        let continuous =
            match value.TryGetProperty "continuity_version" with
            | true, version -> version.ValueKind = JsonValueKind.Number && version.GetInt32() = 1
            | _ -> false

        let continuation =
            match value.TryGetProperty "task_execution_policy" with
            | true, policy when
                policy.GetString() = "bounded_prefix_v1"
                && continuous
                && (match value.TryGetProperty "fresh_after_hold" with
                    | true, flag -> flag.ValueKind = JsonValueKind.False
                    | _ -> false)
                ->
                ReplaceInMotion
            | true, policy when
                policy.GetString() = "bounded_prefix_v1"
                && (match value.TryGetProperty "fresh_after_hold" with
                    | true, fresh -> fresh.ValueKind = JsonValueKind.True
                    | _ -> false)
                ->
                ObserveAfterHold
            | false, _ when not (fst (value.TryGetProperty "fresh_after_hold")) -> ReplaceInMotion
            | _ -> invalidArg "value" "Unsupported task execution policy"

        let extent =
            match value.TryGetProperty "task_prefix" with
            | false, _ -> FullPrediction
            | true, prefix ->
                let step = prefix.GetProperty("step").GetInt32()
                let scale = prefix.GetProperty("scale").GetDouble()

                if
                    continuation <> ObserveAfterHold
                    || prefix.GetProperty("version").GetInt32() <> 1
                    || duration <> 6.
                    || step < 0
                    || step >= 32
                    || not (Double.IsFinite scale)
                    || scale <= 0.
                    || scale > 1.
                then
                    invalidArg "value" "Invalid short task prefix"

                PredictionPrefix(step, scale)

        let jointCorrections =
            match value.TryGetProperty "joint_target_policy" with
            | true, policy when
                (continuation = ObserveAfterHold || continuous)
                && policy.GetString() = JointTargetPolicy
                ->
                let count = value.GetProperty("joint_correction_count").GetInt32()

                if count < 0 || count > 448 then
                    invalidArg "value" "Invalid joint correction count"

                count
            | false, _ when not (fst (value.TryGetProperty "joint_correction_count")) -> 0
            | _ -> invalidArg "value" "Unsupported joint prediction correction policy"

        { Id = Guid.Parse((value.GetProperty("id").GetString() |> Option.ofObj |> Option.defaultValue ""))
          Digest = digest
          ModelId = model
          Duration = duration
          Rate = value.GetProperty("preview_rate").GetDouble()
          Joints = joints
          Links = links
          Continuation = continuation
          PredictionExtent = extent
          JointCorrections = jointCorrections
          TableMode = mode
          MinimumTipHeight =
            match value.TryGetProperty "minimum_tip_height" with
            | true, height when height.ValueKind = JsonValueKind.Number ->
                let floor = height.GetDouble()

                if
                    not (Double.IsFinite floor)
                    || floor <= -1.
                    || floor >= 2.
                    || (value.GetProperty "tip_height_version").GetInt32()
                       <> Axol.Motion.SurfacePolicy.Version
                    || (value.GetProperty "gripper_surface_margin").GetDouble()
                       <> Axol.Motion.SurfacePolicy.Margin
                    || (value.GetProperty "gripper_surface_geometry").GetString()
                       <> Axol.Motion.SurfacePolicy.GeometryId
                then
                    invalidArg "value" "Invalid gripper surface constraint"

                Some floor
            | _ -> None
          Workspace = table }

/// Atomic persistence contains no credentials, frames, or movement authority.
module TaskWorkspaceStore =
    let path () =
        Path.Combine(
            Environment.GetFolderPath Environment.SpecialFolder.LocalApplicationData,
            "Axol.Controller",
            "tasks.json"
        )

    let saveTo path (workspace: TaskWorkspace) (policy: PolicyTrial) =
        let cards =
            workspace.Cards
            |> List.filter (fun card -> Some card.Id <> workspace.FormTaskId)
            |> List.map (fun c ->
                {| id = string c.Id
                   instruction = c.Instruction
                   done_when = c.DoneWhen
                   limit = c.LimitSeconds
                   mode = TaskWorkspace.modeName c.Mode
                   status = TaskWorkspace.cardStatus c.Status
                   evidence = c.Evidence |})

        let json =
            JsonSerializer.Serialize(
                {| version = 1
                   draft_instruction = workspace.Draft
                   draft_condition = workspace.DoneWhen
                   draft_limit = workspace.LimitText
                   cards = cards
                   show_visualization = workspace.ShowVisualization
                   show_raw_actions = workspace.ShowRawActions
                   diagnostic_verbosity = DiagnosticVerbosity.name workspace.DiagnosticVerbosity
                   task_table_mode = TaskTableMode.wire workspace.TableMode
                   stop_measured_response = workspace.ProgressGuards.MeasuredResponse
                   stop_negligible = workspace.ProgressGuards.Negligible
                   stop_reversing = workspace.ProgressGuards.Reversing
                   stop_rejections = workspace.ProgressGuards.Rejections
                   minimum_tip_height_enabled = workspace.TipHeightEnabled
                   cycle_guards = workspace.CycleGuards
                   endpoint_position_mm = workspace.EndpointPositionMm
                   cartesian_streaming = (workspace.CartesianStrategy = ExperimentalStreaming)
                   continuous_default = (workspace.DraftMode = ContinuousTask)
                   automatic_completion = (workspace.CompletionMode = DetectCompletion)
                   start_pose = workspace.StartPose |> Option.map string |> Option.defaultValue ""
                   start_simulation = workspace.StartPoseSimulation |> Option.toNullable
                   verifier_url = workspace.VerifierUrl
                   verifier_model = workspace.VerifierModel
                   table_height = policy.TableHeight
                   table_footprint = policy.TableFootprint
                   policy_backends =
                    policy.Backends
                    |> List.map (fun entry -> {| name = entry.Name; url = entry.Url |})
                   policy_endpoint = policy.Endpoint |}
            )

        Directory.CreateDirectory(Path.GetDirectoryName(path: string) |> Option.ofObj |> Option.defaultValue ".")
        |> ignore

        File.WriteAllText(path + ".new", json)
        File.Move(path + ".new", path, true)

    let loadFrom path =
        if not (File.Exists path) then
            TaskWorkspace.empty, PolicyTrial.empty
        else
            use doc = JsonDocument.Parse(File.ReadAllText path)
            let root = doc.RootElement

            if root.GetProperty("version").GetInt32() <> 1 then
                failwith "Unsupported task history version"

            let text name (v: JsonElement) =
                (v.GetProperty(name: string).GetString()
                 |> Option.ofObj
                 |> Option.defaultValue "")

            let cards =
                root.GetProperty("cards").EnumerateArray()
                |> Seq.truncate 200
                |> Seq.map (fun c ->
                    let status =
                        match text "status" c with
                        | "Pending" -> PendingTask
                        | "Complete" -> CompleteTask
                        | "Stopped" -> StoppedTask
                        | "Needs attention" -> AttentionTask
                        | _ -> InterruptedTask

                    { Id = Guid.Parse(text "id" c)
                      Instruction = text "instruction" c
                      DoneWhen = text "done_when" c
                      LimitSeconds = c.GetProperty("limit").GetInt32()
                      Mode =
                        (if text "mode" c = "Continuous" then
                             ContinuousTask
                         else
                             ReviewInference)
                      Status = status
                      Evidence = text "evidence" c })
                |> Seq.toList

            let selected =
                match Guid.TryParse(text "start_pose" root) with
                | true, id -> Some id
                | _ -> None

            let sim =
                match root.GetProperty("start_simulation").ValueKind with
                | JsonValueKind.True -> Some true
                | JsonValueKind.False -> Some false
                | _ -> None

            let preference name fallback =
                match root.TryGetProperty(name: string) with
                | true, value when value.ValueKind = JsonValueKind.True -> true
                | true, value when value.ValueKind = JsonValueKind.False -> false
                | _ -> fallback

            let draftText name fallback =
                match root.TryGetProperty(name: string) with
                | true, value when value.ValueKind = JsonValueKind.String ->
                    value.GetString() |> Option.ofObj |> Option.defaultValue ""
                | _ -> fallback

            let latest = List.tryLast cards

            let savedEndpoint =
                let saved = text "policy_endpoint" root

                if root.TryGetProperty "policy_backends" |> fst then
                    saved
                else
                    PolicyEndpoint.migrate saved

            let endpoint =
                PolicyEndpoint.normalize savedEndpoint |> Result.defaultValue savedEndpoint

            let backends =
                match root.TryGetProperty "policy_backends" with
                | true, entries when entries.ValueKind = JsonValueKind.Array ->
                    entries.EnumerateArray()
                    |> Seq.fold
                        (fun saved entry ->
                            if entry.ValueKind <> JsonValueKind.Object then
                                saved
                            else
                                match entry.TryGetProperty "name", entry.TryGetProperty "url" with
                                | (true, n), (true, u) when
                                    n.ValueKind = JsonValueKind.String && u.ValueKind = JsonValueKind.String
                                    ->
                                    match
                                        PolicyEndpoint.validate
                                            saved
                                            None
                                            { Name = nonNull (n.GetString())
                                              Url = nonNull (u.GetString()) }
                                    with
                                    | Ok value -> saved @ [ value ]
                                    | Error _ -> saved
                                | _ -> saved)
                        []
                | _ -> PolicyEndpoint.defaults

            let backends =
                if backends |> List.exists (fun entry -> entry.Url = endpoint) then
                    backends
                else
                    backends @ [ { Name = endpoint; Url = endpoint } ]

            { TaskWorkspace.empty with
                Draft = draftText "draft_instruction" (latest |> Option.map _.Instruction |> Option.defaultValue "")
                DoneWhen = draftText "draft_condition" (latest |> Option.map _.DoneWhen |> Option.defaultValue "")
                LimitText =
                    draftText
                        "draft_limit"
                        (latest
                         |> Option.map (fun c -> string c.LimitSeconds)
                         |> Option.defaultValue TaskWorkspace.empty.LimitText)
                ShowVisualization = preference "show_visualization" true
                ShowRawActions = preference "show_raw_actions" false
                DiagnosticVerbosity =
                    match root.TryGetProperty "diagnostic_verbosity" with
                    | true, value when value.ValueKind = JsonValueKind.String ->
                        value.GetString()
                        |> Option.ofObj
                        |> Option.map DiagnosticVerbosity.parse
                        |> Option.defaultValue LogInformation
                    | _ -> LogInformation
                ProgressGuards =
                    { MeasuredResponse = preference "stop_measured_response" true
                      Negligible = preference "stop_negligible" true
                      Reversing = preference "stop_reversing" true
                      Rejections = preference "stop_rejections" true }
                TipHeightEnabled = preference "minimum_tip_height_enabled" false
                TableMode =
                    match root.TryGetProperty "task_table_mode" with
                    | true, value ->
                        value.GetString()
                        |> Option.ofObj
                        |> Option.defaultValue ""
                        |> TaskTableMode.parse
                    | _ -> ModelLed
                CycleGuards =
                    CycleGuardSettings.controls
                    |> List.map (fun (key, _, choices, fallback) ->
                        let value =
                            match root.TryGetProperty "cycle_guards" with
                            | true, obj when obj.ValueKind = JsonValueKind.Object ->
                                match obj.TryGetProperty(key: string) with
                                | true, n when n.ValueKind = JsonValueKind.Number ->
                                    match n.TryGetInt32() with
                                    | true, v when List.contains v choices -> v
                                    | _ -> fallback
                                | _ -> fallback
                            | _ -> fallback

                        key, value)
                    |> Map.ofList
                EndpointPositionMm =
                    match root.TryGetProperty "endpoint_position_mm" with
                    | true, value when
                        value.ValueKind = JsonValueKind.Number
                        && (value.TryGetInt32() = (true, 3) || value.TryGetInt32() = (true, 4))
                        ->
                        value.GetInt32()
                    | _ -> TaskWorkspace.empty.EndpointPositionMm
                CartesianStrategy =
                    if preference "cartesian_streaming" false then
                        ExperimentalStreaming
                    else
                        ObserveMoveHold
                DraftMode =
                    if preference "continuous_default" false then
                        ContinuousTask
                    else
                        ReviewInference
                CompletionMode =
                    if preference "automatic_completion" false then
                        DetectCompletion
                    else
                        StopOrTimeLimit
                Cards = cards
                StartPose = selected
                StartPoseSimulation = sim
                VerifierUrl = text "verifier_url" root
                VerifierModel = text "verifier_model" root },
            { PolicyTrial.empty with
                TableHeight =
                    match root.TryGetProperty "table_height" with
                    | true, value ->
                        value.GetString()
                        |> Option.ofObj
                        |> Option.defaultValue ""
                        |> PolicyTrial.tableHeightOrDefault
                    | _ -> PolicyTrial.defaultTableHeight
                TableFootprint = text "table_footprint" root
                Backends = backends
                Endpoint = endpoint }
