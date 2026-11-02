namespace Axol.Client

open System
open System.Diagnostics
open System.IO
open System.Text.Json

type TaskExecutionMode =
    | ReviewInference
    | ContinuousTask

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

type MotionPreview =
    { Id: Guid
      Digest: string
      ModelId: string
      Duration: float
      Rate: float
      Joints: float list list
      Links: float list list list
      TableMode: TaskTableMode
      Workspace: PolicyWorkspace option }

/// Display geometry has no trajectory digest, execution plan, or measured table.
type VisualizationPreview =
    { Generation: Guid
      ModelId: string
      Duration: float
      Links: float list list list
      GrippersMeasured: bool }

type VisualizationRequest =
    { Id: Guid
      TaskId: Guid
      Generation: Guid
      Epoch: int64
      ModelId: string
      Instruction: string
      Endpoint: string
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
    | ValidatingTask
    | AwaitingReplacement

type TaskMotion =
    | NoTaskMotion
    | ReviewingMotion of MotionPreview * played: bool
    | RunningMotion of MotionPreview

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

type TaskRun =
    { Id: Guid
      Generation: Guid
      TaskId: Guid
      Remaining: Guid list
      Mode: TaskExecutionMode
      TableMode: TaskTableMode
      Started: int64
      Pipeline: TaskPipeline
      Motion: TaskMotion
      Verification: VerificationState
      NextCheck: int64
      Latency: float list
      Returning: bool
      ReturnName: string
      Accepted: bool }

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
    | ServiceUnavailable of string

type TaskWorkspace =
    { Page: WorkspacePage
      Preparation: PreparationState
      Draft: string
      DoneWhen: string
      LimitText: string
      DraftMode: TaskExecutionMode
      TableMode: TaskTableMode
      ModelLedSupported: bool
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
      Notice: string }

type WorkspaceMessage =
    | Preparation of PreparationMessage
    | SelectWorkspacePage of WorkspacePage
    | TaskDraftChanged of string
    | TaskConditionChanged of string
    | TaskLimitChanged of string
    | TaskModeChanged of TaskExecutionMode
    | TaskTableModeChanged of TaskTableMode
    | AddTask
    | RemoveTask of Guid
    | MoveTask of Guid * int
    | EditTask of Guid
    | StartTaskFlow
    | StartSingleTask of Guid
    | PreviewContinuousTask of Guid
    | VisualizeTask of Guid
    | PreviewTrainingReadyPose
    | VisualizationCaptured of Guid * Result<string, string>
    | VisualizationPredicted of Guid * Result<float list * float list list, string>
    | PauseTask
    | ResumeTask
    | FreezeRobot
    | ReturnToStart
    | ChooseStartPose of Guid option * bool
    | VerifierUrlChanged of string
    | VerifierModelChanged of string
    | CheckTaskServices
    | TaskServicesChecked of string * string * string * Result<unit, string> * Result<unit, string>
    | TaskClock of int64
    | TaskWireReceived of string
    | TaskCommandQueued of Guid * string * Result<unit, string>
    | TaskCameraCaptured of Guid * Guid * Result<string, string>
    | TaskInferenceReady of Guid * Guid * float * Result<float list * float list list, string>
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
    | PreparePositioningBase of PositioningBinding
    | ArmPositioningBase of PositioningBinding
    | ParkPositioningBase
    | StopPositioningBase
    | SendTaskCommand of Guid * string * string
    | CaptureTaskObservation of Guid * Guid
    | InferTask of Guid * Guid * string * string * string * string
    | VerifyTask of Guid * Guid * bool * string * string * string
    | ProbeTaskServices of string * string * string
    | CancelTaskRequests
    | CaptureVisualization of Guid
    | InferVisualization of Guid * string * string * string * string
    | FreezeTaskTransports
    | SaveTaskWorkspace

module TaskWorkspace =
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
          GrippersMeasured = grippersMeasured }

    let empty =
        { Page = TasksPage
          Preparation = Preparation.empty
          Draft = ""
          DoneWhen = ""
          LimitText = "120"
          DraftMode = ReviewInference
          TableMode = MeasuredTable
          ModelLedSupported = false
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
          Notice = "Describe a task, then preview it or start a continuous flow." }

    let modeName =
        function
        | ReviewInference -> "Review each inference"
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
            | Some { Verification = WaitingForCompletionHold | CheckingStationary _ } -> "Checking result"
            | Some { Motion = ReviewingMotion(_, false) } -> "Preview ready"
            | Some { Motion = ReviewingMotion(_, true) } -> "Ready to execute"
            | Some { Pipeline = PredictingTask _ } -> "Predicting next motion"
            | Some { Pipeline = ValidatingTask } -> "Validating motion"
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

        { Id = Guid.Parse((value.GetProperty("id").GetString() |> Option.ofObj |> Option.defaultValue ""))
          Digest = digest
          ModelId = model
          Duration = duration
          Rate = value.GetProperty("preview_rate").GetDouble()
          Joints = joints
          Links = links
          TableMode = mode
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
                   cards = cards
                   show_visualization = workspace.ShowVisualization
                   show_raw_actions = workspace.ShowRawActions
                   task_table_mode = TaskTableMode.wire workspace.TableMode
                   start_pose = workspace.StartPose |> Option.map string |> Option.defaultValue ""
                   start_simulation = workspace.StartPoseSimulation |> Option.toNullable
                   verifier_url = workspace.VerifierUrl
                   verifier_model = workspace.VerifierModel
                   table_height = policy.TableHeight
                   table_footprint = policy.TableFootprint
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

            { TaskWorkspace.empty with
                ShowVisualization = preference "show_visualization" true
                ShowRawActions = preference "show_raw_actions" false
                TableMode =
                    match root.TryGetProperty "task_table_mode" with
                    | true, value ->
                        value.GetString()
                        |> Option.ofObj
                        |> Option.defaultValue ""
                        |> TaskTableMode.parse
                    | _ -> MeasuredTable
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
                Endpoint = text "policy_endpoint" root }
