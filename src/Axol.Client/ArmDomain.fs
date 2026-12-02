namespace Axol.Client

open System
open System.Diagnostics

type ArmAccess =
    { Endpoint: Uri
      TaskEndpoint: Uri
      Token: string }

type ArmSide =
    | LeftArm
    | RightArm

type ArmJoint =
    | Shoulder1
    | Shoulder2
    | Shoulder3
    | Elbow
    | Wrist1
    | Wrist2
    | Wrist3

module ArmJoint =
    let all = [ Shoulder1; Shoulder2; Shoulder3; Elbow; Wrist1; Wrist2; Wrist3 ]

    let name =
        function
        | Shoulder1 -> "shoulder_1"
        | Shoulder2 -> "shoulder_2"
        | Shoulder3 -> "shoulder_3"
        | Elbow -> "elbow"
        | Wrist1 -> "wrist_1"
        | Wrist2 -> "wrist_2"
        | Wrist3 -> "wrist_3"

    let index joint = all |> List.findIndex ((=) joint)

type HandTranslation =
    { Forward: float
      Left: float
      Up: float }

type ArmPose = { Left: float list; Right: float list }

module ArmPose =
    let jointNames =
        [ "shoulder_1"
          "shoulder_2"
          "shoulder_3"
          "elbow"
          "wrist_1"
          "wrist_2"
          "wrist_3" ]

    let values pose = pose.Left @ pose.Right

    let valid pose =
        pose.Left.Length = 7
        && pose.Right.Length = 7
        && values pose
           |> List.forall (fun value -> Double.IsFinite value && abs value <= 2.0 * Math.PI)

    let ofValues values =
        let values = values |> Seq.toList

        if values.Length <> 14 then
            invalidArg "values" "Fourteen joint positions required."

        let pose =
            { Left = List.take 7 values
              Right = List.skip 7 values }

        if not (valid pose) then
            invalidArg "values" "Invalid joint positions."

        pose

type SavedArmPose =
    { Id: Guid
      Name: string
      RobotHost: string
      ModelId: string
      Pose: ArmPose }

type ArmAction =
    | HoldCurrent
    | MoveToSavedPose of SavedArmPose
    | TranslateHand of ArmSide * HandTranslation
    | AdjustJoint of ArmSide * ArmJoint * deltaRadians: float

module ArmAction =
    let validate host modelId =
        function
        | HoldCurrent -> Ok()
        | MoveToSavedPose pose when pose.RobotHost = host && pose.ModelId = modelId && ArmPose.valid pose.Pose -> Ok()
        | MoveToSavedPose _ -> Error "Saved pose belongs to a different robot/model or contains invalid joints."
        | AdjustJoint(_, _, delta) ->
            if Double.IsFinite delta && abs delta > 0.0 && abs delta <= 5.0 * Math.PI / 180.0 then
                Ok()
            else
                Error "Joint step must be finite, nonzero, and at most 5 degrees."
        | TranslateHand(_, delta) ->
            let values = [ delta.Forward; delta.Left; delta.Up ]
            let length = sqrt (values |> List.sumBy (fun value -> value * value))

            if values |> List.forall Double.IsFinite && length > 0.0 && length <= 0.100001 then
                Ok()
            else
                Error "Hand translation must be finite, nonzero, and at most 10 cm."

    let describe =
        function
        | HoldCurrent -> "Hold both arms at their measured pose"
        | MoveToSavedPose pose -> "Move both arms to “" + pose.Name + "”"
        | AdjustJoint(side, joint, delta) ->
            sprintf
                "%s %s: %+.2f°; other joints held"
                (if side = LeftArm then "Left" else "Right")
                (ArmJoint.name joint)
                (delta * 180.0 / Math.PI)
        | TranslateHand(side, delta) ->
            sprintf
                "%s hand: forward %+.2f cm, left %+.2f cm, up %+.2f cm; orientation held"
                (if side = LeftArm then "Left" else "Right")
                (delta.Forward * 100.0)
                (delta.Left * 100.0)
                (delta.Up * 100.0)

type ArmPhase =
    | ReadOnlyArms
    | EnablingArms
    | HoldingArms
    | NavigationHoldingArms
    | OperatorWheelHold
    | PositioningHoldingArms
    | PlanningArms
    | ReadyArmPlan
    | MovingArms
    | FaultedArms

type ArmPlanner =
    | SdkPlanner
    | MathNetPlanner
    | AppFSharpPlanner
    | AxolJetsonPlanner

module ArmPlanner =
    let name =
        function
        | SdkPlanner -> "SDK"
        | MathNetPlanner -> "MathNet"
        | AppFSharpPlanner -> "App F#"
        | AxolJetsonPlanner -> "Axol on Jetson"

type ArmPlanPreview =
    { Id: Guid
      Epoch: int64
      ModelId: string
      Planner: ArmPlanner
      Start: ArmPose
      Target: ArmPose
      Duration: TimeSpan
      TipStart: HandTranslation list
      ElapsedSeconds: float option
      TipTarget: HandTranslation list }

type ArmPartHeight = { Part: string; HeightMetres: float }

type ArmTelemetry =
    { Generation: Guid
      Epoch: int64
      Phase: ArmPhase
      Enabled: bool
      ModeActive: bool
      Measured: ArmPose
      Target: ArmPose
      LowestParts: (ArmPartHeight * ArmPartHeight) option
      CapturedAt: int64
      ModelId: string
      Simulation: bool
      Plan: ArmPlanPreview option
      Fault: string option
      Reason: string
      MaxErrorRadians: float }

type ArmStartupInspection =
    { ActiveSide: ArmSide
      Active: float list
      PassiveProximal: float list }

type ArmSnapshot =
    | ArmsInspected of reason: string * ArmStartupInspection
    | ArmsOffline of reason: string
    | ArmsConnecting
    | ArmsConnected of ArmTelemetry

    member this.Telemetry =
        match this with
        | ArmsConnected value -> Some value
        | _ -> None

    member this.ModeActive = this.Telemetry |> Option.exists _.ModeActive

type ArmAuthority = { CanMove: bool; CapturedAt: int64 }

module ArmAuthority =
    let empty = { CanMove = false; CapturedAt = 0L }

    let age now value =
        if value.CapturedAt <= 0L || value.CapturedAt > now then
            Double.PositiveInfinity
        else
            Stopwatch.GetElapsedTime(value.CapturedAt, now).TotalMilliseconds

    let fresh now value = value.CanMove && age now value <= 100.0

    let freshForRemoteLink timeout now value =
        value.CanMove && age now value <= float (RemoteLinkTimeout.milliseconds timeout)

type FsIKChecks =
    | RequiredChecks
    | FullChecks

type OperatorArmPlanRequest =
    { Action: ArmAction
      Workspace: PolicyWorkspace option
      MinimumTipHeight: float option
      Token: Guid
      Planner: ArmPlanner
      Checks: FsIKChecks }

type ArmCommand =
    | PlanOperatorAction of OperatorArmPlanRequest
    | TaskCommand of operation: string * payload: string
    | PolicyCommand of PolicyArmCommand
    | EnableArmJoints
    | EnterNavigationHold of SavedArmPose
    | ExitNavigationHold
    | PlanArmAction of ArmAction
    | PlanMathNetTranslation of ArmSide * HandTranslation
    | PlanMathNetTranslationWithChecks of ArmSide * HandTranslation * FsIKChecks
    | StartArmPlan of Guid
    | StopArmMovement
    | ArmStatus
    | ArmPulse

type ArmProposal =
    | NoArmProposal
    | InterpretingArmRequest of requestId: Guid
    | ArmClarification of string
    | ProposedArmAction of ArmAction * explanation: string
    | RejectedArmProposal of string

type ArmChatSettings = { BaseUrl: string; Model: string }

module ArmChatSettings =
    let defaults =
        { BaseUrl = "http://127.0.0.1:8000/v1"
          Model = "nvidia/Cosmos3-Edge" }

type ArmChatRequest =
    { Text: string
      RobotHost: string
      Telemetry: ArmTelemetry
      SavedPoses: SavedArmPose list
      History: (string * string) list
      Images: byte array list }

type ArmChatReply =
    | ClarifyArmRequest of string
    | SuggestArmAction of ArmAction * string
    | RejectArmRequest of string

type ArmRemoteGrant =
    { Id: Guid
      Epoch: int64
      Deadline: float }
