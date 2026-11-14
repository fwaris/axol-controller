namespace Axol.Client

open System
open System.Diagnostics

/// Session-bound remote delivery tolerance; independent of robot-local guards.
type RemoteLinkTimeout = private RemoteLinkTimeout of int

module RemoteLinkTimeout =
    let defaults = RemoteLinkTimeout 500

    let milliseconds (RemoteLinkTimeout value) : int = value

    let seconds (value: RemoteLinkTimeout) : float = float (milliseconds value) / 1000.

    let create (value: int) : Result<RemoteLinkTimeout, string> =
        if value >= 100 && value <= 2000 then
            Ok(RemoteLinkTimeout value)
        else
            Error "Remote link timeout must be between 100 and 2,000 ms."

    let require (value: int) : RemoteLinkTimeout =
        match create value with
        | Ok timeout -> timeout
        | Error reason -> invalidArg (nameof value) reason

    let outstandingCapacity (value: RemoteLinkTimeout) : int =
        max 32 ((milliseconds value + 19) / 20 + 7)

    let acknowledgementTimeout (value: RemoteLinkTimeout) : TimeSpan =
        TimeSpan.FromMilliseconds(float (max 750 (milliseconds value + 250)))

type RobotConnectionMode =
    | RealRobot
    | SimulatedRobot

    member this.IsSimulation = this = SimulatedRobot

[<RequireQualifiedAccess>]
type DriveKey =
    | Forward
    | Backward
    | Left
    | Right
    | Counterclockwise
    | Clockwise
    | Deadman

type JellyMotion =
    { Forward: float
      Left: float
      Counterclockwise: float }

module JellyMotion =
    let zero =
        { Forward = 0.0
          Left = 0.0
          Counterclockwise = 0.0 }

    let isZero motion = motion = zero

type InputSnapshot =
    { Keys: Set<DriveKey>
      CanDrive: bool
      CapturedAt: int64 }

module InputSnapshot =
    let empty =
        { Keys = Set.empty
          CanDrive = false
          CapturedAt = 0L }

    let isFresh now snapshot =
        snapshot.CapturedAt > 0L
        && now >= snapshot.CapturedAt
        && Stopwatch.GetElapsedTime(snapshot.CapturedAt, now)
           <= TimeSpan.FromMilliseconds 100.0

    let isNeutral snapshot = Set.isEmpty snapshot.Keys

    let motion snapshot =
        if not snapshot.CanDrive || not (Set.contains DriveKey.Deadman snapshot.Keys) then
            JellyMotion.zero
        else
            let axis positive negative =
                (if Set.contains positive snapshot.Keys then 1.0 else 0.0)
                - (if Set.contains negative snapshot.Keys then 1.0 else 0.0)

            let forward = axis DriveKey.Forward DriveKey.Backward
            let left = axis DriveKey.Left DriveKey.Right
            let magnitude = max 1.0 (sqrt (forward * forward + left * left))

            { Forward = 0.2 * forward / magnitude
              Left = 0.2 * left / magnitude
              Counterclockwise = 0.2 * axis DriveKey.Counterclockwise DriveKey.Clockwise }

type LiftAttempt = { Token: Guid; Summary: string }

type CenterLiftStatus =
    { MaximumHoldSeconds: float
      Percent: float option
      Issue: string option
      Moving: bool
      Commanded: bool
      Neutral: bool
      Token: Guid option
      IdleEnd: Guid option
      LastRaise: Guid option
      LastAttempt: LiftAttempt option
      Frame: int64 }

type RobotStatus =
    { Generation: Guid
      Epoch: int64
      Armed: bool
      Enabled: bool
      Requested: JellyMotion
      Lift: CenterLiftStatus option
      Parked: bool
      Fault: string option
      Simulation: bool
      Reason: string }

[<RequireQualifiedAccess>]
type ConnectionState =
    | Offline
    | Connecting
    | Connected

type RuntimeSnapshot =
    { Connection: ConnectionState
      Robot: RobotStatus option
      Error: string option }

module RuntimeSnapshot =
    let offline =
        { Connection = ConnectionState.Offline
          Robot = None
          Error = None }

type NavigationDirection =
    | ForwardStep
    | TurnLeftStep
    | TurnRightStep

type NavigationStep =
    { ProposalId: Guid
      BaseGeneration: Guid
      BaseEpoch: int64
      ArmGeneration: Guid
      PoseId: Guid
      CameraSource: Guid
      CameraSequence: int64
      ObservedAt: int64
      Direction: NavigationDirection }

type PositioningBinding =
    { CarryPolicy: Axol.Motion.CarryPolicy
      PlanId: Guid
      Token: Guid
      ArmGeneration: Guid
      ArmEpoch: int64
      ModelId: string
      PoseDigest: string }

type HeldPoseBinding =
    { Token: Guid
      ArmGeneration: Guid
      ArmEpoch: int64
      ModelId: string
      PoseDigest: string }

[<RequireQualifiedAccess>]
type ControlCommand =
    | Arm
    | Stop
    | Sample of InputSnapshot
    | LiftPrepare of HeldPoseBinding
    | LiftSample of HeldPoseBinding * InputSnapshot
    | OperatorPrepare of HeldPoseBinding
    | OperatorArm of HeldPoseBinding
    | OperatorSample of HeldPoseBinding * InputSnapshot
    | PositioningPrepare of PositioningBinding
    | PositioningArm of PositioningBinding
    | PositioningSample of PositioningBinding * InputSnapshot
    | NavigationStart of NavigationStep * InputSnapshot
    | NavigationPulse of Guid * InputSnapshot
    | NavigationFinish of Guid
    | NavigationPrepare of armGeneration: Guid * poseId: Guid
    | Status
