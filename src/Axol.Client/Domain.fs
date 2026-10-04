namespace Axol.Client

open System
open System.Diagnostics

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

type RobotStatus =
    { Generation: Guid
      Epoch: int64
      Armed: bool
      Enabled: bool
      Requested: JellyMotion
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

[<RequireQualifiedAccess>]
type ControlCommand =
    | Arm
    | Stop
    | Sample of InputSnapshot
    | Status
