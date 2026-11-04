namespace Axol.Client

open System

type StreamClockObservation =
    { RobotSeconds: float
      LocalSentSeconds: float }

/// A response received after a local send gives an upper bound on robot time.
/// Renew short-lived bounds instead of extrapolating one handshake forever.
module StreamClock =
    let observe (now: float) (sent: float) (robot: float) (previous: StreamClockObservation list) =
        if
            not (Double.IsFinite now && Double.IsFinite sent && Double.IsFinite robot)
            || robot <= 0.
            || sent > now
        then
            invalidArg "robot" "Invalid video clock observation"

        { RobotSeconds = robot
          LocalSentSeconds = sent }
        :: previous
        |> List.filter (fun sample -> now - sample.LocalSentSeconds >= 0. && now - sample.LocalSentSeconds <= 5.)
        |> List.truncate 32

    let ageUpper
        (now: float)
        (sentByRobot: float)
        (captured: float)
        (observations: StreamClockObservation list)
        : float option =
        if
            not (Double.IsFinite now && Double.IsFinite sentByRobot && Double.IsFinite captured)
            || captured <= 0.
            || captured > sentByRobot
        then
            invalidArg "captured" "Invalid video capture timestamp"

        observations
        |> List.filter (fun sample -> now - sample.LocalSentSeconds >= 0. && now - sample.LocalSentSeconds <= 5.)
        |> List.map (fun sample -> sample.RobotSeconds + now - sample.LocalSentSeconds)
        |> List.filter (fun upper -> upper >= sentByRobot)
        |> function
            | [] -> None
            | upper -> Some(List.min upper - captured)
