namespace Axol.Client

open System
open System.Text.Json

type PreparationKind =
    | RaiseToCarry
    | UnfoldToReady

type PreparationBounds =
    { Forward: float
      Rear: float
      Left: float
      Right: float
      Width: float }

type PreparationLimits =
    { Forward: float
      Side: float
      Rear: float }

type PreparationPlan =
    { Id: Guid
      RequestId: Guid
      Epoch: int64
      ModelId: string
      Digest: string
      Kind: PreparationKind
      Duration: float
      Stages: float list
      Start: ArmPose
      Target: ArmPose
      Links: float list list list
      Workspace: PolicyWorkspace option
      Bounds: PreparationBounds
      Limits: PreparationLimits }

type PreparationStage =
    | PreparationIdle
    | CheckingPreparation
    | PreparationUnsupported
    | PlanningPreparation of PreparationKind
    | ReviewingPreparation
    | ExecutingPreparation of PreparationKind
    | CarryReady
    | EnteringPositioning
    | PositioningHold of PositioningBinding
    | ParkingPositioning of PositioningBinding
    | ConfirmPreparationGeometry of Guid * int64
    | PreparationComplete
    | PreparationInterrupted

type PreparationState =
    { Stage: PreparationStage
      Supported: bool option
      Plan: PreparationPlan option
      RequestId: Guid option
      Generation: Guid option
      HasCarry: bool
      EnvelopeClear: bool
      GeometryConfirmed: bool
      GeometryId: Guid option
      ConfirmedTable: PolicyWorkspace option
      ParkedFrame: (Guid * int64) option
      ChangedAt: int64
      Failure: string option
      Notice: string }

type PreparationMessage =
    | CheckPreparationSupport
    | PlanCompactRaise
    | ConfirmPreparationEnvelope of Guid * bool
    | StartPreparationPlan
    | EnterPositioningHold
    | PreparePositioningWheels
    | ArmPositioningWheels
    | StopAndParkPositioning
    | PositioningParked of Result<RobotStatus, string>
    | ConfirmParkedGeometry of bool
    | PlanTrainingUnfold
    | CancelPreparation
    | PreparationTransportFinished of Result<unit, string>

type PreparationFeedback =
    { Supported: bool
      Stage: string
      HasCarry: bool
      Binding: PositioningBinding option
      GeometryId: Guid option
      Plan: PreparationPlan option
      Notice: string }

module Preparation =
    let empty =
        { Stage = PreparationIdle
          Supported = None
          Plan = None
          RequestId = None
          Generation = None
          HasCarry = false
          EnvelopeClear = false
          GeometryConfirmed = false
          GeometryId = None
          ConfirmedTable = None
          ParkedFrame = None
          ChangedAt = 0L
          Failure = None
          Notice = "Raise compactly away from the table, position the base, park, then unfold." }

    let blocksTasks (state: PreparationState) =
        state.Stage <> PreparationIdle && state.Stage <> PreparationComplete

    let binding (state: PreparationState) =
        match state.Stage with
        | PositioningHold value
        | ParkingPositioning value -> Some value
        | _ -> None

    let decode (raw: string) : Result<PreparationFeedback, string> =
        try
            use doc = JsonDocument.Parse raw
            let root = doc.RootElement

            let text name (item: JsonElement) =
                item.GetProperty(name: string).GetString()
                |> Option.ofObj
                |> Option.defaultValue ""

            let number name (item: JsonElement) =
                let value = item.GetProperty(name: string).GetDouble()

                if not (Double.IsFinite value) then
                    invalidArg name "Non-finite preparation value"

                value

            let option name parse =
                match root.TryGetProperty(name: string) with
                | true, value when value.ValueKind <> JsonValueKind.Null -> Some(parse value)
                | _ -> None

            let hash name item =
                let value = text name item

                if value.Length <> 64 || (value |> Seq.exists (fun c -> not (Uri.IsHexDigit c))) then
                    invalidArg name "Invalid preparation digest"

                value

            let binding item =
                { PlanId = Guid.Parse(text "plan_id" item)
                  Token = Guid.Parse(text "token" item)
                  ArmGeneration = Guid.Parse(text "arm_generation" item)
                  ArmEpoch = item.GetProperty("arm_epoch").GetInt64()
                  ModelId = hash "model_id" item
                  PoseDigest = hash "pose_digest" item }

            let plan (item: JsonElement) =
                let coordinate (value: JsonElement) =
                    let n = value.GetDouble()

                    if not (Double.IsFinite n) || abs n > 3. then
                        invalidArg "links" "Invalid preparation geometry"

                    n

                let point (value: JsonElement) =
                    value.EnumerateArray() |> Seq.map coordinate |> Seq.toList

                let frame (value: JsonElement) =
                    value.EnumerateArray() |> Seq.map point |> Seq.toList

                let links =
                    item.GetProperty("links").EnumerateArray() |> Seq.map frame |> Seq.toList

                let duration = number "duration" item

                let stages =
                    item.GetProperty("stages").EnumerateArray()
                    |> Seq.map _.GetDouble()
                    |> Seq.toList

                if
                    duration <= 0.
                    || duration > 600.
                    || links.Length <> 33
                    || (links
                        |> List.exists (fun frame ->
                            frame.Length <> 18 || (frame |> List.exists (fun p -> p.Length <> 3))))
                    || stages.IsEmpty
                    || (stages
                        |> List.exists (fun t -> not (Double.IsFinite t) || t <= 0. || t > duration))
                    || stages <> List.sort stages
                    || abs (List.last stages - duration) > 0.02
                then
                    invalidArg "plan" "Invalid bounded preparation route"

                let pose name =
                    item.GetProperty(name: string).EnumerateArray()
                    |> Seq.map _.GetDouble()
                    |> ArmPose.ofValues

                let bounds = item.GetProperty("bounds")
                let limits = item.GetProperty("limits")

                let result =
                    { Id = Guid.Parse(text "id" item)
                      RequestId = Guid.Parse(text "request_id" item)
                      Epoch = item.GetProperty("epoch").GetInt64()
                      ModelId = hash "model_id" item
                      Digest = hash "digest" item
                      Kind =
                        (match text "profile" item with
                         | "preparation_raise" -> RaiseToCarry
                         | "preparation_unfold" -> UnfoldToReady
                         | _ -> invalidArg "profile" "Unknown preparation profile")
                      Duration = duration
                      Stages = stages
                      Start = pose "start"
                      Target = pose "target"
                      Links = links
                      Workspace =
                        match item.TryGetProperty "workspace" with
                        | true, table when table.ValueKind <> JsonValueKind.Null ->
                            Some
                                { Height = number "height" table
                                  Near = number "near" table
                                  Far = number "far" table
                                  Left = number "left" table
                                  Right = number "right" table }
                        | _ -> None
                      Bounds =
                        { Forward = number "forward" bounds
                          Rear = number "rear" bounds
                          Left = number "left" bounds
                          Right = number "right" bounds
                          Width = number "width" bounds }
                      Limits =
                        { Forward = number "forward" limits
                          Side = number "side" limits
                          Rear = number "rear" limits } }

                if
                    not (ArmPose.valid result.Start && ArmPose.valid result.Target)
                    || result.Bounds.Forward > result.Limits.Forward + 0.000001
                    || result.Bounds.Left > result.Limits.Side + 0.000001
                    || result.Bounds.Right > result.Limits.Side + 0.000001
                    || result.Bounds.Rear > result.Limits.Rear + 0.000001
                    || result.Limits.Side > 0.980001
                    || result.Limits.Rear > 0.880001
                then
                    invalidArg "plan" "Preparation envelope exceeds confirmed corridor"

                result

            if text "kind" root <> "task_preparation" then
                invalidArg "kind" "Not preparation feedback"

            Ok
                { Supported = root.GetProperty("supported").GetBoolean()
                  Stage = text "stage" root
                  HasCarry =
                    (match root.TryGetProperty "carry_available" with
                     | true, x -> x.GetBoolean()
                     | _ -> false)
                  GeometryId =
                    option "geometry_id" (fun value ->
                        Guid.Parse(value.GetString() |> Option.ofObj |> Option.defaultValue ""))
                  Binding = option "binding" binding
                  Plan = option "plan" plan
                  Notice = text "message" root }
        with error ->
            Error("Invalid preparation response: " + error.Message)
