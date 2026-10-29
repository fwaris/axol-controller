namespace Axol.Client

open System
open System.Text.Json

type PolicyWorkspace =
    { Height: float
      Near: float
      Far: float
      Right: float
      Left: float }

type PolicyArmCommand =
    | InitializePolicy
    | ObservePolicy of camerasJson: string
    | ReviewPolicy of
        observationId: Guid *
        task: string *
        state: float list *
        actions: float list list *
        workspace: PolicyWorkspace
    | ConfirmPolicyPreview of planId: Guid * digest: string
    | ExecutePolicySegment of planId: Guid * digest: string

type PolicyPlan =
    { Id: Guid
      Digest: string
      ModelId: string
      Epoch: int64
      Json: string }

type PolicyStage =
    | PolicyDisconnected
    | PolicyInitializing
    | PolicyIdle
    | PolicyCapturing of requestId: Guid
    | PolicyAwaitingState of camerasJson: string
    | PolicyPredicting of observationId: Guid * observationJson: string * task: string
    | PolicyValidating
    | PolicyPreviewing of PolicyPlan
    | PolicyReviewed of PolicyPlan
    | PolicyExecuting of planId: Guid
    | PolicyFailed of string

type PolicyTrial =
    { Stage: PolicyStage
      Task: string
      Endpoint: string
      TableHeight: string
      TableFootprint: string
      Repeat: bool
      SceneClear: bool
      Message: string }

module PolicyTrial =
    let empty =
        { Stage = PolicyDisconnected
          Task =
            "Use the left gripper to pick up the single empty paper cup, lift it 2 cm, and place it upright on the marked target 10 cm away. Keep the right arm parked."
          Endpoint = "http://127.0.0.1:8011"
          TableHeight = ""
          TableFootprint = ""
          Repeat = true
          SceneClear = false
          Message = "Initialize policy hold explicitly; cold grippers may open during calibration." }

    let workspace (value: PolicyTrial) =
        let parse (text: string) =
            match
                Double.TryParse(text, Globalization.NumberStyles.Float, Globalization.CultureInfo.InvariantCulture)
            with
            | true, number when Double.IsFinite number -> Some number
            | _ -> None

        let footprint =
            value.TableFootprint.Split([| ' '; ','; ';' |], StringSplitOptions.RemoveEmptyEntries)
            |> Array.map parse

        match parse value.TableHeight, footprint with
        | Some h, [| Some n; Some f; Some r; Some l |] when
            h > -1.
            && h < 2.
            && n >= -0.5
            && n < f
            && f <= 2.
            && r >= -2.
            && r < l
            && l <= 2.
            ->
            Ok
                { Height = h
                  Near = n
                  Far = f
                  Right = r
                  Left = l }
        | _ -> Error "Enter measured tabletop z and footprint: near far right left, in robot-root metres."

    let plan (value: JsonElement) =
        let id =
            Guid.Parse(value.GetProperty("id").GetString() |> Option.ofObj |> Option.defaultValue "")

        let digest =
            value.GetProperty("digest").GetString()
            |> Option.ofObj
            |> Option.defaultValue ""

        let modelId =
            value.GetProperty("model_id").GetString()
            |> Option.ofObj
            |> Option.defaultValue ""

        if digest.Length <> 64 || modelId.Length <> 64 then
            invalidArg "value" "Invalid policy plan identity."

        { Id = id
          Digest = digest
          ModelId = modelId
          Epoch = value.GetProperty("epoch").GetInt64()
          Json = value.GetRawText() }
