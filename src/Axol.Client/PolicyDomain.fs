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

type PolicyBackend = { Name: string; Url: string }

type PolicyBackendDraft =
    { Original: string option
      Entry: PolicyBackend }

type PolicyBackendAction =
    | SelectBackend of string
    | BeginBackendEdit of existing: bool
    | ChangeBackendName of string
    | ChangeBackendUrl of string
    | SaveBackend
    | RemoveBackend
    | CancelBackendEdit

type PolicyTrial =
    { Stage: PolicyStage
      Task: string
      Endpoint: string
      Backends: PolicyBackend list
      BackendDraft: PolicyBackendDraft option
      BackendError: string option
      TableHeight: string
      TableFootprint: string
      Repeat: bool
      SceneClear: bool
      Message: string }

module PolicyEndpoint =
    [<Literal>]
    let defaultUrl = "http://127.0.0.1:8009"

    [<Literal>]
    let blazeUrl = "http://127.0.0.1:18111"

    [<Literal>]
    let servedModel = "axol-local-v1-iter_000001000"

    /// Migrate only the retired built-in gateway; preserve custom endpoints.
    let migrate (value: string) : string =
        let parsed =
            match Uri.TryCreate(value, UriKind.Absolute) with
            | true, uri -> Option.ofObj uri
            | _ -> None

        match parsed with
        | Some uri when
            uri.IsLoopback
            && uri.Scheme = "http"
            && uri.Port = 8011
            && uri.AbsolutePath = "/"
            && uri.Query = ""
            && uri.Fragment = ""
            && uri.UserInfo = ""
            ->
            let target = UriBuilder(uri)
            target.Port <- 8009
            target.Uri.AbsoluteUri.TrimEnd('/')
        | _ when String.IsNullOrWhiteSpace value -> defaultUrl
        | _ -> value

    let defaults =
        [ { Name = "vLLM"; Url = defaultUrl }; { Name = "Blaze"; Url = blazeUrl } ]

    let normalize (url: string) =
        let _, parsed = Uri.TryCreate(url, UriKind.Absolute)

        match Option.ofObj parsed with
        | Some uri when
            uri.IsLoopback
            && uri.Scheme = "http"
            && uri.UserInfo = ""
            && uri.AbsolutePath = "/"
            && uri.Query = ""
            && uri.Fragment = ""
            ->
            Ok(uri.AbsoluteUri.TrimEnd('/'))
        | _ -> Error "Enter a loopback HTTP base URL, such as http://127.0.0.1:8009."

    let validate entries original entry =
        let others = entries |> List.filter (fun item -> Some item.Url <> original)
        let name = entry.Name.Trim()

        match normalize (entry.Url.Trim()) with
        | Error why -> Error why
        | Ok _ when name = "" -> Error "Enter a backend name."
        | Ok url when
            others
            |> List.exists (fun item ->
                String.Equals(item.Name, name, StringComparison.OrdinalIgnoreCase)
                || item.Url = url)
            ->
            Error "A backend already uses that name or URL."
        | Ok url -> Ok { Name = name; Url = url }

module PolicyTrial =
    /// Operator-selected starting estimate: 30 inches above the modeled floor.
    [<Literal>]
    let defaultTableHeight = "0.762"

    let tableHeightOrDefault (height: string) : string =
        if String.IsNullOrWhiteSpace height then
            defaultTableHeight
        else
            height

    let empty =
        { Stage = PolicyDisconnected
          Task =
            "Use the left gripper to pick up the single empty paper cup, lift it 2 cm, and place it upright on the marked target 10 cm away. Keep the right arm parked."
          Backends = PolicyEndpoint.defaults
          BackendDraft = None
          BackendError = None
          Endpoint = PolicyEndpoint.defaultUrl
          TableHeight = defaultTableHeight
          TableFootprint = ""
          Repeat = true
          SceneClear = false
          Message = "Initialize policy hold explicitly; cold grippers may open during calibration." }

    let minimumTipHeight (value: PolicyTrial) : Result<float, string> =
        match
            Double.TryParse(
                value.TableHeight,
                Globalization.NumberStyles.Float,
                Globalization.CultureInfo.InvariantCulture
            )
        with
        | true, height when Double.IsFinite height && height > -1. && height < 2. -> Ok height
        | _ -> Error "Enter a finite tabletop estimate between -1 and 2 m in Setup."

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

        let location = "Setup → Advanced → Table model"

        match parse value.TableHeight with
        | None ->
            Error(
                "Enter tabletop height in "
                + location
                + ". The 30-inch starting estimate is 0.762 m."
            )
        | Some height when height <= -1. || height >= 2. ->
            Error("Tabletop height must be between −1 and 2 metres. Edit it in " + location + ".")
        | Some height ->
            let acceptedHeight =
                height.ToString("0.###", Globalization.CultureInfo.InvariantCulture)

            if String.IsNullOrWhiteSpace value.TableFootprint then
                Error(
                    "Table height is set ("
                    + acceptedHeight
                    + " m). Enter the table footprint—near, far, right, left—in "
                    + location
                    + "."
                )
            else
                match footprint with
                | [| Some near; Some far; Some right; Some left |] when near < -0.5 || near >= far || far > 2. ->
                    Error(
                        "Table footprint: near/far edges must satisfy −0.5 ≤ near < far ≤ 2 metres. Edit them in "
                        + location
                        + "."
                    )
                | [| Some near; Some far; Some right; Some left |] when right < -2. || right >= left || left > 2. ->
                    Error(
                        "Table footprint: right/left edges must satisfy −2 ≤ right < left ≤ 2 metres. Edit them in "
                        + location
                        + "."
                    )
                | [| Some near; Some far; Some right; Some left |] ->
                    Ok
                        { Height = height
                          Near = near
                          Far = far
                          Right = right
                          Left = left }
                | _ ->
                    Error(
                        "Table footprint needs four finite numbers: near, far, right, left (metres). Enter them in "
                        + location
                        + "."
                    )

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
