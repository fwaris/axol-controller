namespace Axol.Client

open System
open System.IO
open System.Net.Http
open System.Net.Http.Headers
open System.Text.Json
open System.Threading
open System.Threading.Tasks
open Axol.Motion

/// Direct vLLM-Omni inference transport. It has no robot execution interface.
module PolicyVllm =
    let private address (endpoint: string) =
        PolicyEndpoint.normalize endpoint |> Result.defaultWith (invalidArg "endpoint")

    let private errorDetail (raw: string) =
        let detail =
            try
                use doc = JsonDocument.Parse raw

                match doc.RootElement.TryGetProperty "error" with
                | true, value when value.ValueKind = JsonValueKind.String ->
                    value.GetString() |> Option.ofObj |> Option.defaultValue "Inference failed"
                | true, value when value.ValueKind <> JsonValueKind.Null -> value.GetRawText()
                | _ -> raw
            with _ ->
                raw

        detail.Substring(0, min detail.Length 800)

    let private json (response: HttpResponseMessage) (token: CancellationToken) =
        task {
            use! stream = response.Content.ReadAsStreamAsync token
            use output = new MemoryStream()
            let buffer = Array.zeroCreate<byte> 8192
            let mutable reading = true

            while reading do
                let! count = stream.ReadAsync(buffer.AsMemory(), token)

                if output.Length + int64 count > 262144L then
                    failwith "vLLM response exceeded bounds"

                if count = 0 then
                    reading <- false
                else
                    output.Write(buffer, 0, count)

            if not response.IsSuccessStatusCode then
                let raw = Text.Encoding.UTF8.GetString(output.ToArray())
                failwith ("vLLM refused request: " + errorDetail raw)

            use doc = JsonDocument.Parse(output.ToArray())
            return doc.RootElement.Clone()
        }

    let private get (http: HttpClient) url token =
        task {
            use! response = http.GetAsync((url: string), HttpCompletionOption.ResponseHeadersRead, token)
            return! json response token
        }

    let private identityFor expected (http: HttpClient) root token =
        task {
            let! models = get http (root + "/v1/models") token

            if
                not (
                    models.GetProperty("data").EnumerateArray()
                    |> Seq.exists (fun model -> model.GetProperty("id").GetString() = expected)
                )
            then
                failwith (
                    "Expected fine-tuned vLLM model "
                    + expected
                    + ". Start the matching motion-model container."
                )
        }

    let previewContract (http: HttpClient) endpoint token =
        task {
            use! response =
                http.GetAsync(address endpoint + "/v1/axol/contract", HttpCompletionOption.ResponseHeadersRead, token)

            if response.StatusCode = System.Net.HttpStatusCode.NotFound then
                return None
            else
                let! result = json response token
                return Some(PolicyContract.parse result)
        }

    let private requireSelected expected served =
        if not (String.Equals(expected, served, StringComparison.Ordinal)) then
            invalidOp
                $"Motion prediction requires {expected}. The endpoint offered {served}. Start the matching fine-tuned model."

    let internal readinessFor expected (http: HttpClient) endpoint token =
        task {
            try
                let root = address endpoint
                use! health = http.GetAsync(root + "/health", (token: CancellationToken))
                health.EnsureSuccessStatusCode() |> ignore
                let! contract = previewContract http endpoint token

                match contract with
                | Some contract ->
                    requireSelected expected contract.ServedModel
                    do! identityFor contract.ServedModel http root token

                    let name =
                        if contract.Representation = AnchoredToolActions then
                            "Cartesian"
                        else
                            "Experimental joint"

                    return
                        if contract.Execution = ContinuousChunks then
                            ServiceCartesianContinuous
                        elif contract.Execution = SingleChunk then
                            ServiceSingleChunk
                        else
                            ServicePreviewOnly(
                                name
                                + " model · Preview only. Task execution is not yet integrated. Use Preview and Play / replay; Start is unavailable."
                            )
                | None ->
                    requireSelected expected PolicyEndpoint.servedModel
                    do! identityFor PolicyEndpoint.servedModel http root token
                    return ServiceReady
            with error ->
                return ServiceUnavailable error.Message
        }

    let readinessWithClient http endpoint token =
        readinessFor (BackendSettings.load ()).MotionModelId http endpoint token

    let probeWithClient http endpoint token =
        task {
            let! readiness = readinessWithClient http endpoint token

            return
                match readiness with
                | ServiceReady
                | ServiceCartesianContinuous
                | ServiceSingleChunk -> Ok()
                | ServicePreviewOnly reason
                | ServiceUnavailable reason -> Error reason
                | _ -> Error "Motion model check did not complete"
        }

    let readiness endpoint token =
        task {
            use handler = new HttpClientHandler(AllowAutoRedirect = false, UseProxy = false)
            use http = new HttpClient(handler)
            return! readinessWithClient http endpoint token
        }

    let private text name (value: JsonElement) =
        value.GetProperty(name: string).GetString()
        |> Option.ofObj
        |> Option.defaultWith (fun () -> failwith "Null vLLM field")

    let private actions width (job: JsonElement) =
        let action = job.GetProperty("action")

        let rec flatten (value: JsonElement) =
            if value.ValueKind = JsonValueKind.Array then
                value.EnumerateArray() |> Seq.collect flatten
            else
                Seq.singleton (value.GetDouble())

        let data =
            if action.ValueKind = JsonValueKind.Object then
                let shape =
                    action.GetProperty("shape").EnumerateArray()
                    |> Seq.map _.GetInt32()
                    |> Seq.toList

                if shape <> [ 32; width ] && shape <> [ 1; 32; width ] then
                    failwith $"Expected 32 × {width} vLLM actions"

                action.GetProperty("data")
            else
                if
                    action.GetArrayLength() <> 32
                    || (action.EnumerateArray()
                        |> Seq.exists (fun row -> row.ValueKind <> JsonValueKind.Array || row.GetArrayLength() <> width))
                then
                    failwith "Expected 32 × 16 native vLLM actions"

                action

        let values = flatten data |> Seq.toList

        if values.Length <> 32 * width || not (List.forall Double.IsFinite values) then
            failwith $"Expected 32 × {width} finite actions"

        values |> List.chunkBySize width

    let rec private poll model width http root id token job =
        task {
            if text "id" job <> id || text "model" job <> model then
                failwith "vLLM job/model identity changed"

            match text "status" job with
            | "completed" -> return actions width job
            | "failed"
            | "cancelled" -> return failwith ("vLLM inference " + text "status" job)
            | "queued"
            | "in_progress"
            | "running"
            | "pending" ->
                do! Task.Delay(50, token)
                let! next = get http (root + "/v1/videos/" + id) token
                return! poll model width http root id token next
            | _ -> return failwith "Unknown vLLM job status"
        }

    let private predictCore
        (settings: BackendSettings)
        useBackend
        (contract: ServedPolicyContract option)
        (observation: JsonElement option)
        (http: HttpClient)
        endpoint
        (state: float list)
        (prepared: PolicyImages.Prepared)
        token
        =
        task {
            let root = address endpoint
            let width = contract |> Option.map _.Channels |> Option.defaultValue 16

            let model =
                contract
                |> Option.map _.ServedModel
                |> Option.defaultValue PolicyEndpoint.servedModel

            requireSelected settings.MotionModelId model

            if state.Length <> width || not (List.forall Double.IsFinite state) then
                invalidArg "state" $"{width} finite measured channels required"





            let extra =
                JsonSerializer.Serialize
                    {| axol_state = state
                       domain_id = 33
                       raw_action_dim = width
                       action_chunk_size = 32
                       action_mode = "policy"
                       image_size = [| 192.; 320.; 192.; 307. |]
                       action_start_frame_offset = 0
                       use_system_prompt = false
                       use_resolution_template = false
                       use_duration_template = false
                       guardrails = false
                       num_inference_steps = settings.InferenceSteps
                       guidance_scale = settings.GuidanceScale
                       flow_shift = settings.FlowShift
                       seed = settings.Seed |}

            let extra, prompt =
                match contract, observation with
                | Some contract, Some observation ->
                    let id, seen = PolicyContract.binding contract observation

                    let extra =
                        System.Text.Json.Nodes.JsonNode.Parse extra |> Option.ofObj |> Option.get

                    extra["axol_contract_id"] <- System.Text.Json.Nodes.JsonValue.Create contract.Id
                    extra["axol_geometry_id"] <- System.Text.Json.Nodes.JsonValue.Create contract.GeometryId
                    extra["axol_observation_id"] <- System.Text.Json.Nodes.JsonValue.Create id
                    extra["axol_capture_time_s"] <- System.Text.Json.Nodes.JsonValue.Create seen

                    PolicyContract.successorReference contract observation state
                    |> Option.iter (fun reference -> extra["axol_rtc"] <- reference)

                    let prompt =
                        if contract.Representation = AnchoredToolActions then
                            prepared.Prompt.Replace(
                                "Actions: left seven absolute joints and gripper, then right seven joints and gripper.",
                                "Actions: left tool position, orientation and gripper, then right tool position, orientation and gripper; poses relative to each observed tool frame."
                            )
                        else
                            prepared.Prompt

                    extra.ToJsonString(), prompt
                | None, None -> extra, prepared.Prompt
                | _ -> invalidOp "Versioned inference requires its measured observation"

            match observation with
            | Some observed when
                (fst (observed.TryGetProperty "committed_reference"))
                || (MotionJson.optional "execution_strategy" observed
                    |> Option.exists (fun s -> s.GetString() = "observe_move_hold_v1"))
                ->
                let cycle = observed.GetProperty("id").GetGuid()

                do!
                    System.Threading.Tasks.Task.Run(fun () ->
                        use parameters = JsonDocument.Parse extra

                        CycleRecording.json
                            cycle
                            "serving-input.json"
                            {| model = model
                               prompt = prompt
                               extra_params = parameters.RootElement
                               contract = contract |> Option.map _.Json |})
            | _ -> ()

            if useBackend then
                return!
                    RustPolicy.predict
                        settings
                        root
                        model
                        (contract |> Option.map _.Json)
                        extra
                        prompt
                        prepared.Png
                        token
            else
                do! identityFor model http root token
                use content = new MultipartFormDataContent()

                for name, value in
                    [ "model", model
                      "prompt", prompt
                      "num_frames", "33"
                      "fps", "15"
                      "size", "320x192"
                      "num_inference_steps", string settings.InferenceSteps
                      "guidance_scale", settings.GuidanceScale.ToString("R", Globalization.CultureInfo.InvariantCulture)
                      "flow_shift", settings.FlowShift.ToString("R", Globalization.CultureInfo.InvariantCulture)
                      "seed", string settings.Seed
                      "extra_params", extra ] do
                    content.Add(new StringContent(value), name)

                use picture = new ByteArrayContent(prepared.Png.ToArray())
                picture.Headers.ContentType <- MediaTypeHeaderValue("image/png")
                content.Add(picture, "input_reference", "observation.png")

                use request =
                    new HttpRequestMessage(HttpMethod.Post, root + "/v1/videos", Content = content)

                use! response = http.SendAsync(request, HttpCompletionOption.ResponseHeadersRead, token)
                let! initial = json response token
                let id = text "id" initial

                if
                    id.Length < 1
                    || id.Length > 200
                    || (id
                        |> Seq.exists (fun c -> not (Char.IsAsciiLetterOrDigit c || c = '_' || c = '-' || c = '.')))
                    || id = "."
                    || id = ".."
                then
                    failwith "Invalid vLLM job identity"

                return! poll model width http root id token initial
        }

    let internal predictWithSettings settings http endpoint state prepared token =
        predictCore settings false None None http endpoint state prepared token

    let predictWithClient http endpoint state prepared token =
        predictWithSettings (BackendSettings.load ()) http endpoint state prepared token

    let private predictVersioned
        (settings: BackendSettings)
        useBackend
        execute
        (http: HttpClient)
        endpoint
        (observation: JsonElement)
        (state: float list)
        prepared
        token
        =
        task {
            let! contract = previewContract http endpoint token

            match contract with
            | None ->
                let! rows = predictCore settings useBackend None None http endpoint state prepared token

                return
                    { InputState = state
                      Actions = rows
                      Cartesian = None }
            | Some contract ->
                let id, seen = PolicyContract.binding contract observation

                if execute then
                    if contract.Execution = PreviewOnly then
                        invalidOp "This policy supports Preview only"

                    let matches name expected =
                        match observation.TryGetProperty(name: string) with
                        | true, value -> value.GetRawText() = expected
                        | _ -> false

                    if
                        not (
                            matches "cartesian_execution_version" "1"
                            && matches "desktop_plan_version" "1"
                            && (matches "execution_intent" "\"one_chunk\""
                                || (contract.Execution = ContinuousChunks
                                    && matches "execution_intent" "\"continuous\""
                                    && (matches "execution_strategy" "\"observe_move_hold_v1\""
                                        || (matches "continuity_version" "1"
                                            && matches "cartesian_continuity_version" "1"))))
                        )
                    then
                        invalidOp "Cartesian task mode requires matching model and robot adapter support"

                if contract.Representation = AnchoredToolActions && not execute then
                    match observation.TryGetProperty "cartesian_preview_version" with
                    | true, version when version.GetInt32() = 1 -> ()
                    | _ -> invalidOp "Reconnect the matching adapter for read-only Cartesian Preview"

                let input =
                    if contract.Representation = AnchoredToolActions then
                        PolicyContract.toolState contract.GeometryId state
                    else
                        state

                let! rows =
                    predictCore
                        settings
                        useBackend
                        (Some contract)
                        (Some observation)
                        http
                        endpoint
                        input
                        prepared
                        token

                let binding =
                    if contract.Representation = AnchoredToolActions then
                        Some(
                            JsonSerializer.SerializeToElement
                                {| version = 1
                                   contract_id = contract.Id
                                   representation = "axol_cartesian_tools_v1"
                                   geometry_id = MotionJson.text (observation.GetProperty "model_id")
                                   training_geometry_id = contract.GeometryId
                                   observation_id = id
                                   capture_time_s = seen
                                   anchor = input
                                   actions = rows |}
                        )
                    else
                        None

                return
                    { InputState = input
                      Actions = rows
                      Cartesian = binding }
        }

    let predictPreview http endpoint observation state prepared token =
        predictVersioned (BackendSettings.load ()) false false http endpoint observation state prepared token

    let predictTask http endpoint observation state prepared token =
        predictVersioned (BackendSettings.load ()) false true http endpoint observation state prepared token

    let predictDesktop settings execute http endpoint observation state prepared token =
        predictVersioned settings (OperatingSystem.IsWindows()) execute http endpoint observation state prepared token
