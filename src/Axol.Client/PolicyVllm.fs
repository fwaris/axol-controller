namespace Axol.Client

open System
open System.IO
open System.Net.Http
open System.Net.Http.Headers
open System.Text.Json
open System.Threading
open System.Threading.Tasks

/// Direct vLLM-Omni inference transport. It has no robot execution interface.
module PolicyVllm =
    let private address (endpoint: string) =
        let uri = Uri(PolicyEndpoint.migrate endpoint)

        if
            not uri.IsLoopback
            || uri.Scheme <> "http"
            || uri.UserInfo <> ""
            || uri.Query <> ""
            || uri.Fragment <> ""
            || uri.AbsolutePath <> "/"
        then
            invalidArg "endpoint" "Motion model must use a local loopback HTTP base URL"

        uri.AbsoluteUri.TrimEnd('/')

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

    let private identity (http: HttpClient) root token =
        task {
            let! models = get http (root + "/v1/models") token

            if
                not (
                    models.GetProperty("data").EnumerateArray()
                    |> Seq.exists (fun model -> model.GetProperty("id").GetString() = PolicyEndpoint.servedModel)
                )
            then
                failwith (
                    "Expected fine-tuned vLLM model "
                    + PolicyEndpoint.servedModel
                    + ". Start the matching motion-model container."
                )
        }

    let probeWithClient (http: HttpClient) endpoint token =
        task {
            try
                let root = address endpoint
                use! health = http.GetAsync(root + "/health", (token: CancellationToken))
                health.EnsureSuccessStatusCode() |> ignore
                do! identity http root token
                return Ok()
            with error ->
                return Error error.Message
        }

    let probe endpoint token =
        task {
            use handler = new HttpClientHandler(AllowAutoRedirect = false, UseProxy = false)
            use http = new HttpClient(handler)
            return! probeWithClient http endpoint token
        }

    let private text name (value: JsonElement) =
        value.GetProperty(name: string).GetString()
        |> Option.ofObj
        |> Option.defaultWith (fun () -> failwith "Null vLLM field")

    let private actions (job: JsonElement) =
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

                if shape <> [ 32; 16 ] && shape <> [ 1; 32; 16 ] then
                    failwith "Expected 32 × 16 native vLLM actions"

                action.GetProperty("data")
            else
                if
                    action.GetArrayLength() <> 32
                    || (action.EnumerateArray()
                        |> Seq.exists (fun row -> row.ValueKind <> JsonValueKind.Array || row.GetArrayLength() <> 16))
                then
                    failwith "Expected 32 × 16 native vLLM actions"

                action

        let values = flatten data |> Seq.toList

        if values.Length <> 512 || not (List.forall Double.IsFinite values) then
            failwith "Expected 32 × 16 finite native actions"

        values |> List.chunkBySize 16

    let rec private poll http root id token job =
        task {
            if text "id" job <> id || text "model" job <> PolicyEndpoint.servedModel then
                failwith "vLLM job/model identity changed"

            match text "status" job with
            | "completed" -> return actions job
            | "failed"
            | "cancelled" -> return failwith ("vLLM inference " + text "status" job)
            | "queued"
            | "in_progress"
            | "running"
            | "pending" ->
                do! Task.Delay(50, token)
                let! next = get http (root + "/v1/videos/" + id) token
                return! poll http root id token next
            | _ -> return failwith "Unknown vLLM job status"
        }

    let predictWithClient (http: HttpClient) endpoint (state: float list) (prepared: PolicyImages.Prepared) token =
        task {
            let root = address endpoint

            if state.Length <> 16 || not (List.forall Double.IsFinite state) then
                invalidArg "state" "16 finite measured channels required"

            do! identity http root token
            use content = new MultipartFormDataContent()

            let extra =
                JsonSerializer.Serialize
                    {| axol_state = state
                       domain_id = 33
                       raw_action_dim = 16
                       action_chunk_size = 32
                       action_mode = "policy"
                       image_size = [| 192.; 320.; 192.; 307. |]
                       action_start_frame_offset = 0
                       use_system_prompt = false
                       use_resolution_template = false
                       use_duration_template = false
                       guardrails = false
                       num_inference_steps = 16
                       guidance_scale = 1.5
                       flow_shift = 5.
                       seed = 42 |}

            for name, value in
                [ "model", PolicyEndpoint.servedModel
                  "prompt", prepared.Prompt
                  "num_frames", "33"
                  "fps", "15"
                  "size", "320x192"
                  "num_inference_steps", "16"
                  "guidance_scale", "1.5"
                  "flow_shift", "5"
                  "seed", "42"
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

            return! poll http root id token initial
        }
