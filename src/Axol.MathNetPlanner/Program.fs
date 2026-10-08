open System
open System.IO
open System.Security.Cryptography
open System.Text.Json
open FsIK

let numbers count (value: JsonElement) =
    let result = value.EnumerateArray() |> Seq.map _.GetDouble() |> Seq.toList

    if result.Length <> count || not (List.forall Double.IsFinite result) then
        invalidArg "request" (sprintf "%d finite numbers required" count)

    result

let plan cachedChains (request: JsonElement) =
    let text (element: JsonElement) =
        element.GetString()
        |> Option.ofObj
        |> Option.defaultWith (fun () -> invalidArg "request" "Text required")

    let path = text (request.GetProperty "model_path")
    let identity = SHA256.HashData(File.ReadAllBytes path) |> Convert.ToHexStringLower

    if text (request.GetProperty "model_id") <> identity then
        invalidArg "model_id" "MathNet model identity mismatch"

    let left, right, nextCache =
        match Map.tryFind identity cachedChains with
        | Some(left, right) -> left, right, cachedChains
        | None ->
            let left = Geometry.load path "root" "left_gripper"
            let right = Geometry.load path "root" "right_gripper"
            left, right, Map.add identity (left, right) Map.empty

    let start = numbers 14 (request.GetProperty "start")
    let bounds = Geometry.limits left @ Geometry.limits right

    if not (List.forall2 (fun limit value -> value >= limit.Lower && value <= limit.Upper) bounds start) then
        invalidArg "start" "MathNet requires a legal, bounded planning start"

    let action = request.GetProperty "action"

    if text (action.GetProperty "kind") <> "translate" then
        invalidArg "action" "MathNet commissioning planner supports hand translations only"

    let side = text (action.GetProperty "side")

    let chain, seed, join =
        match side with
        | "left" -> left, List.take 7 start, (fun q -> q @ List.skip 7 start)
        | "right" -> right, List.skip 7 start, (fun q -> List.take 7 start @ q)
        | _ -> invalidArg "side" "Choose left or right hand"

    let xyz = numbers 3 (action.GetProperty "delta")

    match Translation.planContinuous chain seed (Geometry.v xyz[0] xyz[1] xyz[2]) with
    | Error error -> failwith error
    | Ok result ->
        {| model_id = identity
           start = start
           rate = Trajectory.conservative.Rate
           duration = result.DurationSeconds
           path = result.Samples |> List.map join |},
        nextCache

[<EntryPoint>]
let main args =
    let server = Array.contains "--server" args

    let rec loop cache =
        match Console.ReadLine() |> Option.ofObj with
        | None -> 0
        | Some line ->
            let mutable requestId = ""

            let code, nextCache, response =
                try
                    if line.Length > 65536 then
                        invalidArg "request" "Oversized planner input"

                    use input = JsonDocument.Parse line
                    let mutable id = Unchecked.defaultof<JsonElement>

                    if input.RootElement.TryGetProperty("request_id", &id) then
                        requestId <-
                            id.GetString()
                            |> Option.ofObj
                            |> Option.defaultWith (fun () -> invalidArg "request_id" "Text required")

                    let result, next = plan cache input.RootElement

                    0,
                    next,
                    JsonSerializer.Serialize
                        {| ok = true
                           request_id = requestId
                           plan = result |}
                with error ->
                    1,
                    cache,
                    JsonSerializer.Serialize
                        {| ok = false
                           request_id = requestId
                           error = error.Message |}

            Console.WriteLine response
            if server then loop nextCache else code

    loop Map.empty
