namespace Axol.Motion

open System
open System.Buffers.Binary
open System.Security.Cryptography
open System.Text
open System.Text.Json
open System.Text.Json.Nodes

module TableReadyElbowSpeed =
    let defaults = 0.015
    let choices = [ for milliradians in 10..5..50 -> float milliradians / 1000. ]

    let require value =
        if not (List.contains value choices) then
            invalidArg "value" "Select a supported Table Ready elbow speed."

        value

type PlanningOptions =
    { TableReadyElbowRadPerSec: float
      Workers: int
      MaxSearchSeconds: float }

type PlanningProgress =
    { RequestId: string
      Stage: string
      Completed: int
      Total: int }

module MotionResult =
    let private options =
        JsonSerializerOptions(PropertyNamingPolicy = JsonNamingPolicy.SnakeCaseLower)

    let value item : JsonNode =
        JsonSerializer.SerializeToNode(item, options)
        |> Option.ofObj
        |> Option.defaultWith (fun () -> invalidOp "Unexpected null result")

    let objectOf (properties: (string * JsonNode) list) : JsonObject =
        let result = JsonObject()

        for name, node in properties do
            result[name] <- node

        result

    let raw (element: JsonElement) : JsonNode =
        JsonNode.Parse(element.GetRawText())
        |> Option.ofObj
        |> Option.defaultWith (fun () -> invalidOp "Unexpected null data")

    let element (node: JsonNode) : JsonElement =
        JsonSerializer.SerializeToElement(node, options)

    /// Bind every trajectory dataset to the original request and model profile.
    /// Normalize only the sign bit of numeric zero for cross-language hashing.
    let digest (request: string) (profile: string) (datasets: float list list list) =
        use hash = IncrementalHash.CreateHash(HashAlgorithmName.SHA256)
        hash.AppendData(Encoding.UTF8.GetBytes request)
        hash.AppendData([| 0uy |])
        hash.AppendData(Encoding.UTF8.GetBytes profile)

        for rows in datasets do
            let shape = Array.zeroCreate<byte> 8
            BinaryPrimitives.WriteInt32LittleEndian(shape.AsSpan(0, 4), rows.Length)
            BinaryPrimitives.WriteInt32LittleEndian(shape.AsSpan(4, 4), if rows.IsEmpty then 0 else rows.Head.Length)
            hash.AppendData shape

            for row in rows do
                let bytes = Array.zeroCreate<byte> (row.Length * 8)

                row
                |> List.iteri (fun index number ->
                    let number = if number = 0. then 0. else number

                    BinaryPrimitives.WriteInt64LittleEndian(
                        bytes.AsSpan(index * 8, 8),
                        BitConverter.DoubleToInt64Bits number
                    ))

                hash.AppendData bytes

        hash.GetHashAndReset() |> Convert.ToHexStringLower

    let create
        (model: MotionModel)
        (request: string)
        (path: float list list)
        (adjustments: BoundaryAdjustment list)
        (extras: (string * JsonNode) list)
        =
        if path.Length < 2 then
            invalidArg "path" "Complete trajectory required"

        let start, target = List.head path, List.last path

        if extras |> List.exists (fun (name, _) -> name = "raised_ready_policy") then
            use document = JsonDocument.Parse(request: string)

            RaisedReady.checkPath
                model
                (document.RootElement.GetProperty "action")
                path
                System.Threading.CancellationToken.None
        elif model.MinimumTipHeight.IsSome then
            match extras |> List.tryFind (fun (name, _) -> name = "surface_recovery_policy") with
            | Some(_, policy) ->
                use document = JsonDocument.Parse(request: string)
                let action = document.RootElement.GetProperty "action"

                let requested = MotionJson.text (action.GetProperty "surface_recovery_policy")

                if
                    MotionJson.text (action.GetProperty "kind") <> "surface_recovery"
                    || policy.GetValue<string>() <> requested
                then
                    invalidArg "request" "Recovery cannot override an ordinary plan's surface guard"

                if requested = ElbowSplay.policy then
                    ElbowSplay.checkPath model path System.Threading.CancellationToken.None
                elif requested = SurfaceRecovery.policy then
                    SurfaceRecovery.checkPath model path System.Threading.CancellationToken.None
                else
                    invalidArg "request" "Unknown surface recovery policy"
            | None ->
                match extras |> List.tryFind (fun (name, _) -> name = "pose_retraction") with
                | Some(_, metadata) ->
                    use document = JsonDocument.Parse(request: string)

                    PoseRetraction.checkPath
                        model
                        (document.RootElement.GetProperty "action")
                        (JsonSerializer.SerializeToElement metadata)
                        path
                        System.Threading.CancellationToken.None
                | None -> SurfaceClearance.checkPath model path System.Threading.CancellationToken.None

        let positions (points: FsIK.Vec3 list) =
            points |> List.map (fun p -> [ p.X; p.Y; p.Z ])

        let result =
            objectOf
                [ "planner", value "fsharp"
                  "model_id", value model.Id
                  "collision_profile", value model.ProfileId
                  "start", value start
                  "target", value target
                  "duration", value (float (path.Length - 1) / 120.)
                  "rate", value 120
                  "path", value path
                  "boundary_adjustments", value adjustments
                  "tip_start", value (positions (MotionGeometry.tips model start))
                  "tip_target", value (positions (MotionGeometry.tips model target)) ]

        match model.MinimumTipHeight with
        | Some minimum ->
            result["minimum_tip_height"] <- value minimum
            result["tip_height_version"] <- value SurfacePolicy.Version
            result["gripper_surface_margin"] <- value SurfacePolicy.Margin
            result["gripper_surface_geometry"] <- value SurfacePolicy.GeometryId
        | None -> ()

        model.DepthScene
        |> Option.iter (fun (grid, _) -> result["depth_request"] <- value (string grid.Request))

        for name, node in extras do
            result[name] <- node

        let datasets =
            [ "path"; "path16"; "velocity16"; "acceleration16" ]
            |> List.choose (fun name ->
                match result[name] |> Option.ofObj with
                | Some node ->
                    let value = element node

                    Some(
                        value.EnumerateArray()
                        |> Seq.map (fun row -> row.EnumerateArray() |> Seq.map MotionJson.number |> Seq.toList)
                        |> Seq.toList
                    )
                | _ -> None)

        let digest = digest request model.ProfileId datasets
        result["digest"] <- value digest

        match result["preparation_preview"] |> Option.ofObj with
        | Some preview -> preview["digest"] <- value digest
        | _ -> ()

        element result
