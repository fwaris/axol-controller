namespace Axol.Client

open System
open System.Diagnostics
open System.IO
open System.Text.Json
open System.Threading
open FsIK
open FsMotion
open Axol.Motion

module internal SolvedPreflight =
    type private Rejection =
        | Validator of string
        | Body of string * string * float * string

    let private reason =
        function
        | Validator why
        | Body(_, _, _, why) -> why

    let private scene (model: MotionModel) (response: JsonElement) (token: CancellationToken) =
        let path = response.GetProperty "path"
        let rows = path.EnumerateArray() |> Seq.map (MotionJson.numbers 14) |> Seq.toArray

        let radius =
            0.5
            + (Model.jointDefinitions model.Robot
               |> Seq.sumBy (fun j -> Geometry.norm j.Origin.Position))

        let extra = MotionJson.number (response.GetProperty "extra_clearance")
        let floor = MotionJson.number (response.GetProperty "floor")
        let terminal = MotionJson.number (response.GetProperty "endpoint_reserve")

        let table =
            match response.GetProperty "measured_table" with
            | t when t.ValueKind = JsonValueKind.Null -> None
            | t -> Some(MotionGeometry.table t)

        SurfaceClearance.checkFullArmPath
            { model with
                MinimumTipHeight = Some(floor + 0.005) }
            (Array.toList rows)
            token

        let last = rows.Length - 1

        let part, low =
            SurfaceClearance.fullArmLowest model (MotionModel.frames model rows[last])

        let required = floor + SurfacePolicy.Margin + terminal

        if low < required - 1e-9 then
            invalidOp $"Terminal clearance: {part} reaches {low:F6} m; requires {required:F6} m"

        WorkstationPreflight.checkArmScene model rows radius extra table token
        radius, extra

    let private evaluate
        elapsed
        (model: MotionModel)
        preview
        (request: JsonElement)
        (chunk: JsonElement)
        (token: CancellationToken)
        =
        token.ThrowIfCancellationRequested()

        if MotionJson.text (chunk.GetProperty "profile_id") <> model.ProfileId then
            invalidOp "Workstation collision profile changed; reconnect before planning"

        // Previews arrive with camera observations and the entire model bundle.
        // Only the numerical contract belongs on the local validator pipe.
        let numericalRequest =
            if preview then
                let fields =
                    [ "id"
                      "state"
                      "preview_strategy"
                      "age_seconds"
                      "workspace"
                      "table_mode"
                      "minimum_tip_height"
                      "tip_height_version"
                      "gripper_surface_margin"
                      "gripper_surface_geometry"
                      "solved_joint_limits"
                      "solved_validator_revision"
                      "task_constraints" ]

                fields
                |> List.choose (fun key -> MotionJson.optional key request |> Option.map (fun v -> key, v))
                |> Map.ofList
                |> JsonSerializer.SerializeToElement
            else
                request

        let message =
            {| profile_id = model.ProfileId
               elapsed = (elapsed: float)
               urdf = model.UrdfPath
               preview = preview
               request = numericalRequest
               chunk = chunk |}

        let native = WorkstationPreflight.nativeTaskScene model

        let response =
            if native then
                WorkstationPreflight.checkSolvedTask model (JsonSerializer.SerializeToUtf8Bytes message) token
            else
                WorkstationPreflight.runSolved (JsonSerializer.Serialize message) token

        match MotionJson.optional "rejected" response with
        | Some reason -> Error(Validator(MotionJson.text reason))
        | None when native ->
            match MotionJson.optional "first" response with
            | None -> Ok(MotionJson.number (response.GetProperty "latest_submission_elapsed"))
            | Some pair ->
                let first, second =
                    MotionJson.text pair, MotionJson.text (response.GetProperty "second")

                let sample = response.GetProperty("sample").GetInt32()

                let num name =
                    MotionJson.number (response.GetProperty(name: string))

                let distance, required = num "distance", num "required"

                Error(
                    Body(
                        first,
                        second,
                        num "reserve",
                        $"SDK body clearance: {first}/{second} at sample {sample}: {distance * 1000.:F3} mm; requires {required * 1000.:F3} mm"
                    )
                )
        | None ->
            let path = response.GetProperty "path"

            try
                let radius, extra = scene model response token
                let violation, peakReserve = SweptBody.checkMotion model path radius extra token

                violation
                |> Option.map (fun (i, first, second, distance, required) ->
                    Body(
                        first,
                        second,
                        peakReserve,
                        $"SDK body clearance: {first}/{second} at sample {i}: {distance * 1000.:F3} mm; requires {required * 1000.:F3} mm"
                    ))
                |> function
                    | Some error -> Error error
                    | None -> Ok(MotionJson.number (response.GetProperty "latest_submission_elapsed"))
            with
            | SurfaceRejected failure -> Error(Validator(SurfaceClearance.describe failure))
            | :? InvalidOperationException as e -> Error(Validator e.Message)

    let validate model preview request chunk token =
        evaluate 0. model preview request chunk token
        |> Result.map ignore
        |> Result.mapError reason

    type Measurements() =
        let ik = Stopwatch()
        let preflight = Stopwatch()
        let total = Stopwatch()
        let mutable solves = 0
        let mutable prefixes = 0

        member _.IkSeconds = ik.Elapsed.TotalSeconds

        member _.Summary =
            {| planning_ms = total.Elapsed.TotalMilliseconds
               ik_and_retarget_ms = ik.Elapsed.TotalMilliseconds
               workstation_preflight_ms = preflight.Elapsed.TotalMilliseconds
               solve_attempts = solves
               preflight_attempts = prefixes |}

        member _.Solve f =
            solves <- solves + 1
            ik.Start()

            try
                f ()
            finally
                ik.Stop()

        member _.Validate f =
            prefixes <- prefixes + 1
            preflight.Start()

            try
                f ()
            finally
                preflight.Stop()

        member _.Plan f =
            total.Start()

            try
                f ()
            finally
                total.Stop()

    [<System.Runtime.InteropServices.UnmanagedFunctionPointer(System.Runtime.InteropServices.CallingConvention.Cdecl)>]
    type private SolvePrefix = delegate of float * int * nativeint -> int

    [<System.Runtime.InteropServices.UnmanagedFunctionPointer(System.Runtime.InteropServices.CallingConvention.Cdecl)>]
    type private ValidatePrefix = delegate of int -> int

    [<System.Runtime.InteropServices.DllImport("axol_camera",
                                               CallingConvention =
                                                   System.Runtime.InteropServices.CallingConvention.Cdecl)>]
    extern int private axol_admit_task(int sequential, SolvePrefix solve, ValidatePrefix validate)

    let chooseMeasured
        (timing: Measurements)
        snapshotAt
        model
        preview
        (request: JsonElement)
        sequential
        solve
        makeChunk
        token
        =
        let elapsed () =
            Stopwatch.GetElapsedTime(snapshotAt: int64).TotalSeconds

        let action = if preview then request else request.GetProperty "action"
        let state = MotionJson.numbers 16 (action.GetProperty "state")
        let arms = state[..6] @ state[8..14]

        let mutable searchModel = model
        let mutable solved = None
        let mutable lastRejection = None
        let mutable result = None
        let mutable failure = None

        // Exceptions (including cancellation) must stay on the managed side of the ABI.
        let boundary f =
            try
                f ()
            with ex ->
                failure <- Some(System.Runtime.ExceptionServices.ExceptionDispatchInfo.Capture ex)
                -1

        let solvePrefix =
            SolvePrefix(fun fraction repair output ->
                boundary (fun () ->
                    if repair <> 0 then
                        match lastRejection with
                        | Some(Body(first, second, reserve, _)) ->
                            searchModel <- MotionModel.reserveBodyPair model arms first second reserve
                        | _ -> invalidOp "Body repair requires a rejected pair"

                    let rows, residuals, diagnostic, approach =
                        timing.Solve(fun () -> solve searchModel fraction)

                    solved <- Some(rows, residuals, diagnostic, approach)
                    System.Runtime.InteropServices.Marshal.Copy([| defaultArg approach fraction |], 0, output, 1)

                    if List.isEmpty rows then
                        if lastRejection.IsNone then
                            invalidOp (defaultArg diagnostic "No complete joint row")

                    List.length rows))

        let validatePrefix =
            ValidatePrefix(fun count ->
                boundary (fun () ->
                    let rows, residuals, diagnostic, approach = Option.get solved
                    let chunk = makeChunk (List.take count rows) approach

                    match timing.Validate(fun () -> evaluate (elapsed ()) model preview request chunk token) with
                    | Ok deadline ->
                        if elapsed () >= deadline then
                            invalidOp "Workstation planning snapshot expired; request a fresh observation"

                        result <-
                            Some(
                                chunk,
                                List.take count residuals,
                                (lastRejection |> Option.map reason |> Option.orElse diagnostic),
                                approach,
                                deadline
                            )

                        0
                    | Error rejection ->
                        lastRejection <- Some rejection

                        match rejection with
                        | Body _ -> 2
                        | Validator _ -> 1))

        timing.Plan(fun () ->
            let status =
                axol_admit_task ((if sequential then 1 else 0), solvePrefix, validatePrefix)

            failure |> Option.iter (fun ex -> ex.Throw())

            match status, result, lastRejection, solved with
            | 0, Some accepted, _, _ -> accepted
            | _, _, Some rejection, Some([], _, _, _) -> invalidOp (reason rejection)
            | _, _, Some rejection, _ -> invalidOp $"Workstation trajectory preflight: {reason rejection}"
            | _ -> invalidOp "Invalid native task admission result")

    let choose snapshotAt model preview request sequential solve makeChunk token =
        chooseMeasured (Measurements()) snapshotAt model preview request sequential solve makeChunk token
