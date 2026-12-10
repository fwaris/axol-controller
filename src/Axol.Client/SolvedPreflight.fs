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

        let response =
            WorkstationPreflight.runSolved
                (JsonSerializer.Serialize
                    {| profile_id = model.ProfileId
                       elapsed = (elapsed: float)
                       urdf = model.UrdfPath
                       preview = preview
                       request = numericalRequest
                       chunk = chunk |})
                token

        match MotionJson.optional "rejected" response with
        | Some reason -> Error(Validator(MotionJson.text reason))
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

        let rec attempt searchModel fraction repairsLeft originalFailure =
            let rows, residuals, diagnostic, approach =
                timing.Solve(fun () -> solve searchModel fraction)

            if List.isEmpty rows then
                match originalFailure with
                | Some why when sequential && fraction > 0.015625 -> attempt searchModel (fraction * 0.5) 0 (Some why)
                | _ ->
                    invalidOp (
                        originalFailure
                        |> Option.orElse diagnostic
                        |> Option.defaultValue "No complete joint row"
                    )
            else
                let rec tryPrefix candidates previousFailure =
                    let chunk = makeChunk candidates approach

                    match timing.Validate(fun () -> evaluate (elapsed ()) model preview request chunk token) with
                    | Ok deadline ->
                        if elapsed () >= deadline then
                            invalidOp "Workstation planning snapshot expired; request a fresh observation"

                        chunk,
                        List.take (List.length candidates) residuals,
                        (previousFailure |> Option.orElse diagnostic),
                        approach,
                        deadline
                    | Error failure ->
                        let why = reason failure

                        match failure with
                        | Body(first, second, reserve, _) when repairsLeft > 0 ->
                            // A changed posture can increase joint travel and the required swept clearance.
                            let alternate = MotionModel.reserveBodyPair model arms first second reserve
                            attempt alternate (defaultArg approach fraction) (repairsLeft - 1) (Some why)
                        | _ when List.length candidates > 1 ->
                            tryPrefix (List.take ((List.length candidates + 1) / 2) candidates) (Some why)
                        | _ when sequential && (defaultArg approach fraction) > 0.015625 ->
                            attempt searchModel (min fraction (defaultArg approach fraction) * 0.5) 0 (Some why)
                        | _ -> invalidOp $"Workstation trajectory preflight: {why}"

                tryPrefix rows originalFailure

        timing.Plan(fun () -> attempt model 1. (if sequential then 3 else 1) None)

    let choose snapshotAt model preview request sequential solve makeChunk token =
        chooseMeasured (Measurements()) snapshotAt model preview request sequential solve makeChunk token
