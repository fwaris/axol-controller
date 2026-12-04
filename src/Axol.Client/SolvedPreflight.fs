namespace Axol.Client

open System
open System.Diagnostics
open System.IO
open System.Text.Json
open System.Threading
open Axol.Motion

module internal SolvedPreflight =
    type private Rejection =
        | Validator of string
        | Body of string * string * float * string

    let private reason =
        function
        | Validator why
        | Body(_, _, _, why) -> why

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
                      "solved_validator_revision" ]

                fields
                |> List.choose (fun key -> MotionJson.optional key request |> Option.map (fun v -> key, v))
                |> Map.ofList
                |> JsonSerializer.SerializeToElement
            else
                request

        let response =
            WorkstationPreflight.run
                (JsonSerializer.Serialize
                    {| elapsed = (elapsed: float)
                       urdf = model.UrdfPath
                       preview = preview
                       request = numericalRequest
                       chunk = chunk |})
                token

        match MotionJson.optional "rejected" response with
        | Some reason -> Error(Validator(MotionJson.text reason))
        | None ->
            let path = response.GetProperty "path"
            let count = path.GetArrayLength()
            let reserves = response.GetProperty "reserves"

            if count < 2 || reserves.GetArrayLength() <> count then
                invalidOp "Incomplete preflight samples"

            let peakReserve = reserves.EnumerateArray() |> Seq.map MotionJson.number |> Seq.max

            path.EnumerateArray()
            |> Seq.mapi (fun i row ->
                token.ThrowIfCancellationRequested()
                let reserve = MotionJson.number reserves[i]

                if reserve < 0. then
                    invalidOp "Invalid swept margin"

                MotionModel.timedBodyViolation model (MotionJson.numbers 14 row) reserve
                |> Option.map (fun (first, second, distance, required) ->
                    Body(
                        first,
                        second,
                        peakReserve,
                        $"SDK body clearance: {first}/{second} at sample {i}: {distance * 1000.:F3} mm; requires {required * 1000.:F3} mm"
                    )))
            |> Seq.tryPick id
            |> function
                | Some error -> Error error
                | None -> Ok(MotionJson.number (response.GetProperty "latest_submission_elapsed"))

    let validate model preview request chunk token =
        evaluate 0. model preview request chunk token
        |> Result.map ignore
        |> Result.mapError reason

    let choose snapshotAt model preview (request: JsonElement) sequential solve makeChunk token =
        let elapsed () =
            Stopwatch.GetElapsedTime(snapshotAt: int64).TotalSeconds

        let action = if preview then request else request.GetProperty "action"
        let state = MotionJson.numbers 16 (action.GetProperty "state")
        let arms = state[..6] @ state[8..14]

        let rec attempt searchModel fraction allowRepair originalFailure =
            let rows, residuals, diagnostic, approach = solve searchModel fraction

            if List.isEmpty rows then
                match originalFailure with
                | Some why when sequential && fraction > 0.015625 -> attempt model (fraction * 0.5) false (Some why)
                | _ ->
                    invalidOp (
                        originalFailure
                        |> Option.orElse diagnostic
                        |> Option.defaultValue "No complete joint row"
                    )
            else
                let rec tryPrefix candidates previousFailure =
                    let chunk = makeChunk candidates approach

                    match evaluate (elapsed ()) model preview request chunk token with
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
                        | Body(first, second, reserve, _) when allowRepair ->
                            let alternate = MotionModel.reserveBodyPair model arms first second reserve
                            attempt alternate (defaultArg approach fraction) false (Some why)
                        | _ when List.length candidates > 1 ->
                            tryPrefix (List.take ((List.length candidates + 1) / 2) candidates) (Some why)
                        | _ when sequential && (defaultArg approach fraction) > 0.015625 ->
                            attempt model (min fraction (defaultArg approach fraction) * 0.5) false (Some why)
                        | _ -> invalidOp $"Workstation trajectory preflight: {why}"

                tryPrefix rows originalFailure

        attempt model 1. true None
