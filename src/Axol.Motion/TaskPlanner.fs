namespace Axol.Motion

open System
open System.Text.Json
open System.Threading
open FsIK
open FsMotion

module TaskPlanner =
    let arms (native: float list) =
        List.take 7 native @ (native |> List.skip 8 |> List.take 7)

    let private grippers (native: float list) = [ native[7]; native[15] ]

    let private native (q: float list) (grip: float list) =
        List.take 7 q @ [ grip[0] ] @ (q |> List.skip 7) @ [ grip[1] ]

    let private armSlots = [ 0..6 ] @ [ 8..14 ]

    let private validateNative (model: MotionModel) (value: JsonElement) =
        let row = MotionJson.numbers 16 value

        List.iter2
            (fun limit q ->
                if q < limit.Lower || q > limit.Upper then
                    invalidArg "actions" "Native arm joint exceeds bounds")
            model.Limits
            (arms row)

        if row[7] < 0. || row[7] > 1. || row[15] < 0. || row[15] > 1. then
            invalidArg "actions" "Grippers require 0 closed / 1 open"

        row

    let private checkDynamics (rows: CurveSample list) =
        let rows = List.toArray rows
        let mutable previousVelocity = Array.zeroCreate 16

        for index in 0 .. rows.Length - 1 do
            let row = rows[index]

            for joint in 0..15 do
                let grip = joint = 7 || joint = 15
                let velocity = if grip then 0.1 else 0.05
                let acceleration = if grip then 0.2 else 0.1

                if
                    not (
                        Double.IsFinite row.Position[joint]
                        && Double.IsFinite row.Velocity[joint]
                        && Double.IsFinite row.Acceleration[joint]
                    )
                    || abs (row.Velocity[joint]) > velocity + 1e-6
                    || abs (row.Acceleration[joint]) > acceleration + 1e-6
                then
                    invalidOp "Task trajectory exceeds reserved stopping limits"

                if index > 0 then
                    let actual = (row.Position[joint] - rows[index - 1].Position[joint]) * 120.

                    if
                        abs actual > velocity + 1e-5
                        || (index > 1 && abs (actual - previousVelocity[joint]) * 120. > acceleration + 1e-4)
                    then
                        invalidOp "Sampled task dynamics exceed reserved limits"

                    previousVelocity[joint] <- actual

    let private tipSpeed model (positions: float list list) maximum (token: CancellationToken) =
        let mutable previous = None

        positions
        |> List.iteri (fun index q ->
            if index % 64 = 0 then
                token.ThrowIfCancellationRequested()

            let current = MotionGeometry.tips model (arms q)

            match previous with
            | Some before when
                List.map2 (fun a b -> Geometry.norm (Geometry.subtract a b) * 120.) before current
                |> List.exists (fun speed -> speed > maximum + 1e-6)
                ->
                invalidOp "Task hand-tip speed exceeds its limit"
            | _ -> ()

            previous <- Some current)

    let private geometry
        (model: MotionModel)
        (positions: float list list)
        (table: TableBounds option)
        (token: CancellationToken)
        =
        positions
        |> List.iteri (fun index row ->
            if index % 64 = 0 then
                token.ThrowIfCancellationRequested()

            if row[7] < 0. || row[7] > 1. || row[15] < 0. || row[15] > 1. then
                invalidOp "Gripper interpolation exceeds native bounds"

            MotionGeometry.check model (arms row) None None table |> ignore)

    let plan (model: MotionModel) request (input: JsonElement) (token: CancellationToken) =
        let action = input.GetProperty "action"
        let kind = MotionJson.text (action.GetProperty "kind")

        let tableMode =
            MotionJson.optional "table_mode" action
            |> Option.map MotionJson.text
            |> Option.defaultValue "measured"

        let workspace =
            match MotionJson.optional "workspace" action with
            | Some value when value.ValueKind <> JsonValueKind.Null -> Some(MotionGeometry.table value)
            | _ -> None

        let table =
            match kind, tableMode, workspace with
            | "task_policy", "model_led", _ ->
                if (action.GetProperty "supervised").ValueKind <> JsonValueKind.True then
                    invalidArg "supervised" "Model-led tasks require explicit operator supervision"

                None
            | _, "measured", Some table -> Some table
            | _ -> invalidArg "table_mode" "Measured table geometry or a supported task mode is required"

        let start = validateNative model (action.GetProperty "state")
        let returning = kind = "task_return"

        let rows, initialDuration =
            if returning then
                let target = MotionJson.numbers 14 (action.GetProperty "target")

                List.iter2
                    (fun limit q ->
                        if q < limit.Lower || q > limit.Upper then
                            invalidArg "target" "Return target exceeds joint bounds")
                    model.Limits
                    target

                let largest = List.map2 (fun a b -> abs (a - b)) target (arms start) |> List.max

                [ start; native target (grippers start) ],
                max 2. (max (largest * 1.875 / 0.045) (sqrt (largest * 6. / 0.09)))
            else
                let predictions =
                    action.GetProperty("actions").EnumerateArray()
                    |> Seq.map (validateNative model)
                    |> Seq.toList

                if predictions.Length <> 32 then
                    invalidArg "actions" "Expected 32 native predictions"

                if
                    predictions
                    |> List.exists (fun q ->
                        ([ 8..14 ] |> List.exists (fun joint -> abs (q[joint] - start[joint]) > 1e-4))
                        || abs (q[15] - start[15]) > 0.001)
                then
                    invalidArg "actions" "Task requires the right arm and gripper to stay parked"

                if
                    predictions
                    |> List.collect (fun q -> List.map2 (fun a b -> abs (a - b)) q start)
                    |> List.max < 1e-6
                then
                    invalidArg "actions" "Prediction contains no movement"

                let latency =
                    MotionJson.optional "latency_budget" action
                    |> Option.map MotionJson.number
                    |> Option.defaultValue 6.

                if latency < 0.1 || latency > 12. then
                    invalidArg "latency" "Invalid measured pipeline latency"

                start :: predictions, max 4. (2. * latency + 2.)

        let rec retime duration =
            token.ThrowIfCancellationRequested()
            let duration = ceil (duration * 120.) / 120.

            if duration > 24. then
                invalidOp "Prediction cannot fit the bounded slow-motion horizon"

            let samples = QuinticCurve.sample 120 duration rows token

            try
                checkDynamics samples
                tipSpeed model (samples |> List.map _.Position) 0.01 token
                samples, duration
            with :? InvalidOperationException ->
                retime (duration * 1.2)

        let samples, duration = retime initialDuration

        let samples, startAt =
            match MotionJson.optional "splice" action with
            | None -> samples, None
            | Some splice ->
                let elapsed = MotionJson.number (splice.GetProperty "elapsed")
                let blend = MotionJson.number (splice.GetProperty "blend")

                if
                    elapsed < 0.
                    || elapsed >= duration
                    || blend < 1.
                    || elapsed + blend >= duration - 1.
                then
                    invalidArg "splice" "Prediction arrived too late for a continuous join"

                let endpoint = int (Math.Round((elapsed + blend) * 120.))

                let initial =
                    { Position = MotionJson.numbers 16 (splice.GetProperty "q")
                      Velocity = MotionJson.numbers 16 (splice.GetProperty "v")
                      Acceleration = MotionJson.numbers 16 (splice.GetProperty "a") }

                let target = samples[endpoint]
                let count = int (Math.Round(blend * 120.))

                let join =
                    [ for index in 0 .. count - 1 -> QuinticCurve.evaluate initial target blend (float index / 120.) ]

                let samples = join @ (samples |> List.skip endpoint)
                checkDynamics samples
                samples, Some(MotionJson.number (splice.GetProperty "start_at"))

        let positions = samples |> List.map _.Position
        geometry model positions table token
        tipSpeed model positions 0.01 token

        let links =
            positions
            |> List.mapi (fun index q -> index, q)
            |> List.choose (fun (index, q) ->
                if index % 12 = 0 || index = positions.Length - 1 then
                    Some(MotionGeometry.links model (arms q))
                else
                    None)

        let extras =
            [ "task", MotionResult.value true
              "policy", MotionResult.value false
              "run_id", MotionResult.raw (action.GetProperty "run_id")
              "path16", MotionResult.value positions
              "velocity16", MotionResult.value (samples |> List.map _.Velocity)
              "acceleration16", MotionResult.value (samples |> List.map _.Acceleration)
              "links", MotionResult.value links
              "preview_rate", MotionResult.value 10
              "table_mode", MotionResult.value tableMode
              "native_start", MotionResult.value positions.Head
              "native_target", MotionResult.value (List.last positions)
              "returning", MotionResult.value returning
              "rest_contact_threshold", MotionResult.value 6.
              "description", MotionResult.value "Validated task trajectory; contact is not simulated" ]
            @ (workspace
               |> Option.map (fun _ -> [ "workspace", MotionResult.raw (action.GetProperty "workspace") ])
               |> Option.defaultValue [])
            @ (MotionJson.optional "observation_id" action
               |> Option.map (fun value -> [ "observation_id", MotionResult.raw value ])
               |> Option.defaultValue [])
            @ (startAt
               |> Option.map (fun value -> [ "start_at", MotionResult.value value ])
               |> Option.defaultValue [])

        MotionResult.create model request (positions |> List.map arms) [] extras

    let policyPrefix (model: MotionModel) request (input: JsonElement) (token: CancellationToken) =
        let action = input.GetProperty "action"
        let task = MotionJson.text (action.GetProperty "task")

        if System.String.IsNullOrWhiteSpace task || task.Trim().Length > 1000 then
            invalidArg "task" "A bounded nonempty task is required"

        let observed = MotionJson.numbers 16 (action.GetProperty "state") |> arms
        let measured = MotionJson.numbers 14 (input.GetProperty "start")

        if List.map2 (fun a b -> abs (a - b)) observed measured |> List.max > Math.PI / 360. then
            invalidOp "Measured pose changed after policy observation"

        let table = MotionGeometry.table (action.GetProperty "workspace")
        let start = validateNative model (action.GetProperty "state")

        let predictions =
            action.GetProperty("actions").EnumerateArray()
            |> Seq.map (validateNative model)
            |> Seq.toList

        if predictions.Length <> 32 then
            invalidArg "actions" "Expected 32 native policy rows"

        if
            predictions
            |> List.exists (fun q ->
                ([ 8..14 ] |> List.exists (fun joint -> abs (q[joint] - start[joint]) > 1e-4))
                || abs (q[15] - start[15]) > 0.001)
        then
            invalidArg "actions" "Policy requires the right arm and gripper to stay parked"

        let target =
            predictions
            |> List.tryFind (fun q -> List.map2 (fun a b -> abs (a - b)) q start |> List.max > 1e-6)
            |> Option.defaultWith (fun () -> invalidOp "Policy predicted no movement")

        let delta = List.map2 (-) target start
        let bound = min (0.1 * 0.5 / 1.875) (0.2 * 0.25 / 5.774)

        let armChange =
            armSlots |> List.map (fun index -> abs delta[index]) |> List.max |> max 1e-12

        let gripChange = max (abs delta[7]) (abs delta[15]) |> max 1e-12
        let scale = min 1. (min (bound / armChange) ((0.2 * 0.5 / 1.875) / gripChange))

        let rec build attempt scale =
            if attempt >= 12 then
                invalidOp "Policy prefix cannot meet tip speed limits"

            let positions =
                [ for index in 0..60 do
                      let t = float index / 60.
                      let blend = t * t * t * (10. + t * (-15. + 6. * t))
                      yield List.map2 (fun initial step -> initial + step * scale * blend) start delta ]

            try
                tipSpeed model positions 0.02 token
                positions, scale
            with :? InvalidOperationException ->
                build (attempt + 1) (scale * 0.8)

        let positions, scale = build 0 scale
        geometry model positions (Some table) token

        let extras =
            [ "policy", MotionResult.value true
              "path16", MotionResult.value positions
              "native_start", MotionResult.value start
              "native_target", MotionResult.value (List.last positions)
              "links", MotionResult.value (positions |> List.map (fun q -> MotionGeometry.links model (arms q)))
              "native_names",
              MotionResult.value
                  [ for side in [ "left"; "right" ] do
                        for joint in
                            [ "shoulder_1"
                              "shoulder_2"
                              "shoulder_3"
                              "elbow"
                              "wrist_1"
                              "wrist_2"
                              "wrist_3"
                              "gripper" ] do
                            yield side + "_" + joint ]
              "workspace", MotionResult.raw (action.GetProperty "workspace")
              "observation_id", MotionResult.raw (action.GetProperty "observation_id")
              "task", MotionResult.raw (action.GetProperty "task")
              "previewed", MotionResult.value false
              "prefix_scale", MotionResult.value scale
              "rest_contact_threshold", MotionResult.value 6.
              "description", MotionResult.value "Validated 0.5-second geometric prefix" ]

        MotionResult.create model request (positions |> List.map arms) [] extras
