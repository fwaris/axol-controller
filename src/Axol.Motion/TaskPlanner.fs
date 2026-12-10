namespace Axol.Motion

open System
open System.Diagnostics
open System.Text.Json
open System.Threading
open FsIK
open FsMotion

module TaskPlanner =
    type private PredictionExtent =
        | FullPrediction
        | Prefix of step: int * scale: float

    /// Remaining execution time, including transfer/independent-validation reserve.
    /// This changes the planned duration, never the observation expiry.
    let continuousWindow
        (age: float)
        (delay: float)
        (elapsed: float)
        (deliveryReserve: float)
        (horizon: float)
        : float =
        min horizon (29. - age - max delay elapsed - deliveryReserve)

    let private deliveryReserve (budget: JsonElement) =
        let value =
            MotionJson.optional "delivery_reserve_seconds" budget
            |> Option.map MotionJson.number
            |> Option.defaultValue 0.

        if not (Double.IsFinite value) || value < 0. || value > 3. then
            invalidArg "observation_budget" "Invalid delivery and validation reserve"

        value

    let private executionPolicy = "bounded_prefix_v1"

    let arms (native: float list) =
        List.take 7 native @ (native |> List.skip 8 |> List.take 7)

    let private grippers (native: float list) = [ native[7]; native[15] ]

    let private native (q: float list) (grip: float list) =
        List.take 7 q @ [ grip[0] ] @ (q |> List.skip 7) @ [ grip[1] ]

    let private armSlots = [ 0..6 ] @ [ 8..14 ]

    let private jointViolation (model: MotionModel) (row: float list) =
        List.zip3 model.NativeJoints model.Limits (arms row)
        |> List.tryPick (fun (name, limit, value) ->
            if value < limit.Lower || value > limit.Upper then
                Some
                    $"Native arm joint {name}: {value:R} rad ({value * 180. / Math.PI:F2}°), allowed [{limit.Lower:R}, {limit.Upper:R}] rad ([{limit.Lower * 180. / Math.PI:F2}°, {limit.Upper * 180. / Math.PI:F2}°])"
            else
                None)

    let private validateRow (model: MotionModel) argument (row: float list) =
        match jointViolation model row with
        | Some reason -> invalidArg argument reason
        | None -> ()

        if row[7] < 0. || row[7] > 1. || row[15] < 0. || row[15] > 1. then
            invalidArg argument "Grippers require 0 closed / 1 open"

        row

    let private validateNative model value =
        MotionJson.numbers 16 value |> validateRow model "state"

    let private gripperTargetPolicy = "unit_interval_v1"

    let private predictionCommands value =
        // Keep all original joint values. Only model gripper commands saturate.
        MotionJson.numbers 16 value
        |> List.mapi (fun index q -> if index = 7 || index = 15 then Math.Clamp(q, 0., 1.) else q)

    let private jointTargetPolicy = "range_margin_10pct_v1"

    let private projectJoints (model: MotionModel) step row =
        let projected =
            List.map3
                (fun name limit value ->
                    let margin = 0.1 * (limit.Upper - limit.Lower)
                    let excess = max 0. (max (limit.Lower - value) (value - limit.Upper))

                    if excess > margin + 1e-12 then
                        invalidArg
                            "actions"
                            $"Prediction step {step}, joint {name}: {value:R} rad exceeds the 10 percent range correction allowance ({margin:R} rad); native limits [{limit.Lower:R}, {limit.Upper:R}] rad"

                    Math.Clamp(value, limit.Lower, limit.Upper))
                model.NativeJoints
                model.Limits
                (arms row)

        native projected (grippers row)

    let private predictionTarget model value =
        predictionCommands value |> validateRow model "actions"

    let private checkManagedDynamics armV armA gripV gripA rate (rows: CurveSample list) =
        let rows = List.toArray rows
        let mutable previousVelocity = Array.zeroCreate 16

        for index in 0 .. rows.Length - 1 do
            let row = rows[index]

            for joint in 0..15 do
                let grip = joint = 7 || joint = 15
                let velocity = if grip then gripV else armV
                let acceleration = if grip then gripA else armA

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
                    let actual = (row.Position[joint] - rows[index - 1].Position[joint]) * rate

                    if
                        abs actual > velocity + 1e-5
                        || (index > 1 && abs (actual - previousVelocity[joint]) * rate > acceleration + 1e-4)
                    then
                        invalidOp "Sampled task dynamics exceed reserved limits"

                    previousVelocity[joint] <- actual

    [<System.Runtime.InteropServices.DllImport("axol_camera",
                                               CallingConvention =
                                                   System.Runtime.InteropServices.CallingConvention.Cdecl)>]
    extern int private axol_check_dynamics(
        float[] data,
        unativeint count,
        float rate,
        float armV,
        float armA,
        float gripV,
        float gripA
    )

    let private checkDynamics (model: MotionModel) (samples: CurveSample list) =
        let rate, armV, armA, gripV, gripA = 120., 0.05, 0.1, 0.1, 0.2

        if model.RustNumerics then
            let data = Array.zeroCreate (samples.Length * 48)

            samples
            |> List.iteri (fun i sample ->
                let copy offset values =
                    if List.length values <> 16 then
                        invalidOp "Invalid trajectory row width"

                    values |> List.iteri (fun j x -> data[i * 48 + offset + j] <- x)

                copy 0 sample.Position
                copy 16 sample.Velocity
                copy 32 sample.Acceleration)

            match axol_check_dynamics (data, unativeint samples.Length, rate, armV, armA, gripV, gripA) with
            | 0 -> ()
            | 1 -> invalidOp "Task trajectory exceeds reserved stopping limits"
            | 2 -> invalidOp "Sampled task dynamics exceed reserved limits"
            | _ -> invalidOp "Invalid trajectory dynamics input"
        else
            checkManagedDynamics armV armA gripV gripA rate samples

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

    /// Report the first unsafe sample so a complete stopping prefix can be
    /// rebuilt before it. An invalid start or join is never bypassed.
    let private geometryResult
        reserveEntry
        reserve
        (model: MotionModel)
        (positions: float list list)
        (table: TableBounds option)
        (token: CancellationToken)
        =
        let failure =
            positions
            |> List.indexed
            |> List.tryPick (fun (index, row) ->
                if index % 64 = 0 then
                    token.ThrowIfCancellationRequested()

                if row[7] < 0. || row[7] > 1. || row[15] < 0. || row[15] > 1. then
                    invalidOp "Gripper interpolation exceeds native bounds"

                try
                    MotionGeometry.check model (arms row) None None table |> ignore

                    if reserve > 0. && not reserveEntry then
                        SurfaceClearance.checkPoseWithReserve reserve model (arms row)

                    None
                with (SurfaceRejected _ | SurfaceReserveRejected _ | MotionGeometryRejected _) as error ->
                    Some(Some index, error))

        match failure with
        | Some error -> Error error
        | None ->
            try
                if reserveEntry then
                    SurfaceClearance.checkReserveEntryPath reserve true model (positions |> List.map arms) token
                else
                    SurfaceClearance.checkPathWithReserve reserve model (positions |> List.map arms) token

                match
                    (if model.RustNumerics then
                         MotionGeometry.certifyCollisionPath model (positions |> List.map arms) token
                     else
                         None)
                with
                | Some(index, error) -> Error(Some index, error)
                | None -> Ok()
            with (SurfaceRejected _ | SurfaceReserveRejected _) as error ->
                Error(None, error)

    let private geometry reserve model positions table token =
        match geometryResult false reserve model positions table token with
        | Ok() -> ()
        | Error(_, error) -> raise error

    let private pathReserve (action: JsonElement) =
        match MotionJson.optional "surface_retarget_policy" action with
        | Some value when MotionJson.text value = TaskSurfaceRetarget.policy -> TaskSurfaceRetarget.pathReserve
        | _ -> 0.

    let private reserveEntry model (action: JsonElement) start =
        (MotionJson.optional "reserve_entry_version" action |> Option.map _.GetInt32()) = Some 1
        && (MotionJson.optional "execution_strategy" action |> Option.map MotionJson.text) = Some "observe_move_hold_v1"
        && (MotionJson.optional "splice" action).IsNone
        && pathReserve action > 0.
        && (SurfaceClearance.minimum model
            |> Option.exists (fun floor ->
                SurfaceClearance.partHeights model (arms start)
                |> List.exists (fun h -> h < floor + pathReserve action)))

    let private checkInitialReserve model (action: JsonElement) start =
        let reserve = pathReserve action

        if reserve > 0. then
            let anchor =
                MotionJson.optional "splice" action
                |> Option.map (fun splice -> MotionJson.numbers 16 (splice.GetProperty "q"))
                |> Option.defaultValue start

            if reserveEntry model action anchor then
                SurfaceClearance.checkPose model (arms anchor)
            else
                SurfaceClearance.checkPoseWithReserve reserve model (arms anchor)

    let private legacyRepairMetadata model start rows token =
        let repaired, count, approachScale =
            SurfaceClearance.repairWithApproach model start rows token

        let metadata =
            if model.MinimumTipHeight.IsSome then
                [ "surface_repair",
                  MotionResult.value
                      {| version = SurfacePolicy.Version
                         rows = repaired
                         accepted_steps = count
                         approach_scale = approachScale |} ]
            else
                []

        repaired, metadata

    let private repairMetadata preprocessingSeconds model (action: JsonElement) start rows token =
        match MotionJson.optional "surface_retarget_policy" action with
        | None ->
            let repaired, metadata = legacyRepairMetadata model start rows token
            repaired, metadata, false
        | Some marker when
            MotionJson.text marker = TaskSurfaceRetarget.policy
            && MotionJson.text (action.GetProperty "kind") = "task_policy"
            && (MotionJson.optional "operator_direct" action |> Option.map _.ValueKind) = Some JsonValueKind.True
            ->
            let anchor =
                MotionJson.optional "splice" action
                |> Option.map (fun splice -> MotionJson.numbers 16 (splice.GetProperty "q"))
                |> Option.defaultWith (fun () -> MotionJson.numbers 16 (action.GetProperty "state"))

            let repaired =
                let repair =
                    if
                        (MotionJson.optional "execution_strategy" action |> Option.map MotionJson.text) = Some
                            "observe_move_hold_v1"
                    then
                        TaskSurfaceRetarget.repairShortCycle
                    else
                        TaskSurfaceRetarget.repairWithReserveEntry

                if MotionJson.optional "cartesian" action |> Option.isSome then
                    let seconds = TaskSurfaceRetarget.ikBudgetSeconds - preprocessingSeconds

                    let shortCycle =
                        (MotionJson.optional "execution_strategy" action |> Option.map MotionJson.text) = Some
                            "observe_move_hold_v1"

                    TaskSurfaceRetarget.repairWithinBudget
                        (reserveEntry model action anchor)
                        shortCycle
                        seconds
                        model
                        anchor
                        rows
                        token
                else
                    repair (reserveEntry model action anchor) model anchor rows token

            repaired.Rows,
            [ "surface_repair",
              MotionResult.value
                  {| version = SurfacePolicy.Version
                     policy = TaskSurfaceRetarget.policy
                     maximum_lift = TaskSurfaceRetarget.maximumLift
                     trajectory_reserve = TaskSurfaceRetarget.pathReserve
                     rows = repaired.Rows
                     hand_lifts = repaired.HandLifts
                     accepted_steps = repaired.AcceptedSteps
                     approach_scale = repaired.ApproachScale
                     approach_lifts = repaired.ApproachLifts
                     limited_by = repaired.LimitedBy |} ],
            repaired.ApproachScale.IsSome
        | Some _ -> invalidOp "Matching elbows-up task retargeting support required"

    let private legacyPlan
        preprocessingSeconds
        (model: MotionModel)
        request
        (input: JsonElement)
        (token: CancellationToken)
        =
        let began = Stopwatch.GetTimestamp()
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
                let direct =
                    MotionJson.optional "operator_direct" action
                    |> Option.exists (fun value -> value.ValueKind = JsonValueKind.True)

                if direct then
                    Guid.Parse(MotionJson.text (action.GetProperty "operator_token")) |> ignore
                elif (action.GetProperty "supervised").ValueKind <> JsonValueKind.True then
                    invalidArg "supervised" "Model-led tasks require an explicit operator intent"

                None
            | _, "measured", Some table -> Some table
            | _ -> invalidArg "table_mode" "Measured table geometry or a supported task mode is required"

        let start = validateNative model (action.GetProperty "state")
        checkInitialReserve model action start

        let returning = kind = "task_return"

        let operatorTask =
            kind = "task_policy"
            && (MotionJson.optional "operator_direct" action
                |> Option.exists (fun value -> value.ValueKind = JsonValueKind.True))

        if operatorTask then
            Guid.Parse(MotionJson.text (action.GetProperty "operator_token")) |> ignore

        let boundedExecution =
            match MotionJson.optional "task_execution_policy" action with
            | None -> false
            | Some policy when MotionJson.text policy = executionPolicy && operatorTask -> true
            | _ -> invalidArg "task_execution_policy" "Explicit matching bounded task intent required"

        if boundedExecution && (MotionJson.optional "splice" action).IsSome then
            invalidArg "splice" "Bounded tasks require a stationary fresh observation"

        let projectJointCommands =
            match MotionJson.optional "joint_target_policy" action with
            | None -> false
            | Some policy when boundedExecution && MotionJson.text policy = jointTargetPolicy -> true
            | _ -> invalidArg "joint_target_policy" "Matching explicit task joint projection required"

        let observationBudget =
            match MotionJson.optional "observation_budget" action with
            | None -> None
            | Some budget when boundedExecution ->
                let age = MotionJson.number (budget.GetProperty "age_seconds")
                let force = budget.GetProperty "force_prefix"

                if
                    budget.GetProperty("version").GetInt32() <> 1
                    || age < 0.
                    || age >= 30.
                    || (force.ValueKind <> JsonValueKind.True && force.ValueKind <> JsonValueKind.False)
                then
                    invalidArg "observation_budget" "Unsupported observation execution budget"

                Some(age, force.GetBoolean())
            | _ -> invalidArg "observation_budget" "Observation budgeting requires explicit bounded task intent"

        let fullWindow () =
            match observationBudget with
            | None -> 24.
            | Some(age, _) ->
                min
                    24.
                    (29.
                     - age
                     - preprocessingSeconds
                     - Stopwatch.GetElapsedTime(began).TotalSeconds
                     - deliveryReserve (action.GetProperty "observation_budget"))

        let rows, initialDuration, jointCorrections =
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
                max 2. (max (largest * 1.875 / 0.045) (sqrt (largest * 6. / 0.09))),
                0
            else
                let original =
                    action.GetProperty("actions").EnumerateArray()
                    |> Seq.map predictionCommands
                    |> Seq.toList

                let predictions =
                    original
                    |> List.mapi (fun step row ->
                        if projectJointCommands then projectJoints model step row
                        elif boundedExecution then row
                        else validateRow model $"actions[{step}]" row)

                let corrections =
                    List.map2
                        (fun before after ->
                            List.map2 (fun a b -> if a = b then 0 else 1) (arms before) (arms after)
                            |> List.sum)
                        original
                        predictions
                    |> List.sum

                if predictions.Length <> 32 then
                    invalidArg "actions" "Expected 32 native predictions"

                if
                    not operatorTask
                    && (predictions
                        |> List.exists (fun q ->
                            ([ 8..14 ] |> List.exists (fun joint -> abs (q[joint] - start[joint]) > 1e-4))
                            || abs (q[15] - start[15]) > 0.001))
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

                start :: predictions, max 4. (2. * latency + 2.), corrections

        let rows, surfaceMetadata =
            if returning then
                rows, []
            else
                let stationary = (MotionJson.optional "splice" action).IsNone

                let approach =
                    if boundedExecution && stationary && (jointViolation model rows.Tail.Head).IsNone then
                        Some start
                    else
                        None

                let repaired, metadata, _ =
                    repairMetadata preprocessingSeconds model action approach rows.Tail token

                rows.Head :: repaired, metadata

        let rec retime duration =
            token.ThrowIfCancellationRequested()
            let duration = ceil (duration * 120.) / 120.

            if duration > fullWindow () then
                Error
                    $"Route requires {duration:F1} seconds, exceeding the available execution window (maximum 24 seconds)"
            else
                let samples = QuinticCurve.sample 120 duration rows token

                try
                    checkDynamics model samples
                    tipSpeed model (samples |> List.map _.Position) 0.01 token
                    Ok(samples, duration)
                with :? InvalidOperationException as failure ->
                    if duration >= 24. then
                        Error $"Route needs more than 24 seconds at the current motion limits: {failure.Message}"
                    else
                        retime (min 24. (duration * 1.2))

        let shortPrefix () =
            let step, target =
                rows.Tail
                |> List.indexed
                |> List.find (fun (_, target) -> List.map2 (fun a b -> abs (a - b)) target start |> List.max > 1e-6)

            // The original selected target must itself be legal. Never scale
            // toward an illegal first target or skip it to reach a later one.
            validateRow model $"actions[{step}]" target |> ignore
            let delta = List.map2 (-) target start
            let duration = 6.

            let initialScale =
                delta
                |> List.mapi (fun index change ->
                    let velocity, acceleration = if index = 7 || index = 15 then 0.1, 0.2 else 0.05, 0.1
                    let change = max 1e-12 (abs change)

                    min
                        (velocity * duration / (1.875 * change))
                        (acceleration * duration * duration / (5.774 * change)))
                |> List.min
                |> min 1.

            let rec build attempt scale =
                token.ThrowIfCancellationRequested()

                if attempt >= 16 then
                    invalidOp "Short task prefix cannot meet the existing motion limits"

                let endpoint = List.map2 (fun q change -> q + scale * change) start delta
                let samples = QuinticCurve.sample 120 duration [ start; endpoint ] token

                try
                    checkDynamics model samples
                    tipSpeed model (samples |> List.map _.Position) 0.01 token
                    samples, duration, Prefix(step, scale)
                with :? InvalidOperationException ->
                    build (attempt + 1) (scale * 0.8)

            build 0 initialScale

        // Each original waypoint must be reached in order. Summing the
        // necessary per-segment travel time avoids repeatedly sampling chunks
        // already known not to fit; include the sampled-velocity tolerances.
        let minimumDuration =
            rows
            |> List.pairwise
            |> List.sumBy (fun (before, after) ->
                List.map3
                    (fun index a b -> abs (b - a) / (if index = 7 || index = 15 then 0.10001 else 0.05001))
                    [ 0..15 ]
                    before
                    after
                |> List.max)

        let invalidFuture =
            if boundedExecution then
                rows.Tail
                |> List.indexed
                |> List.tryPick (fun (step, row) ->
                    jointViolation model row
                    |> Option.map (fun reason -> $"Prediction step {step}: {reason}"))
            else
                None

        let timing =
            match invalidFuture with
            // No complete trajectory may include this tail. The selected early
            // target and entire executed prefix are checked separately.
            | Some reason -> Error reason
            | None when observationBudget |> Option.exists snd ->
                Error "Short prefix requested after transport validation"
            | None when boundedExecution && minimumDuration > fullWindow () + 1e-6 ->
                Error $"Route needs at least {minimumDuration:F1} seconds at the current joint/gripper speed limits"
            | None -> retime initialDuration

        let samples, duration, extent =
            match timing with
            | Ok(samples, duration) -> samples, duration, FullPrediction
            | Error _ when boundedExecution -> shortPrefix ()
            | Error reason -> invalidOp reason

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
                checkDynamics model samples
                samples, Some(MotionJson.number (splice.GetProperty "start_at"))

        let validate samples =
            let positions = samples |> List.map _.Position
            geometry (pathReserve action) model positions table token
            tipSpeed model positions 0.01 token

        let samples, duration, extent =
            try
                validate samples
                samples, duration, extent
            with (SurfaceRejected _ | SurfaceReserveRejected _) when
                boundedExecution && extent = FullPrediction && startAt.IsNone ->
                let prefix, seconds, extent = shortPrefix ()
                validate prefix
                prefix, seconds, extent

        // Geometry validation consumes the same observation lifetime as inference
        // and movement. Recheck after the expensive work before returning a full chunk.
        let samples, duration, extent =
            if observationBudget.IsSome && extent = FullPrediction && duration > fullWindow () then
                let samples, duration, extent = shortPrefix ()
                validate samples
                samples, duration, extent
            else
                samples, duration, extent

        let positions = samples |> List.map _.Position

        let links =
            positions
            |> List.mapi (fun index q -> index, q)
            |> List.choose (fun (index, q) ->
                if index % 12 = 0 || index = positions.Length - 1 then
                    Some(MotionGeometry.links model (arms q))
                else
                    None)

        let extras =
            surfaceMetadata
            @ [ "task", MotionResult.value true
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
            @ (if returning then
                   []
               else
                   [ "gripper_target_policy", MotionResult.value gripperTargetPolicy ])
            @ (if boundedExecution then
                   [ "task_execution_policy", MotionResult.value executionPolicy
                     "fresh_after_hold", MotionResult.value true ]
               else
                   [])
            @ (match extent with
               | FullPrediction -> []
               | Prefix(step, scale) ->
                   [ "task_prefix",
                     MotionResult.value
                         {| version = 1
                            step = step
                            scale = scale |} ])
            @ (observationBudget
               |> Option.map (fun _ ->
                   [ "observation_budget", MotionResult.raw (action.GetProperty "observation_budget") ])
               |> Option.defaultValue [])
            @ (if projectJointCommands then
                   [ "joint_target_policy", MotionResult.value jointTargetPolicy
                     "joint_correction_count", MotionResult.value jointCorrections ]
               else
                   [])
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

    let private continuousPlan
        preprocessingSeconds
        (model: MotionModel)
        request
        (input: JsonElement)
        (token: CancellationToken)
        =
        let began = Stopwatch.GetTimestamp()
        let action = input.GetProperty "action"

        if
            MotionJson.text (action.GetProperty "kind") <> "task_policy"
            || (action.GetProperty "operator_direct").ValueKind <> JsonValueKind.True
            || MotionJson.text (action.GetProperty "task_execution_policy") <> executionPolicy
            || MotionJson.text (action.GetProperty "joint_target_policy") <> jointTargetPolicy
            || not (
                (MotionJson.optional "continuity_version" action
                 |> Option.exists (fun v -> v.GetInt32() = 1))
                || (MotionJson.optional "execution_strategy" action
                    |> Option.exists (fun v -> MotionJson.text v = "observe_move_hold_v1"))
            )
        then
            invalidArg "continuity_version" "Explicit matching continuous task support required"

        Guid.Parse(MotionJson.text (action.GetProperty "operator_token")) |> ignore

        let sequential =
            MotionJson.optional "execution_strategy" action
            |> Option.exists (fun value -> MotionJson.text value = "observe_move_hold_v1")

        if sequential && (MotionJson.optional "splice" action).IsSome then
            invalidOp "Sequential movement requires a stationary observation"

        let start = validateNative model (action.GetProperty "state")
        checkInitialReserve model action start
        let entry = reserveEntry model action start

        let original =
            action.GetProperty("actions").EnumerateArray()
            |> Seq.map predictionCommands
            |> Seq.toList

        if original.Length <> 32 then
            invalidArg "actions" "Expected 32 native predictions"

        let projected = original |> List.mapi (projectJoints model)

        let corrections =
            List.map2
                (fun a b -> List.map2 (fun x y -> if x = y then 0 else 1) (arms a) (arms b) |> List.sum)
                original
                projected
            |> List.sum

        let tableMode = MotionJson.text (action.GetProperty "table_mode")

        let workspace =
            MotionJson.optional "workspace" action
            |> Option.filter (fun value -> value.ValueKind <> JsonValueKind.Null)

        let table =
            match tableMode, workspace with
            | "model_led", _ -> None
            | "measured", Some value -> Some(MotionGeometry.table value)
            | _ -> invalidArg "table_mode" "Valid measured table or model-led environment required"

        let tipDistance a b =
            List.map2
                (fun x y -> Geometry.norm (Geometry.subtract x y))
                (MotionGeometry.tips model (arms a))
                (MotionGeometry.tips model (arms b))
            |> List.max

        let acceptable before after =
            List.forall2 (fun a b -> abs (a - b) <= 2. * Math.PI / 180. + 1e-12) (arms before) (arms after)
            && (jointViolation model after).IsNone
            && tipDistance before after <= 0.005 + 1e-12
            && (try
                    SurfaceClearance.checkPoseWithReserve (pathReserve action) model (arms after)
                    true
                with
                | SurfaceRejected _
                | SurfaceReserveRejected _ -> false)

        let approach =
            if (MotionJson.optional "splice" action).IsNone then
                Some start
            else
                None

        let repaired, surfaceMetadata, partialApproach =
            repairMetadata preprocessingSeconds model action approach projected token

        // Cartesian waypoints have already passed the tighter tool-space audit.
        // A second joint-space smoother could violate its 1 mm / 5 degree bounds.
        // Quintic retiming, C2 joining and all full-path checks still apply.
        let smoothed, smoothingWeight =
            if MotionJson.optional "cartesian" action |> Option.isSome then
                repaired, 0.
            else
                TaskTrajectory.smooth acceptable repaired

        if List.forall (fun row -> List.map2 (fun a b -> abs (a - b)) row start |> List.max < 1e-6) smoothed then
            invalidArg "actions" "Prediction contains no movement"

        let budget = action.GetProperty "observation_budget"
        let age = MotionJson.number (budget.GetProperty "age_seconds")
        let force = budget.GetProperty "force_prefix"

        if
            budget.GetProperty("version").GetInt32() <> 1
            || age < 0.
            || age >= 30.
            || (force.ValueKind <> JsonValueKind.True && force.ValueKind <> JsonValueKind.False)
        then
            invalidArg "observation_budget" "Invalid continuous observation budget"

        let splice = MotionJson.optional "splice" action

        let delay =
            splice
            |> Option.map (fun value -> MotionJson.number (value.GetProperty "handoff_delay"))
            |> Option.defaultValue 0.

        if delay < 0. || delay > 24. then
            invalidArg "splice" "Invalid continuous handoff delay"

        let offset =
            splice
            |> Option.map (fun value -> MotionJson.number (value.GetProperty "elapsed"))
            |> Option.defaultValue 0.

        if offset < 0. || offset >= 30. then
            invalidArg "splice" "Invalid observation-to-handoff offset"

        let initial =
            splice
            |> Option.map (fun value ->
                Guid.Parse(MotionJson.text (value.GetProperty "parent_plan_id")) |> ignore

                { Position = MotionJson.numbers 16 (value.GetProperty "q")
                  Velocity = MotionJson.numbers 16 (value.GetProperty "v")
                  Acceleration = MotionJson.numbers 16 (value.GetProperty "a") })

        let referenceClock =
            TaskTrajectory.referenceClock partialApproach start offset initial

        // Split every waypoint into an arm approach then its jaw command. This
        // preserves all grasp/release edges even when the stopped prefix ends early.
        let referenceRows =
            if sequential then
                (referenceClock.Start, smoothed)
                ||> List.mapFold (fun previous target ->
                    let approach =
                        target |> List.mapi (fun i q -> if i = 7 || i = 15 then previous[i] else q)

                    [ approach; target ], target)
                |> fst
                |> List.concat
            else
                smoothed

        let rows = referenceClock.Start :: referenceRows
        let offset = referenceClock.Offset

        let startAt =
            splice
            |> Option.map (fun value -> MotionJson.number (value.GetProperty "start_at"))

        let latency = MotionJson.number (action.GetProperty "latency_budget")

        if latency < 0.1 || latency > 12. then
            invalidArg "latency_budget" "Invalid continuous pipeline latency"

        // The first request has no measured planner latency yet. A twelve-second
        // bootstrap often stopped before capture + IK + validation could replace
        // it. This requests more useful path, still bounded by geometry, the
        // observation's original lifetime and the independently checked stop.
        let bootstrapHorizon =
            if MotionJson.optional "cartesian" action |> Option.isSome then
                18.
            else
                12.

        let horizon =
            if sequential then
                TaskTrajectory.MaximumSequentialSeconds
            else
                min 24. (max bootstrapHorizon (2. * latency + 2.))

        let delivery = deliveryReserve budget

        let window () =
            continuousWindow
                age
                delay
                (preprocessingSeconds + Stopwatch.GetElapsedTime(began).TotalSeconds)
                delivery
                horizon

        let baseDurations = TaskTrajectory.segmentDurations tipDistance rows

        let settlingSeconds =
            if sequential then
                TaskTrajectory.EndpointHoldSeconds
            else
                0.

        let rec build attempt scale blend limit =
            token.ThrowIfCancellationRequested()

            if attempt >= 20 then
                invalidOp "No continuous prefix fits current dynamics and observation lifetime"

            let spans = baseDurations |> List.map (fun value -> value * scale)
            let reference = TaskTrajectory.reference rows spans

            let motionDuration =
                floor (min (limit - settlingSeconds) (max 2. (reference.Duration - offset + 1.)) * 120.)
                / 120.

            let duration = motionDuration + settlingSeconds

            if motionDuration < 2. || (initial.IsSome && blend + 1. >= motionDuration) then
                invalidOp "Insufficient fresh validated horizon for a smooth handoff"

            let join: TaskTrajectory.Join option =
                initial
                |> Option.map (fun value ->
                    { Initial = value
                      Offset = offset
                      Blend = blend })

            let samples =
                (if sequential && model.RustNumerics && join.IsNone then
                     TaskTrajectory.sampleNativePrefix rows spans motionDuration token
                 else
                     TaskTrajectory.sample reference join motionDuration token)
                |> fun path ->
                    if sequential then
                        TaskTrajectory.appendEndpointHold path
                    else
                        path

            try
                checkDynamics model samples
                tipSpeed model (samples |> List.map _.Position) 0.01 token

                if sequential then
                    let points =
                        samples |> List.map (fun s -> MotionGeometry.tips model (arms s.Position))

                    let travel =
                        points
                        |> List.pairwise
                        |> List.map (fun (a, b) -> List.map2 (fun x y -> Geometry.norm (Geometry.subtract x y)) a b)
                        |> List.fold (List.map2 (+)) [ 0.; 0. ]

                    if
                        List.exists
                            (fun distance -> distance > TaskTrajectory.MaximumSequentialTravel - 0.000001)
                            travel
                    then
                        invalidOp "Sequential hand travel exceeds thirty millimetres"

                samples, duration, spans, blend
            with :? InvalidOperationException ->
                build (attempt + 1) (scale * 1.2) (if initial.IsSome then blend * 1.2 else 0.) limit

        let initialBlend = if initial.IsSome then 1. else 0.

        let rec safeBuild limit rejected =
            // A stopped short cycle executes only the opening of a possibly
            // distant IK posture transition. Timing that entire transition first
            // repeatedly samples its near-zero quintic acceleration phase and
            // can reduce a useful prediction to submillimetre movement. Search
            // the prefix clock itself; build still checks the unchanged reserved
            // dynamics, tip speed, thirty-millimetre travel and complete stop before
            // safeBuild checks the complete swept geometry.
            let initialScale = if sequential then 0.125 else 1.
            let samples, duration, spans, blend = build 0 initialScale initialBlend limit

            match geometryResult entry (pathReserve action) model (samples |> List.map _.Position) table token with
            | Ok() -> samples, duration, spans, blend, rejected
            | Error(index, error) ->
                // The final second brakes on the same reference. Ending no
                // later than the first unsafe sample stops reference progress
                // at least half a second before that sample. Revalidate all
                // samples, including the rebuilt brake and any moving join.
                let nextLimit =
                    min
                        (duration - 1.)
                        (index
                         |> Option.map (fun i -> float i / 120.)
                         |> Option.defaultValue (duration - 1.))
                    |> fun seconds -> floor (seconds * 120.) / 120.

                if nextLimit < 2. || (initial.IsSome && blend + 1. >= nextLimit) then
                    raise error

                let reason =
                    rejected
                    |> Option.defaultValue (
                        duration,
                        index |> Option.map (fun i -> float i / 120.),
                        MotionGeometry.errorText error
                    )

                safeBuild nextLimit (Some reason)

        let rec fitWindow attempts validationReserve rejected =
            let validationStarted = Stopwatch.GetTimestamp()

            let samples, duration, spans, blend, rejected =
                safeBuild (window () - validationReserve) rejected

            if duration <= window () then
                samples, duration, spans, blend, rejected
            elif attempts > 0 then
                // Rebuild the stopped trajectory and independently check it again.
                let measured = Stopwatch.GetElapsedTime(validationStarted).TotalSeconds
                fitWindow (attempts - 1) (max validationReserve (measured * 1.5 + 0.05)) rejected
            else
                invalidOp "Observation budget exhausted while validating a stopped continuation"

        let samples, duration, spans, blend, rejected = fitWindow 3 0. None

        let positions = samples |> List.map _.Position

        let links =
            positions
            |> List.indexed
            |> List.choose (fun (index, q) ->
                if index % 12 = 0 || index = positions.Length - 1 then
                    Some(MotionGeometry.links model (arms q))
                else
                    None)

        let parent =
            splice
            |> Option.map (fun value -> MotionJson.text (value.GetProperty "parent_plan_id"))
            |> Option.defaultValue ""

        let metadata =
            {| version = 1
               rows = referenceRows
               segment_seconds = spans
               reference_origin =
                (match referenceClock.Origin with
                 | TaskTrajectory.ObservationTimeline -> "observation"
                 | TaskTrajectory.HandoffApproach -> "handoff_approach")
               offset_seconds = offset
               blend_seconds = blend
               smoothing_weight = smoothingWeight
               parent_plan_id = parent |}

        let extras =
            surfaceMetadata
            @ (if entry then
                   [ "reserve_entry_version", MotionResult.value 1 ]
               else
                   [])
            @ [ "task", MotionResult.value true
                "policy", MotionResult.value false
                "run_id", MotionResult.raw (action.GetProperty "run_id")
                "observation_id", MotionResult.raw (action.GetProperty "observation_id")
                "path16", MotionResult.value positions
                "velocity16", MotionResult.value (samples |> List.map _.Velocity)
                "acceleration16", MotionResult.value (samples |> List.map _.Acceleration)
                "links", MotionResult.value links
                "preview_rate", MotionResult.value 10
                "table_mode", MotionResult.value tableMode
                "native_start", MotionResult.value positions.Head
                "native_target", MotionResult.value (List.last positions)
                "returning", MotionResult.value false
                "rest_contact_threshold", MotionResult.value 6.
                "task_execution_policy", MotionResult.value executionPolicy
                "task_trajectory", MotionResult.value metadata
                "fresh_after_hold", MotionResult.value sequential
                "gripper_target_policy", MotionResult.value gripperTargetPolicy
                "joint_target_policy", MotionResult.value jointTargetPolicy
                "joint_correction_count", MotionResult.value corrections
                "observation_budget", MotionResult.raw budget
                "description", MotionResult.value "Continuous validated prefix with smooth handoff" ]
            @ (if sequential then
                   [ "execution_strategy", MotionResult.value "observe_move_hold_v1"
                     "sequential_cycle_version", MotionResult.value TaskTrajectory.SequentialCycleVersion
                     "endpoint_hold",
                     MotionResult.value
                         {| version = TaskTrajectory.EndpointHoldVersion
                            seconds = settlingSeconds
                            motion_seconds = duration - settlingSeconds |} ]
               else
                   [ "continuity_version", MotionResult.value 1 ])
            @ (rejected
               |> Option.map (fun (requested, at, reason) ->
                   [ "geometry_prefix",
                     MotionResult.value
                         {| version = 1
                            requested_seconds = requested
                            accepted_seconds = duration
                            blocked_at_seconds = at
                            reason = reason |} ])
               |> Option.defaultValue [])
            @ (workspace
               |> Option.map (fun value -> [ "workspace", MotionResult.raw value ])
               |> Option.defaultValue [])
            @ (startAt
               |> Option.map (fun value -> [ "start_at", MotionResult.value value ])
               |> Option.defaultValue [])

        MotionResult.create model request (positions |> List.map arms) [] extras

    let internal planWithPreprocessing
        (preprocessingSeconds: float)
        (model: MotionModel)
        request
        (input: JsonElement)
        (token: CancellationToken)
        =
        if not (Double.IsFinite preprocessingSeconds) || preprocessingSeconds < 0. then
            invalidArg "preprocessingSeconds" "Finite nonnegative planning time required"

        let action = input.GetProperty "action"

        match MotionJson.optional "execution_strategy" action, MotionJson.optional "continuity_version" action with
        | Some strategy, None when MotionJson.text strategy = "observe_move_hold_v1" ->
            continuousPlan preprocessingSeconds model request input token
        | Some _, _ -> invalidOp "Incompatible task execution strategy"
        | None, Some _ -> continuousPlan preprocessingSeconds model request input token
        | None, None -> legacyPlan preprocessingSeconds model request input token

    let plan model request input token =
        planWithPreprocessing 0. model request input token

    let policyPrefix (model: MotionModel) request (input: JsonElement) (token: CancellationToken) =
        let action = input.GetProperty "action"
        let task = MotionJson.text (action.GetProperty "task")

        if System.String.IsNullOrWhiteSpace task || task.Trim().Length > 2012 then
            invalidArg "task" "A bounded nonempty task is required"

        let observed = MotionJson.numbers 16 (action.GetProperty "state") |> arms
        let measured = MotionJson.numbers 14 (input.GetProperty "start")

        if List.map2 (fun a b -> abs (a - b)) observed measured |> List.max > Math.PI / 360. then
            invalidOp "Measured pose changed after policy observation"

        let table = MotionGeometry.table (action.GetProperty "workspace")
        let start = validateNative model (action.GetProperty "state")

        let predictions =
            action.GetProperty("actions").EnumerateArray()
            |> Seq.map (predictionTarget model)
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
        geometry 0. model positions (Some table) token

        let extras =
            [ "policy", MotionResult.value true
              "gripper_target_policy", MotionResult.value gripperTargetPolicy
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
