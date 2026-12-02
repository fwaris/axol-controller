namespace Axol.Motion

open System
open System.Runtime.InteropServices
open System.Threading
open FsMotion

/// Pure processing of model waypoints. Numerical buffers never escape this module.
module TaskTrajectory =
    [<Literal>]
    let SequentialCycleVersion = 2

    [<Literal>]
    let MaximumSequentialSeconds = 8.

    [<Literal>]
    let MaximumSequentialTravel = 0.030

    [<Literal>]
    let EndpointHoldSeconds = 1.5

    [<Literal>]
    let EndpointHoldVersion = 2

    /// Stationary, validated endpoint samples. This time belongs to the same
    /// execution window; it is never added after the negotiated cycle deadline.
    let appendEndpointHold (samples: CurveSample list) : CurveSample list =
        let finish = List.last samples

        let stationary =
            { finish with
                Velocity = List.replicate finish.Position.Length 0.
                Acceleration = List.replicate finish.Position.Length 0. }

        samples @ List.replicate (int (EndpointHoldSeconds * 120.)) stationary

    type Reference =
        { Duration: float
          Evaluate: float -> CurveSample }

    type Join =
        { Initial: CurveSample
          Offset: float
          Blend: float }

    type ReferenceOrigin =
        | ObservationTimeline
        | HandoffApproach

    type ReferenceClock =
        { Origin: ReferenceOrigin
          Start: float list
          Offset: float }

    /// A partial Cartesian approach has no prediction-time phase: its target
    /// was solved from the committed handoff. Retiming must use that same origin.
    /// Full predictions retain their exposure timeline and gripper sequencing.
    let referenceClock
        (partialApproach: bool)
        (observed: float list)
        (elapsed: float)
        (handoff: CurveSample option)
        : ReferenceClock =
        match partialApproach, handoff with
        | true, Some boundary ->
            { Origin = HandoffApproach
              Start = boundary.Position
              Offset = 0. }
        | _ ->
            { Origin = ObservationTimeline
              Start = observed
              Offset = elapsed }

    let private armSlots = [ 0..6 ] @ [ 8..14 ]

    let private solve (matrix: float[,]) (values: float[]) =
        let n = values.Length
        let lower = Array2D.zeroCreate n n

        for i in 0 .. n - 1 do
            for j in 0..i do
                let residual =
                    matrix[i, j]
                    - (seq { for k in 0 .. j - 1 -> lower[i, k] * lower[j, k] } |> Seq.sum)

                lower[i, j] <- if i = j then sqrt residual else residual / lower[j, j]

        let forward = Array.zeroCreate n

        for i in 0 .. n - 1 do
            forward[i] <-
                (values[i] - (seq { for j in 0 .. i - 1 -> lower[i, j] * forward[j] } |> Seq.sum))
                / lower[i, i]

        let result = Array.zeroCreate n

        for i in n - 1 .. -1 .. 0 do
            result[i] <-
                (forward[i]
                 - (seq { for j in i + 1 .. n - 1 -> lower[j, i] * result[j] } |> Seq.sum))
                / lower[i, i]

        result

    /// Endpoint-preserving third-difference regularization. Grippers are untouched.
    let smooth (acceptable: float list -> float list -> bool) (rows: float list list) : float list list * float =
        let original = rows |> List.map List.toArray |> List.toArray
        let n = original.Length

        if n <> 32 || original |> Array.exists (fun row -> row.Length <> 16) then
            invalidArg "rows" "Expected 32 native waypoints"

        let penalty = Array2D.zeroCreate n n
        let coefficients = [| -1.; 3.; -3.; 1. |]

        for edge in 0 .. n - 4 do
            for i in 0..3 do
                for j in 0..3 do
                    penalty[edge + i, edge + j] <- penalty[edge + i, edge + j] + coefficients[i] * coefficients[j]

        let fit weight =
            let system =
                Array2D.init (n - 2) (n - 2) (fun i j -> (if i = j then 1. else 0.) + weight * penalty[i + 1, j + 1])

            let result = original |> Array.map Array.copy

            for joint in armSlots do
                let right =
                    Array.init (n - 2) (fun i ->
                        original[i + 1][joint]
                        - weight
                          * (penalty[i + 1, 0] * original[0][joint]
                             + penalty[i + 1, n - 1] * original[n - 1][joint]))

                let fitted = solve system right

                for i in 1 .. n - 2 do
                    result[i][joint] <- fitted[i - 1]

            result |> Array.map Array.toList |> Array.toList

        let rec choose attempt weight =
            if attempt = 12 then
                rows, 0.
            else
                let fitted = fit weight

                if List.forall2 acceptable rows fitted then
                    fitted, weight
                else
                    choose (attempt + 1) (weight * 0.5)

        choose 0 0.01

    /// A nonuniform clock avoids stretching every edge to the slowest edge.
    let segmentDurations (tipDistance: float list -> float list -> float) (rows: float list list) : float list =
        rows
        |> List.pairwise
        |> List.map (fun (before, after) ->
            let jointTime =
                List.map3
                    (fun index a b ->
                        let change = abs (b - a)
                        let velocity, acceleration = if index = 7 || index = 15 then 0.1, 0.2 else 0.05, 0.1
                        max (1.875 * change / velocity) (sqrt (5.774 * change / acceleration)))
                    [ 0..15 ]
                    before
                    after
                |> List.max

            max (1. / 15.) (max jointTime (1.875 * tipDistance before after / 0.01)))

    let reference (rows: float list list) (durations: float list) : Reference =
        let positions = rows |> List.map List.toArray |> List.toArray
        let spans = List.toArray durations

        if
            positions.Length <> spans.Length + 1
            || spans |> Array.exists (fun x -> not (Double.IsFinite x) || x <= 0.)
        then
            invalidArg "durations" "Invalid waypoint clock"

        let times = Array.scan (+) 0. spans

        let knots =
            positions
            |> Array.mapi (fun index q ->
                let velocity =
                    Array.init 16 (fun joint ->
                        if index = 0 || index = positions.Length - 1 then
                            0.
                        else
                            let before = (q[joint] - positions[index - 1][joint]) / spans[index - 1]
                            let after = (positions[index + 1][joint] - q[joint]) / spans[index]

                            if before * after <= 0. then
                                0.
                            else
                                2. * before * after / (before + after))

                { Position = Array.toList q
                  Velocity = Array.toList velocity
                  Acceleration = List.replicate 16 0. })

        let total = Array.last times

        let evaluate time =
            let t = Math.Clamp(time, 0., total)
            let mutable edge = 0

            while edge < spans.Length - 1 && times[edge + 1] < t do
                edge <- edge + 1

            QuinticCurve.evaluate knots[edge] knots[edge + 1] spans[edge] (t - times[edge])

        { Duration = total
          Evaluate = evaluate }

    /// The final second brakes on the validated reference and ends with zero v/a.
    let sample (reference: Reference) (join: Join option) duration (token: CancellationToken) : CurveSample list =
        let offset = join |> Option.map _.Offset |> Option.defaultValue 0.

        let evaluate time =
            match join with
            | Some splice when time < splice.Blend ->
                QuinticCurve.evaluate splice.Initial (reference.Evaluate(offset + splice.Blend)) splice.Blend time
            | _ -> reference.Evaluate(offset + time)

        match join with
        | Some splice ->
            let count = int (ceil (splice.Blend * 120.))

            let referencePoints =
                [ for index in 0..count -> reference.Evaluate(offset + splice.Blend * float index / float count) ]

            for slot in [ 7; 15 ] do
                let values =
                    splice.Initial.Position[slot]
                    :: (referencePoints |> List.map (fun sample -> sample.Position[slot]))

                let changes = values |> List.pairwise |> List.map (fun (a, b) -> b - a)

                if
                    List.exists (fun x -> x > 1e-7) changes
                    && List.exists (fun x -> x < -1e-7) changes
                then
                    invalidOp "Continuous join would skip a gripper reversal"
        | None -> ()

        let stopAt = duration - 1.

        [ for tick in 0 .. int (Math.Round(duration * 120.)) do
              if tick % 128 = 0 then
                  token.ThrowIfCancellationRequested()

              let time = float tick / 120.

              if time <= stopAt then
                  yield evaluate time
              else
                  let u = min 1. (time - stopAt)
                  let position = evaluate (stopAt + u - u * u * u + 0.5 * u * u * u * u)
                  let speed = 1. - 3. * u * u + 2. * u * u * u
                  let acceleration = -6. * u + 6. * u * u

                  yield
                      { Position = position.Position
                        Velocity = position.Velocity |> List.map (fun v -> v * speed)
                        Acceleration =
                          List.map2
                              (fun a v -> a * speed * speed + v * acceleration)
                              position.Acceleration
                              position.Velocity } ]

    [<UnmanagedFunctionPointer(CallingConvention.Cdecl)>]
    type private Cancelled = delegate of unit -> int

    [<DllImport("axol_camera", CallingConvention = CallingConvention.Cdecl)>]
    extern int private axol_sample_prefix(
        float[] rows,
        float[] spans,
        unativeint edges,
        float rate,
        float duration,
        float brake,
        unativeint ticks,
        [<Out>] float[] output,
        Cancelled cancelled
    )

    let sampleNativePrefix
        (rows: float list list)
        (spans: float list)
        duration
        (token: CancellationToken)
        : CurveSample list =
        if
            rows.Length <> spans.Length + 1
            || List.exists (fun (q: float list) -> q.Length <> 16) rows
        then
            invalidArg "rows" "Expected sixteen coordinates per timed waypoint"

        let rate = 120.
        let ticks = int (Math.Round(duration * rate)) + 1
        let output = Array.zeroCreate (ticks * 48)

        let status =
            axol_sample_prefix (
                rows |> List.concat |> List.toArray,
                List.toArray spans,
                unativeint spans.Length,
                rate,
                duration,
                1.,
                unativeint ticks,
                output,
                Cancelled(fun () -> if token.IsCancellationRequested then 1 else 0)
            )

        token.ThrowIfCancellationRequested()

        if status <> 0 then
            invalidOp "Invalid native trajectory clock"

        List.init ticks (fun i ->
            let read offset =
                List.init 16 (fun j -> output[i * 48 + offset + j])

            { Position = read 0
              Velocity = read 16
              Acceleration = read 32 })
