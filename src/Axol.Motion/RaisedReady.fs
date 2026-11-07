namespace Axol.Motion

open System
open System.Threading

/// A one-use, operator-reviewed upward route to the calibrated high splayed pose.
module RaisedReady =
    let policy = "raised_ready_v1"

    let heights (model: MotionModel) (q: float list) : float list =
        let frames = MotionModel.frames model q

        SurfaceRecovery.heights model q
        @ [ SurfaceClearance.elbowHeight model frames "left"
            SurfaceClearance.elbowHeight model frames "right" ]

    let entry (model: MotionModel) (start: float list) : float list * float =
        let tabletop =
            model.MinimumTipHeight
            |> Option.defaultWith (fun () -> invalidOp "Set the tabletop height before raised ready recovery")

        let initial = heights model start
        let floor = tabletop + SurfacePolicy.Margin

        if List.min (List.take 2 initial) < tabletop + 0.002 then
            invalidOp "Raised ready recovery requires both grippers at least 2 mm above the tabletop"

        if List.min (List.skip 2 initial) < floor - 0.04 then
            invalidOp "Raised ready recovery elbow is more than 40 mm below the normal floor"

        initial, floor

    let checkPath
        (model: MotionModel)
        (action: System.Text.Json.JsonElement)
        (path: float list list)
        (token: CancellationToken)
        : unit =
        if
            MotionJson.text (action.GetProperty "kind")
            <> DefaultPose.profile TableReadySplayed
            || MotionJson.text (action.GetProperty "raised_ready_policy") <> policy
            || (MotionJson.optional "operator_direct" action |> Option.map _.ValueKind)
               <> Some System.Text.Json.JsonValueKind.True
            || (MotionJson.optional "table_ready_goal_height" action
                |> Option.map MotionJson.number)
               <> model.MinimumTipHeight
            || path.Length < 2
            || path.Length > 7201
        then
            invalidOp "Matching bounded raised Table ready support required"

        let initial, floor = entry model (List.head path)
        let affected = initial |> List.map (fun h -> h < floor)
        let lower = initial |> List.map (fun h -> if h < floor then h - 0.000001 else floor)
        let goal = DefaultPose.targetForAction model action TableReadySplayed

        if
            List.map2 (fun a b -> abs (a - b)) goal (List.last path)
            |> List.exists (fun d -> d > 1e-10)
        then
            invalidOp "Raised ready target changed from its calibrated posture"

        let inspect q =
            token.ThrowIfCancellationRequested()
            let values = heights model q

            if List.exists2 (fun h bound -> h < bound - 1e-9) values lower then
                invalidOp "Raised ready recovery lowered a protected starting surface"

            values

        let rec interval depth a ha b hb =
            let bound =
                model.SurfaceRadius * (List.map2 (fun x y -> abs (x - y)) a b |> List.sum) * 0.5

            if
                List.zip3 ha hb lower
                |> List.exists (fun (x, y, limit) -> min x y - bound < limit)
            then
                if depth >= 16 then
                    invalidOp "Cannot certify raised ready interpolation"

                let middle = List.map2 (fun x y -> (x + y) * 0.5) a b
                let hm = inspect middle
                interval (depth + 1) a ha middle hm
                interval (depth + 1) middle hm b hb

        let _, final =
            List.tail path
            |> List.fold
                (fun (previous, ha) q ->
                    let hb = inspect q

                    for needed, a, b in List.zip3 affected ha hb do
                        if needed && b < a - 1e-7 then
                            invalidOp "Raised ready surfaces must rise monotonically"

                    interval 0 previous ha q hb
                    q, hb)
                (List.head path, inspect (List.head path))

        if List.min final < floor + 0.008 - 1e-9 then
            invalidOp "Raised ready destination lacks normal settling clearance"
