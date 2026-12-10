open System
open System.IO
open System.Runtime.InteropServices
open System.Text.Json
open System.Threading
open System.Diagnostics
open Axol.Client
open Axol.Motion

[<EntryPoint>]
let main args =
    if Array.isEmpty args then
        invalidArg "args" "Supply one or more recorded Cosmos cycle directories."

    let library = Environment.GetEnvironmentVariable "AXOL_REPLAY_NATIVE_LIBRARY"

    if not (String.IsNullOrWhiteSpace library) then
        let handle = NativeLibrary.Load(Path.GetFullPath(nonNull library))

        NativeLibrary.SetDllImportResolver(
            typeof<MotionModel>.Assembly,
            fun name _ _ -> if name = "axol_camera" then handle else 0n
        )

    let trials =
        match Int32.TryParse(Environment.GetEnvironmentVariable "AXOL_REPLAY_TRIALS") with
        | true, count when count >= 1 -> count
        | _ -> 2

    let get d n =
        use doc = JsonDocument.Parse(File.ReadAllBytes(Path.Combine(d, n + ".json"))) in doc.RootElement.Clone()

    let token = CancellationToken.None

    let names =
        [ for side in [ "left"; "right" ] do
              for joint in ArmPose.jointNames @ [ "gripper" ] -> side + "_" + joint ]

    for d in args do
        let req = get d "planning-request"
        let action = req.GetProperty "action"
        let prediction = (get d "prediction").GetProperty "cartesian"
        let profile = get d "planning-profile"
        let state = MotionJson.numbers 16 (action.GetProperty "state")

        let scene =
            { MotionModel.loadWithIk true (Path.Combine(AppContext.BaseDirectory, "cache")) profile with
                MinimumTipHeight = Some(action.GetProperty("minimum_tip_height").GetDouble()) }

        let parent =
            MotionJson.optional "splice" action
            |> Option.map (fun sp -> sp.GetProperty("parent_plan_id").GetString())

        for trial in 1..trials do
            Grid.gpuCalls <- 0
            Grid.gpuSeconds <- 0.
            let sw = Stopwatch.StartNew()
            let mutable ik = 0.
            let mutable candidates = []

            let solve model fraction =
                let timer = Stopwatch.StartNew()

                let sequential =
                    MotionJson.optional "execution_strategy" action
                    |> Option.exists (fun v -> v.GetString() = "observe_move_hold_v1")

                let result =
                    (if
                         Environment.GetEnvironmentVariable "REPLAY_GRID" <> "0"
                         && not (String.IsNullOrEmpty(Environment.GetEnvironmentVariable "REPLAY_GRID"))
                     then
                         Grid.solveJointChunkWithin
                     else
                         CartesianPlanner.solveJointChunkWithin)
                        fraction
                        sequential
                        model
                        state
                        prediction
                        token

                ik <- ik + timer.Elapsed.TotalSeconds
                result

            let chunk (rows: float list list) (fraction: float option) =
                candidates <- rows.Length :: candidates

                JsonSerializer.SerializeToElement
                    {| solved_joint_version = 1
                       run_id = action.GetProperty "run_id"
                       observation_id = action.GetProperty "observation_id"
                       model_id = scene.Id
                       profile_id = scene.ProfileId
                       parent_plan_id = parent
                       source_count = 32
                       joint_order = names
                       approach_fraction = fraction
                       solved_count = rows.Length
                       rows = rows |}

            let mutable acceptedRows: float list list = []
            let mutable status = "rejected"

            let outcome =
                try
                    let sequential =
                        MotionJson.optional "execution_strategy" action
                        |> Option.exists (fun v -> v.GetString() = "observe_move_hold_v1")

                    let v, _, _, _, _ =
                        SolvedPreflight.choose (Stopwatch.GetTimestamp()) scene false req sequential solve chunk token

                    acceptedRows <-
                        v.GetProperty("rows").EnumerateArray()
                        |> Seq.map (MotionJson.numbers 16)
                        |> Seq.toList

                    status <- "accepted"
                    sprintf "accepted %d" (v.GetProperty("solved_count").GetInt32())
                with ex ->
                    ex.Message

            sw.Stop()

            let result =
                {| capture = Path.GetFileName d
                   trial = trial
                   gpu_calls = Grid.gpuCalls
                   gpu_seconds = Grid.gpuSeconds
                   status = status
                   detail = outcome
                   planning_ms = sw.Elapsed.TotalMilliseconds
                   ik_and_retarget_ms = ik * 1000.
                   attempted_rows = List.rev candidates
                   accepted_rows = acceptedRows |}

            printfn "%s" (JsonSerializer.Serialize result)

    0
