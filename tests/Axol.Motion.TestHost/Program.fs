module Axol.Motion.TestHost

open System
open System.Text.Json
open System.IO
open Axol.Motion

// Numerical integration fixture only: no motor, SDK or controller references.
let private serve () =
    let cache =
        Path.Combine(Path.GetTempPath(), "Axol.Motion.TestHost", Guid.NewGuid().ToString("N"))

    use host = new AppPlanningHost(cacheRoot = cache)

    Console.WriteLine(
        JsonSerializer.Serialize
            {| port = host.Port
               token = host.Token |}
    )

    Console.Out.Flush()
    Console.In.ReadLine() |> ignore
    0

let private comparePlans benchmark profilePath requestPath =
    use profile = JsonDocument.Parse(File.ReadAllText profilePath)
    use context = JsonDocument.Parse "{}"

    let request =
        System.Text.Json.Nodes.JsonNode.Parse(File.ReadAllText requestPath)
        |> nonNull
        |> _.ToJsonString()

    let cache =
        Path.Combine(Path.GetTempPath(), "Axol.Motion.TestHost", Guid.NewGuid().ToString("N"))

    try
        let managedModel = MotionModel.loadWithIk false cache profile.RootElement
        let nativeModel = MotionModel.loadWithIk true cache profile.RootElement

        let run native =
            let model = if native then nativeModel else managedModel
            let started = Diagnostics.Stopwatch.StartNew()

            try
                let plan =
                    MotionPlanning.plan
                        MotionPlanning.defaults
                        model
                        request
                        context.RootElement
                        ignore
                        Threading.CancellationToken.None
                    |> Async.RunSynchronously

                Ok plan, started.Elapsed.TotalMilliseconds
            with e ->
                Error(MotionGeometry.errorText e), started.Elapsed.TotalMilliseconds

        if benchmark then
            run false |> ignore
            run true |> ignore

        let runs =
            [ for i in 0 .. (if benchmark then 5 else 0) do
                  if i % 2 = 0 then
                      let managed = run false
                      yield managed, run true
                  else
                      let rust = run true
                      yield run false, rust ]

        let (reference, _), (native, _) = List.head runs

        let median values =
            let a = List.sort values |> List.toArray
            (a[(a.Length - 1) / 2] + a[a.Length / 2]) / 2.

        let referenceMs = runs |> List.map (fst >> snd) |> median
        let rustMs = runs |> List.map (snd >> snd) |> median

        if
            runs
            |> List.exists (fun ((a, _), (b, _)) ->
                Result.isOk a <> Result.isOk reference || Result.isOk b <> Result.isOk native)
        then
            invalidOp "Replay acceptance changed across repetitions"

        match reference, native with
        | Ok a, Ok b ->
            let mutable count = 0

            let errors =
                [ for key in [ "path16"; "velocity16"; "acceleration16" ] do
                      let rows (p: JsonElement) =
                          p.GetProperty(key).EnumerateArray()
                          |> Seq.map (MotionJson.numbers 16)
                          |> Seq.toList

                      let left, right = rows a, rows b
                      count <- left.Length

                      if left.Length <> right.Length then
                          failwithf "%s sample count differs (%d/%d)" key left.Length right.Length

                      yield
                          List.map2 (List.map2 (fun x y -> abs (x - y))) left right
                          |> List.concat
                          |> List.max ]

            let duration (p: JsonElement) = p.GetProperty("duration").GetDouble()

            printfn
                "%s"
                (JsonSerializer.Serialize
                    {| samples = count
                       duration_s = duration b
                       max_position_error = errors[0]
                       max_velocity_error = errors[1]
                       max_acceleration_error = errors[2]
                       fsharp_ms = referenceMs
                       rust_assisted_ms = rustMs |})

            let allSamplesMatch =
                runs
                |> List.forall (fun ((left, _), (right, _)) ->
                    match left, right with
                    | Ok x, Ok y ->
                        abs (duration x - duration y) <= 1e-9
                        && [ "path16"; "velocity16"; "acceleration16" ]
                           |> List.forall (fun key ->
                               let values (p: JsonElement) =
                                   p.GetProperty(key: string).EnumerateArray()
                                   |> Seq.map (MotionJson.numbers 16)
                                   |> Seq.toArray

                               let l, r = values x, values y

                               l.Length = r.Length
                               && Array.forall2 (List.forall2 (fun a b -> abs (a - b) <= 1e-7)) l r)
                    | _ -> false)

            if
                not allSamplesMatch
                || abs (duration a - duration b) > 1e-9
                || List.max errors > 1e-7
            then
                1
            else
                0
        | Error a, Error b ->
            printfn
                "%s"
                (JsonSerializer.Serialize
                    {| fsharp_rejection = a
                       rust_rejection = b |})

            if a = b then 0 else 1
        | a, b ->
            eprintfn "Acceptance differs: F# %b, Rust-assisted %b" (Result.isOk a) (Result.isOk b)
            1
    finally
        if Directory.Exists cache then
            Directory.Delete(cache, true)

[<EntryPoint>]
let main args =
    match args with
    | [| "compare"; profile; request |] -> comparePlans false profile request
    | [| "benchmark"; profile; request |] -> comparePlans true profile request
    | [||] -> serve ()
    | _ ->
        eprintfn "Usage: Axol.Motion.TestHost [compare PROFILE REQUEST]"
        2
