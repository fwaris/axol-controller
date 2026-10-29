open System
open BenchmarkDotNet.Running
open Axol.Ik.Benchmarks

[<EntryPoint>]
let main args =
    match Array.toList args with
    | [ "--evaluate"; output ] -> Evaluation.run output
    | _ ->
        let summaries =
            BenchmarkSwitcher.FromAssembly(typeof<EndpointBenchmarks>.Assembly).Run args
            |> Seq.toArray

        if
            summaries.Length > 0
            && (summaries
                |> Array.forall (fun summary ->
                    not summary.HasCriticalValidationErrors
                    && (summary.Reports |> Seq.forall _.Success)))
        then
            0
        else
            1
