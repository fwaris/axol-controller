namespace Axol.Ik.Benchmarks

open BenchmarkDotNet.Attributes
open FsIK

// Thin BenchmarkDotNet boundary: setup is outside measured methods; library data
// and solver operations remain immutable. Failed work must never benchmark as success.
[<MemoryDiagnoser; MedianColumn; MinColumn; MaxColumn>]
[<SimpleJob(launchCount = 1, warmupCount = 5, iterationCount = 15)>]
type EndpointBenchmarks() =
    let mutable selected: EndpointCase option = None

    [<Params("left-up-10mm", "left-up-50.8mm", "right-up-50.8mm", "left-straight-up-50.8mm")>]
    member val Scenario = "left-up-50.8mm" with get, set

    [<GlobalSetup>]
    member this.Setup() =
        selected <-
            Fixtures.load ()
            |> Fixtures.named
            |> List.find (fun sample -> sample.Name = this.Scenario)
            |> Some

    [<Benchmark>]
    member _.Solve() =
        let sample = selected |> Option.get

        match Solver.solve Fixtures.options sample.Chain sample.Target sample.Seed with
        | Solved result -> result
        | Failed error -> failwithf "Benchmark solve failed: %A" error

[<MemoryDiagnoser; MedianColumn; MinColumn; MaxColumn>]
[<SimpleJob(launchCount = 1, warmupCount = 5, iterationCount = 15)>]
type PathBenchmarks() =
    let mutable data: Fixture option = None

    [<Params(0.01, 0.0508)>]
    member val Distance = 0.0508 with get, set

    [<GlobalSetup>]
    member _.Setup() = data <- Some(Fixtures.load ())

    [<Benchmark>]
    member this.PlanTimedPath() =
        let fixture = data |> Option.get

        match Translation.plan fixture.LeftChain (List.take 7 fixture.Recorded) (Geometry.v 0. 0. this.Distance) with
        | Ok result -> result
        | Error error -> failwith error
