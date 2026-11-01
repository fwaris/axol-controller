module Axol.Motion.TestHost

open System
open System.Text.Json
open System.IO
open Axol.Motion

// Numerical integration fixture only: no motor, SDK or controller references.
[<EntryPoint>]
let main _ =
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
