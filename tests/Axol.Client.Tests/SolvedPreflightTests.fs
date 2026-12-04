namespace Axol.Client.Tests

open System
open System.IO
open System.Text.Json
open System.Threading
open Axol.Client
open Axol.Motion
open Xunit

module SolvedPreflightTests =
    let load name =
        JsonDocument.Parse(File.ReadAllBytes(Path.Combine(AppContext.BaseDirectory, name)))

    let revision =
        lazy
            (let info = Diagnostics.ProcessStartInfo(WorkstationPreflight.python ())

             info.UseShellExecute <- false
             info.RedirectStandardOutput <- true
             info.ArgumentList.Add(Path.Combine(AppContext.BaseDirectory, "preflight", "workstation_preflight.py"))
             info.ArgumentList.Add("--revision")
             use child = Diagnostics.Process.Start(info) |> nonNull
             let value = child.StandardOutput.ReadToEnd().Trim()
             child.WaitForExit()
             Assert.Equal(0, child.ExitCode)
             value)

    [<Theory>]
    [<InlineData(0)>]
    [<InlineData(1)>]
    [<InlineData(2)>]
    let recordedCameraApproachRequiresAnAlternative (index: int) =
        use profile = load "sdk-0237-motion-profile.json"
        use cases = load "solved-camera-replay.json"
        let entry = cases.RootElement[index]

        let copy =
            (System.Text.Json.Nodes.JsonNode.Parse((entry.GetProperty "request").GetRawText())
             |> nonNull)
                .AsObject()

        (copy["action"] |> nonNull)["solved_validator_revision"] <- JsonSerializer.SerializeToNode(revision.Value)
        let req = JsonSerializer.SerializeToElement(copy)
        let chunk = entry.GetProperty "chunk"
        let action = req.GetProperty "action"
        let state = MotionJson.numbers 16 (action.GetProperty "state")

        let model =
            { MotionModel.loadWithIk
                  true
                  (Path.Combine(AppContext.BaseDirectory, "preflight-models"))
                  profile.RootElement with
                MinimumTipHeight = Some(MotionJson.number (action.GetProperty "minimum_tip_height")) }

        let token = CancellationToken.None
        let result = SolvedPreflight.validate model false req chunk token

        match result with
        | Ok() -> failwith "Workstation accepted the SDK-rejected original"
        | Error why ->
            printfn "Recorded %s; workstation %s" (entry.GetProperty("receipt").GetString() |> nonNull) why
            Assert.Contains("right_wrist_camera/s1", why)

        let solve searchModel fraction =
            CartesianPlanner.solveJointChunkWithin fraction true searchModel state (entry.GetProperty "binding") token

        let makeChunk (rows: float list list) (fraction: float option) =
            let clone =
                (System.Text.Json.Nodes.JsonNode.Parse(chunk.GetRawText()) |> nonNull).AsObject()

            clone["rows"] <- JsonSerializer.SerializeToNode(rows)
            clone["solved_count"] <- JsonSerializer.SerializeToNode(rows.Length)
            clone["approach_fraction"] <- JsonSerializer.SerializeToNode(fraction)
            JsonSerializer.SerializeToElement(clone)

        let repaired, _, _, _, _ =
            SolvedPreflight.choose (Diagnostics.Stopwatch.GetTimestamp()) model false req true solve makeChunk token

        printfn "Accepted replacement %s" (repaired.GetProperty("approach_fraction").GetRawText())
        Assert.Equal(Ok(), SolvedPreflight.validate model false req repaired token)
        let first = MotionJson.numbers 16 ((repaired.GetProperty "rows")[0])
        Assert.True(List.map2 (fun a b -> abs (a - b)) first state |> List.max > 0.001)

        Assert.Equal(0.125, repaired.GetProperty("approach_fraction").GetDouble())
        Assert.Equal(state[7], first[7])
        Assert.Equal(state[15], first[15])

        let preview = ((copy["action"] |> nonNull).DeepClone()).AsObject()
        preview["id"] <- preview["observation_id"] |> nonNull |> _.DeepClone()
        preview["preview_strategy"] <- JsonSerializer.SerializeToNode("observe_move_hold_v1")

        Assert.Equal(
            Ok(),
            SolvedPreflight.validate model true (JsonSerializer.SerializeToElement preview) repaired token
        )

        if index = 2 then
            // Read the actual stopped state from the simulated Jetson retimer.
            let info = Diagnostics.ProcessStartInfo(WorkstationPreflight.python ())

            info.UseShellExecute <- false
            info.RedirectStandardInput <- true
            info.RedirectStandardOutput <- true
            info.ArgumentList.Add(Path.Combine(AppContext.BaseDirectory, "preflight", "workstation_preflight.py"))
            use child = Diagnostics.Process.Start(info) |> nonNull

            child.StandardInput.Write(
                JsonSerializer.Serialize
                    {| request = req
                       chunk = repaired
                       urdf = model.UrdfPath
                       preview = false |}
            )

            child.StandardInput.Close()
            use trace = JsonDocument.Parse(child.StandardOutput.ReadToEnd())
            child.WaitForExit()
            let path = trace.RootElement.GetProperty "path"
            let arm = MotionJson.numbers 14 path[path.GetArrayLength() - 1]
            let current = arm[..6] @ [ state[7] ] @ arm[7..] @ [ state[15] ]

            let measured s =
                CartesianActions.measured model s |> Result.defaultWith failwith

            let anchor = measured current
            let observed = measured state

            let rows =
                (entry.GetProperty("binding").GetProperty("actions")).EnumerateArray()
                |> Seq.map (fun row ->
                    MotionJson.numbers 20 row
                    |> CartesianActions.decode
                    |> Result.defaultWith failwith
                    |> CartesianActions.absolute observed
                    |> CartesianActions.relative anchor
                    |> CartesianActions.encode)
                |> Seq.toList

            let binding =
                JsonSerializer.SerializeToElement
                    {| geometry_id = model.Id
                       anchor = CartesianActions.encode anchor
                       actions = rows |}

            copy["start"] <- JsonSerializer.SerializeToNode arm
            (copy["action"] |> nonNull)["state"] <- JsonSerializer.SerializeToNode current
            let next = JsonSerializer.SerializeToElement copy

            let solve m f =
                CartesianPlanner.solveJointChunkWithin f true m current binding token

            let nextChunk, _, _, _, _ =
                SolvedPreflight.choose
                    (Diagnostics.Stopwatch.GetTimestamp())
                    model
                    false
                    next
                    true
                    solve
                    makeChunk
                    token

            Assert.Equal(Ok(), SolvedPreflight.validate model false next nextChunk token)
            let after = MotionJson.numbers 16 ((nextChunk.GetProperty "rows")[0])
            Assert.True(List.map2 (fun a b -> abs (a - b)) after current |> List.max > 0.001)
