namespace Axol.Client.Tests

open System
open System.IO
open Axol.Client
open Xunit

module CycleRecordingTests =
    [<Fact>]
    let ``Evidence retention caps cycles and preserves unrelated directories`` () =
        let root =
            Path.Combine(Path.GetTempPath(), "axol-cycles-" + Guid.NewGuid().ToString("N"))

        try
            Directory.CreateDirectory(Path.Combine(root, "unrelated")) |> ignore

            for i in 0..103 do
                CycleRecording.writeAt root (Guid.NewGuid()) "input.json" [| byte i |]

            Assert.Equal(101, Directory.GetDirectories(root).Length)
            Assert.True(Directory.Exists(Path.Combine(root, "unrelated")))

            Assert.Throws<ArgumentException>(fun () -> CycleRecording.writeAt root (Guid.NewGuid()) "../escape" [||])
            |> ignore
        finally
            if Directory.Exists root then
                Directory.Delete(root, true)

    [<Fact>]
    let ``Recording replacement is exact and bounded`` () =
        let root =
            Path.Combine(Path.GetTempPath(), "axol-cycles-" + Guid.NewGuid().ToString("N"))

        try
            let cycle = Guid.NewGuid()
            CycleRecording.writeAt root cycle "prepared.png" [| 1uy; 2uy; 3uy |]
            CycleRecording.writeAt root cycle "prepared.png" [| 4uy; 5uy |]

            Assert.Equal<byte array>(
                [| 4uy; 5uy |],
                File.ReadAllBytes(Path.Combine(root, string cycle, "prepared.png"))
            )

            Assert.Single(Directory.GetFiles(Path.Combine(root, string cycle))) |> ignore
        finally
            if Directory.Exists root then
                Directory.Delete(root, true)
