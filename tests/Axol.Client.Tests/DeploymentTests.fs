namespace Axol.Client.Tests

open System
open System.IO
open System.Security.Cryptography
open System.Text
open System.Threading
open System.Threading.Tasks
open Axol.Client
open Xunit

type private MemoryArtifactStore(initial: Map<string, byte array * bool>) =
    let mutable files = initial
    let mutable uploads = []
    let mutable commits = []
    member val Corrupt = false with get, set
    member val CancelUpload: CancellationTokenSource option = None with get, set
    member _.Files = files
    member _.Uploads = uploads
    member _.Commits = commits

    interface IArtifactStore with
        member _.Inspect(names, token) =
            token.ThrowIfCancellationRequested()

            names
            |> List.choose (fun name ->
                Map.tryFind name files
                |> Option.map (fun (bytes, executable) ->
                    name,
                    { Length = int64 bytes.Length
                      Sha256 = SHA256.HashData bytes |> Convert.ToHexStringLower
                      Executable = executable }))
            |> Map.ofList
            |> Task.FromResult

        member this.Upload(name, stream, token) =
            task {
                use memory = new MemoryStream()
                do! stream.CopyToAsync(memory, token)
                let bytes = if this.Corrupt then [| 0uy |] else memory.ToArray()
                files <- Map.add name (bytes, false) files
                uploads <- name :: uploads
                this.CancelUpload |> Option.iter _.Cancel()
                token.ThrowIfCancellationRequested()
            }
            :> Task

        member _.Commit(temporary, destination, executable) =
            let bytes, _ = files[temporary]
            files <- files |> Map.remove temporary |> Map.add destination (bytes, executable)
            commits <- destination :: commits

        member _.DeleteTemporary name = files <- Map.remove name files

module DeploymentTests =
    let private bytes text = Encoding.UTF8.GetBytes(text: string)

    let private artifact name executable text =
        AdapterDeployment.artifact name executable (fun () -> new MemoryStream(bytes text) :> Stream)

    [<Fact>]
    let ``unchanged hash verified files are not uploaded`` () =
        task {
            let store = MemoryArtifactStore(Map.ofList [ "planner", (bytes "complete", true) ])
            do! AdapterDeployment.deploy store [ artifact "planner" true "complete" ] ignore CancellationToken.None
            Assert.Empty store.Uploads
            Assert.Empty store.Commits
        }

    [<Fact>]
    let ``same sized corruption and truncated binaries are repaired`` () =
        task {
            for old in [ "completx"; "com" ] do
                let store = MemoryArtifactStore(Map.ofList [ "planner", (bytes old, true) ])
                do! AdapterDeployment.deploy store [ artifact "planner" true "complete" ] ignore CancellationToken.None
                Assert.Equal<byte>(bytes "complete", fst store.Files["planner"])
                Assert.True(snd store.Files["planner"])
                Assert.Single(store.Commits) |> ignore
                Assert.Single(store.Files) |> ignore
                Assert.All(store.Uploads, fun name -> Assert.StartsWith(".planner.upload-", name))
        }

    [<Fact>]
    let ``cancel during upload preserves installed binary and removes own temporary`` () =
        task {
            use cancellation = new CancellationTokenSource()

            let store =
                MemoryArtifactStore(Map.ofList [ "planner", (bytes "old verified", true) ])

            store.CancelUpload <- Some cancellation

            let work () =
                AdapterDeployment.deploy store [ artifact "planner" true "new" ] ignore cancellation.Token :> Task

            let! _ = Assert.ThrowsAnyAsync<OperationCanceledException>(Func<Task> work)
            Assert.Equal<byte>(bytes "old verified", fst store.Files["planner"])
            Assert.Empty store.Commits
            Assert.Single(store.Files) |> ignore
        }

    [<Fact>]
    let ``all uploads must verify before any destination is replaced`` () =
        task {
            let initial =
                Map.ofList
                    [ "planner", (bytes "old planner", true)
                      "adapter.py", (bytes "old adapter", false) ]

            let store = MemoryArtifactStore(initial)
            store.Corrupt <- true

            let work () =
                AdapterDeployment.deploy
                    store
                    [ artifact "planner" true "new planner"
                      artifact "adapter.py" false "new adapter" ]
                    ignore
                    CancellationToken.None
                :> Task

            let! _ = Assert.ThrowsAsync<IOException>(Func<Task> work)
            Assert.True((initial = store.Files))
            Assert.Empty store.Commits
        }

    [<Fact>]
    let ``current executable content without execute permission is repaired`` () =
        task {
            let store = MemoryArtifactStore(Map.ofList [ "planner", (bytes "complete", false) ])
            do! AdapterDeployment.deploy store [ artifact "planner" true "complete" ] ignore CancellationToken.None
            Assert.True(snd store.Files["planner"])
            Assert.Single(store.Commits) |> ignore
        }

    [<Fact>]
    let ``reconnect skips the successfully committed bundle`` () =
        task {
            let store = MemoryArtifactStore(Map.empty)

            let bundle =
                [ artifact "planner" true "complete"; artifact "adapter.py" false "source" ]

            do! AdapterDeployment.deploy store bundle ignore CancellationToken.None
            let uploads = store.Uploads.Length
            do! AdapterDeployment.deploy store bundle ignore CancellationToken.None
            Assert.Equal(2, uploads)
            Assert.Equal(uploads, store.Uploads.Length)
        }

    [<Fact>]
    let ``deployment budget is separate from unchanged startup and handshake limits`` () =
        Assert.Equal(TimeSpan.FromMinutes 5.0, ConnectionBudgets.deployment)
        Assert.Equal(TimeSpan.FromSeconds 60.0, ConnectionBudgets.robotStartup)
        Assert.Equal(TimeSpan.FromSeconds 6.0, ConnectionBudgets.handshake)
        Assert.True(ConnectionBudgets.overall > ConnectionBudgets.deployment + ConnectionBudgets.robotStartup)
