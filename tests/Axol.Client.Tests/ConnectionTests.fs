namespace Axol.Client.Tests

open System
open System.Diagnostics
open System.IO
open System.Net
open System.Net.Sockets
open System.Text.Json
open System.Threading
open System.Threading.Tasks
open Axol.Client
open Xunit

module ConnectionTests =
    [<Fact>]
    let ``occupied QUIC source port gets an isolated usable endpoint`` () =
        task {
            use occupied = new UdpClient(AddressFamily.InterNetwork)
            occupied.Client.ExclusiveAddressUse <- true
            occupied.Client.Bind(IPEndPoint(IPAddress.Loopback, 0))
            let configured = nonNull occupied.Client.LocalEndPoint
            let directory = Directory.CreateTempSubdirectory()

            try
                let path = Path.Combine(directory.FullName, "peer.json")

                let profile =
                    JsonSerializer.Serialize
                        {| peer =
                            {| bind = configured.ToString()
                               peer = "127.0.0.1:90" |} |}

                File.WriteAllText(path, profile)

                let reservation, source = QuicClientBind.reserve path
                reservation.Dispose()

                let! temporary =
                    QuicClientBind.withProfile path source (fun selected ->
                        use document = JsonDocument.Parse(File.ReadAllText selected)
                        let endpoint = document.RootElement.GetProperty "peer"
                        Assert.Equal("127.0.0.1:90", endpoint.GetProperty("peer").GetString())
                        let address = IPEndPoint.Parse(nonNull (endpoint.GetProperty("bind").GetString()))
                        Assert.Equal(IPAddress.Loopback, address.Address)
                        Assert.False(configured.Equals address)
                        use replacement = new UdpClient(address)
                        Task.FromResult selected)

                Assert.False(File.Exists temporary)
                Assert.Equal(profile, File.ReadAllText path)
                occupied.Close()
                let reservation, preferredSource = QuicClientBind.reserve path
                reservation.Dispose()
                let! preferred = QuicClientBind.withProfile path preferredSource Task.FromResult
                Assert.Equal(path, preferred)
            finally
                directory.Delete(true)
        }

    let private waitFor predicate =
        task {
            let deadline = Stopwatch.StartNew()

            while not (predicate ()) && deadline.Elapsed < TimeSpan.FromSeconds 5.0 do
                do! Task.Delay 20

            Assert.True(predicate (), "Connection lifecycle condition timed out")
        }

    [<Theory>]
    [<InlineData(500)>]
    [<InlineData(1000)>]
    [<InlineData(2000)>]
    let ``visualization transport returns display geometry with arms and wheels disabled`` timeoutMilliseconds =
        task {
            use runtime = new ControllerRuntime()

            let connection =
                ManagedConnection(
                    runtime,
                    (fun _ _ _ -> failwith "No SSH in this test"),
                    None,
                    simulationFactory =
                        (fun settings ->
                            LocalSimulationSession(remoteTimeoutMilliseconds = settings.RemoteTimeoutMilliseconds)
                            :> IRobotSession)
                )

            let arms = ArmRuntime()
            let video = VideoRuntime()
            let messages = System.Collections.Concurrent.ConcurrentQueue<string>()
            arms.PolicyReceived.Add(fun (_, raw) -> messages.Enqueue raw)

            let received kind =
                messages.ToArray()
                |> Array.tryFind (fun raw ->
                    use doc = JsonDocument.Parse raw
                    doc.RootElement.GetProperty("kind").GetString() = kind)

            let send kind payload =
                task {
                    let! queued =
                        arms.TrySubmitAsync(TaskCommand(kind, JsonSerializer.Serialize payload))
                        |> Async.StartAsTask

                    Assert.Equal(Ok(), queued)
                }

            try
                Assert.Equal(
                    Ok(),
                    connection.Connect(
                        { ConnectionSettings.defaults with
                            RemoteTimeoutMilliseconds = timeoutMilliseconds },
                        LoginSecrets("", ""),
                        mode = SimulatedRobot
                    )
                )

                do! waitFor (fun () -> connection.Snapshot.Stage = Ready)

                let access =
                    match connection.Snapshot with
                    | Connected(Some access) -> access
                    | _ -> failwith "Missing video"

                video.Start access
                arms.Connect(connection.ArmAccess.Value, true, remoteTimeoutMilliseconds = timeoutMilliseconds)

                try
                    do! waitFor (fun () -> arms.Snapshot.Telemetry.IsSome && video.PeekFrames().Count = 3)
                with error ->
                    failwith $"{error.Message}; arms={arms.Snapshot}; camera frames={video.PeekFrames().Count}"

                let! captured = PolicyClient.capture (Some access) true

                let cameras =
                    match captured with
                    | Ok value -> value
                    | Error error -> failwith error

                use metadata = JsonDocument.Parse(PolicyClient.cameraMetadata cameras)
                let id = Guid.NewGuid()

                do!
                    send
                        "task_visualize_observe"
                        {| request_id = string id
                           cameras = metadata.RootElement.Clone() |}

                do! waitFor (fun () -> (received "task_visualization_observation").IsSome)
                use observed = JsonDocument.Parse((received "task_visualization_observation").Value)
                let observation = observed.RootElement.GetProperty("observation")

                let state =
                    observation.GetProperty("state").EnumerateArray()
                    |> Seq.map _.GetDouble()
                    |> Seq.toList

                let actions =
                    [ for frame in 1..32 ->
                          state
                          |> List.mapi (fun joint value -> if joint = 0 then value + float frame * 0.0001 else value) ]

                do!
                    send
                        "task_visualize_predict"
                        {| request_id = string id
                           observation_id = observation.GetProperty("id").GetString()
                           actions = actions |}

                do! waitFor (fun () -> (received "task_visualization_ready").IsSome)
                use result = JsonDocument.Parse((received "task_visualization_ready").Value)
                let preview = result.RootElement.GetProperty("preview")
                Assert.True(preview.GetProperty("visualization_only").GetBoolean())
                Assert.Equal(33, preview.GetProperty("links").GetArrayLength())
                Assert.False(arms.Snapshot.Telemetry.Value.Enabled)
                Assert.Equal(ReadOnlyArms, arms.Snapshot.Telemetry.Value.Phase)
                Assert.False(runtime.Snapshot.Robot.Value.Armed)
                Assert.False(runtime.Snapshot.Robot.Value.Enabled)
            finally
                arms.DisconnectAsync().GetAwaiter().GetResult()
                video.StopAsync().GetAwaiter().GetResult()
                connection.DisconnectAsync().GetAwaiter().GetResult()
        }

    [<Fact>]
    let ``switching per connection chooses the transport and checks the selected handshake`` () =
        task {
            use fixture = new SimulatorFixture()
            use runtime = new ControllerRuntime()
            let created = System.Collections.Concurrent.ConcurrentQueue<unit>()
            let stopped = System.Collections.Concurrent.ConcurrentQueue<unit>()

            let connection =
                ManagedConnection(
                    runtime,
                    (fun _ _ _ ->
                        created.Enqueue()

                        { new IRobotSession with
                            member _.StartAsync _ = Task.FromResult fixture.Endpoint
                            member _.Completion = Task.Delay Timeout.Infinite

                            member _.StopAsync() =
                                stopped.Enqueue()
                                Task.CompletedTask }),
                    Some fixture.Endpoint
                )

            let settings = ConnectionSettings.defaults
            let secrets = LoginSecrets("", "")
            Assert.Equal(Ok(), connection.Connect(settings, secrets, mode = SimulatedRobot))
            do! waitFor (fun () -> connection.Snapshot.Stage = Ready)
            Assert.Empty created
            Assert.Equal(SimulatedRobot, connection.Mode)
            Assert.False runtime.Snapshot.Robot.Value.Armed
            Assert.True(connection.Connect(settings, secrets, mode = RealRobot) |> Result.isError)
            Assert.Equal(SimulatedRobot, connection.Mode)
            do! connection.DisconnectAsync()
            Assert.Equal(Ok(), connection.Connect(settings, secrets, mode = RealRobot))
            do! waitFor (fun () -> connection.Snapshot.Stage = Offline && connection.Snapshot.Error.IsSome)
            Assert.Single created |> ignore
            Assert.Single stopped |> ignore
            Assert.Contains("mode", connection.Snapshot.Error.Value)
            Assert.Equal(Ok(), connection.Connect(settings, secrets, mode = SimulatedRobot))
            do! waitFor (fun () -> connection.Snapshot.Stage = Ready)
            Assert.False runtime.Snapshot.Robot.Value.Enabled
            Assert.False runtime.Snapshot.Robot.Value.Armed
            do! connection.DisconnectAsync()
        }

    [<Fact>]
    let ``owned local simulation provides cameras and read-only arms and can reconnect`` () =
        task {
            use runtime = new ControllerRuntime()

            let connection =
                ManagedConnection(
                    runtime,
                    (fun _ _ _ -> failwith "Simulation must never open SSH"),
                    None,
                    simulationFactory =
                        (fun settings ->
                            LocalSimulationSession(remoteTimeoutMilliseconds = settings.RemoteTimeoutMilliseconds)
                            :> IRobotSession)
                )

            let video = VideoRuntime()
            let arms = ArmRuntime()

            try
                for _ in 1..2 do
                    Assert.Equal(
                        Ok(),
                        connection.Connect(ConnectionSettings.defaults, LoginSecrets("", ""), mode = SimulatedRobot)
                    )

                    do! waitFor (fun () -> connection.Snapshot.Stage = Ready || connection.Snapshot.Error.IsSome)
                    Assert.True(connection.Snapshot.Stage = Ready, sprintf "%A" connection.Snapshot)
                    Assert.False runtime.Snapshot.Robot.Value.Enabled
                    Assert.False runtime.Snapshot.Robot.Value.Armed

                    let access =
                        match connection.Snapshot with
                        | Connected(Some access) -> access
                        | _ -> failwith "Missing cameras"

                    video.Start access
                    arms.Connect(connection.ArmAccess.Value, true)
                    do! waitFor (fun () -> video.PeekFrames().Count = 3 && arms.Snapshot.Telemetry.IsSome)
                    Assert.Equal(ReadOnlyArms, arms.Snapshot.Telemetry.Value.Phase)
                    Assert.False arms.Snapshot.Telemetry.Value.Enabled
                    do! arms.DisconnectAsync()
                    do! video.StopAsync()
                    do! connection.DisconnectAsync()
                    Assert.Equal(Offline, connection.Snapshot.Stage)
                    Assert.Empty(video.PeekFrames())
            finally
                arms.DisconnectAsync().GetAwaiter().GetResult()
                video.StopAsync().GetAwaiter().GetResult()
                connection.DisconnectAsync().GetAwaiter().GetResult()
        }

    [<Fact>]
    let ``reading connection status never publishes a lifecycle change`` () =
        use runtime = new ControllerRuntime()

        let connection =
            ManagedConnection(runtime, (fun _ _ _ -> failwith "No session expected"), None)

        let notifications = System.Collections.Concurrent.ConcurrentQueue<SessionSnapshot>()
        connection.Changed.Add notifications.Enqueue

        for _ in 1..10 do
            Assert.Equal(Offline, connection.Snapshot.Stage)

        // A final read also drains any notification emitted for the previous query.
        Assert.Equal(Offline, connection.Snapshot.Stage)
        Assert.Empty notifications

    [<Fact>]
    let ``real mode rejects a simulator and tears down its owned transport`` () =
        task {
            use fixture = new SimulatorFixture()
            use runtime = new ControllerRuntime()

            let stopped =
                TaskCompletionSource(TaskCreationOptions.RunContinuationsAsynchronously)

            let remote =
                { new IRobotSession with
                    member _.StartAsync _ = Task.FromResult fixture.Endpoint
                    member _.Completion = Task.Delay Timeout.Infinite

                    member _.StopAsync() =
                        stopped.TrySetResult() |> ignore
                        Task.CompletedTask }

            let connection = ManagedConnection(runtime, (fun _ _ _ -> remote), None)
            Assert.Equal(Ok(), connection.Connect(ConnectionSettings.defaults, LoginSecrets("", "")))
            do! waitFor (fun () -> connection.Snapshot.Stage = Offline && connection.Snapshot.Error.IsSome)
            Assert.True(stopped.Task.IsCompletedSuccessfully)
            Assert.Contains("mode", connection.Snapshot.Error.Value)
            Assert.Equal(ConnectionState.Offline, runtime.Snapshot.Connection)
            Assert.True(runtime.Snapshot.Robot.IsNone)
        }

    [<Fact>]
    let ``cancelled startup waits for cleanup and ignores a late endpoint`` () =
        task {
            use runtime = new ControllerRuntime()

            let started =
                TaskCompletionSource(TaskCreationOptions.RunContinuationsAsynchronously)

            let release =
                TaskCompletionSource<Uri>(TaskCreationOptions.RunContinuationsAsynchronously)

            let stopped =
                TaskCompletionSource(TaskCreationOptions.RunContinuationsAsynchronously)

            let remote =
                { new IRobotSession with
                    member _.StartAsync _ =
                        started.TrySetResult() |> ignore
                        release.Task

                    member _.Completion = Task.Delay Timeout.Infinite

                    member _.StopAsync() =
                        stopped.TrySetResult() |> ignore
                        Task.CompletedTask }

            let connection = ManagedConnection(runtime, (fun _ _ _ -> remote), None)
            Assert.Equal(Ok(), connection.Connect(ConnectionSettings.defaults, LoginSecrets("", "")))
            do! started.Task.WaitAsync(TimeSpan.FromSeconds 2.0)
            let disconnect = connection.DisconnectAsync()
            do! waitFor (fun () -> connection.Snapshot.Stage = Stopping)
            Assert.False disconnect.IsCompleted
            release.SetResult(Uri "ws://127.0.0.1:1/control")
            do! disconnect.WaitAsync(TimeSpan.FromSeconds 3.0)
            Assert.True stopped.Task.IsCompletedSuccessfully
            Assert.Equal(Offline, connection.Snapshot.Stage)
            Assert.Equal(ConnectionState.Offline, runtime.Snapshot.Connection)
        }

    [<Fact>]
    let ``explicit simulation connects disarmed and reconnect never resumes authority`` () =
        task {
            use fixture = new SimulatorFixture()
            use runtime = new ControllerRuntime()

            let connection =
                ManagedConnection(
                    runtime,
                    (fun _ _ _ -> failwith "Simulation must never open SSH"),
                    Some fixture.Endpoint
                )

            Assert.Equal(Ok(), connection.Connect(ConnectionSettings.defaults, LoginSecrets("", "")))
            do! waitFor (fun () -> connection.Snapshot.Stage = Ready)
            let robot = runtime.Snapshot.Robot.Value
            Assert.False robot.Armed
            Assert.False robot.Enabled
            Assert.True robot.Simulation
            do! connection.DisconnectAsync()
            Assert.Equal(Offline, connection.Snapshot.Stage)
            Assert.Equal(Ok(), connection.Connect(ConnectionSettings.defaults, LoginSecrets("", "")))
            do! waitFor (fun () -> connection.Snapshot.Stage = Ready)
            Assert.False runtime.Snapshot.Robot.Value.Armed
            Assert.False runtime.Snapshot.Robot.Value.Enabled
            do! connection.DisconnectAsync()
        }

    [<Fact>]
    let ``restoration failure remains visible after startup failure`` () =
        task {
            use runtime = new ControllerRuntime()

            let remote =
                { new IRobotSession with
                    member _.StartAsync _ =
                        Task.FromException<Uri>(InvalidOperationException "Login failed")

                    member _.Completion = Task.CompletedTask

                    member _.StopAsync() =
                        Task.FromException(InvalidOperationException "Restoration unconfirmed") }

            let connection = ManagedConnection(runtime, (fun _ _ _ -> remote), None)
            Assert.Equal(Ok(), connection.Connect(ConnectionSettings.defaults, LoginSecrets("", "")))
            do! waitFor (fun () -> connection.Snapshot.Stage = Offline && connection.Snapshot.Error.IsSome)
            Assert.Equal(Some "Restoration unconfirmed", connection.Snapshot.Error)
        }
