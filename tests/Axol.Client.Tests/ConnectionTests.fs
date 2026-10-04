namespace Axol.Client.Tests

open System
open System.Diagnostics
open System.Threading
open System.Threading.Tasks
open Axol.Client
open Xunit

module ConnectionTests =
    let private waitFor predicate =
        task {
            let deadline = Stopwatch.StartNew()

            while not (predicate ()) && deadline.Elapsed < TimeSpan.FromSeconds 5.0 do
                do! Task.Delay 20

            Assert.True(predicate (), "Connection lifecycle condition timed out")
        }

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
