namespace Axol.Client.Tests

open System
open System.Diagnostics
open System.Text
open Axol.Client
open Xunit

module DomainTests =
    let input keys =
        { Keys = Set.ofList keys
          CanDrive = true
          CapturedAt = Stopwatch.GetTimestamp() }

    [<Fact>]
    let ``movement requires Shift and active focus`` () =
        Assert.Equal(JellyMotion.zero, InputSnapshot.motion (input [ DriveKey.Forward ]))

        Assert.Equal(
            JellyMotion.zero,
            InputSnapshot.motion
                { input [ DriveKey.Deadman; DriveKey.Forward ] with
                    CanDrive = false }
        )

    [<Fact>]
    let ``diagonals preserve the translation magnitude limit`` () =
        let motion =
            InputSnapshot.motion (input [ DriveKey.Deadman; DriveKey.Forward; DriveKey.Left ])

        Assert.Equal(0.2, sqrt (motion.Forward ** 2.0 + motion.Left ** 2.0), 8)

    [<Fact>]
    let ``opposite keys cancel and rotation uses Jelly convention`` () =
        let motion =
            InputSnapshot.motion (
                input
                    [ DriveKey.Deadman
                      DriveKey.Forward
                      DriveKey.Backward
                      DriveKey.Counterclockwise ]
            )

        Assert.Equal(0.0, motion.Forward)
        Assert.Equal(0.2, motion.Counterclockwise)

    [<Fact>]
    let ``an old or future UI snapshot cannot renew movement`` () =
        let now = Stopwatch.GetTimestamp()

        let old =
            { input [] with
                CapturedAt = now - Stopwatch.Frequency }

        Assert.False(InputSnapshot.isFresh now old)

        Assert.False(
            InputSnapshot.isFresh
                now
                { old with
                    CapturedAt = now + Stopwatch.Frequency }
        )

    [<Fact>]
    let ``malformed robot replies become a typed error`` () =
        Assert.True(Protocol.decode (Encoding.UTF8.GetBytes "{}") |> Result.isError)

    [<Fact>]
    let ``remote network endpoint is refused`` () =
        use runtime = new ControllerRuntime()
        Assert.True(runtime.Connect(Uri "ws://axol:8766/control") |> Result.isError)
