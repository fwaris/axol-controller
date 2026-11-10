namespace Axol.Motion.Tests

open System.Threading
open Axol.Motion
open FsMotion
open Xunit

module HandoffClockTests =
    let private row value =
        [ for joint in 0..15 -> if joint = 6 then value else 0. ]

    let private boundary: CurveSample =
        { Position = row 0.08
          Velocity = row 0.002
          Acceleration = row 0.0001 }

    [<Theory>]
    [<InlineData(1.)>]
    [<InlineData(1.44)>]
    [<InlineData(2.0736)>]
    [<InlineData(2.985984)>]
    let ``Retiming an approach cannot target the old exposure posture`` scale =
        let clock = TaskTrajectory.referenceClock true (row 0.) 7. (Some boundary)
        Assert.Equal(TaskTrajectory.HandoffApproach, clock.Origin)
        Assert.Equal<float list>(boundary.Position, clock.Start)
        Assert.Equal(0., clock.Offset)

        let reference =
            TaskTrajectory.reference
                (clock.Start :: List.replicate 32 (row 0.10))
                (20. * scale :: List.replicate 31 0.1)

        let join: TaskTrajectory.Join =
            { Initial = boundary
              Offset = clock.Offset
              Blend = scale }

        let samples = TaskTrajectory.sample reference (Some join) 12. CancellationToken.None
        Assert.Equal<float list>(boundary.Position, samples.Head.Position)
        Assert.Equal<float list>(boundary.Velocity, samples.Head.Velocity)
        Assert.Equal<float list>(boundary.Acceleration, samples.Head.Acceleration)
        Assert.True((reference.Evaluate scale).Position[6] > boundary.Position[6])
        Assert.True((List.last samples).Position[6] > boundary.Position[6])

        Assert.All(
            (List.last samples).Velocity @ (List.last samples).Acceleration,
            fun value -> Assert.InRange(abs value, 0., 1e-10)
        )

    [<Fact>]
    let ``Full predictions retain their observation clock and stationary approaches start measured`` () =
        let full = TaskTrajectory.referenceClock false (row 0.) 7. (Some boundary)
        Assert.Equal(TaskTrajectory.ObservationTimeline, full.Origin)
        Assert.Equal<float list>(row 0., full.Start)
        Assert.Equal(7., full.Offset)
        let stopped = TaskTrajectory.referenceClock true (row 0.03) 0. None
        Assert.Equal(TaskTrajectory.ObservationTimeline, stopped.Origin)
        Assert.Equal<float list>(row 0.03, stopped.Start)
        Assert.Equal(0., stopped.Offset)
