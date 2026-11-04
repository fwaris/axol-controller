namespace Axol.Controller.Tests

open Axol.Client
open Axol.Controller
open Xunit

module NotificationTests =
    let private initial () =
        ControllerState.init
            { ConnectionSettings.defaults with
                Username = "operator" }
            (LoginSecrets("test-only-password", ""))
            false
            None

    [<Fact>]
    let ``connection failures appear once and unchanged telemetry does not repeat them`` () =
        let before =
            { initial () with
                Session = Connecting "Signing in" }

        let failure = "SSH connection failed: Permission denied (password)."

        let session =
            Disconnected(SessionSnapshot.feedback "Disconnected" (Some failure) None)

        let after =
            { before with
                Session = session
                Error = Some failure }

        match ControllerNotifications.transition (SessionChanged session) before after with
        | [ ErrorNotification notice ] ->
            Assert.Equal("Connection failed", notice.Title)
            Assert.Equal(failure, notice.Message)
            Assert.Equal(Some SetupPage, notice.Page)
        | _ -> failwith "Expected one actionable notification for the SSH failure"

        Assert.Empty(ControllerNotifications.transition (ControlsSampled(after.Runtime, after.Arms)) after after)
        Assert.Empty(ControllerNotifications.transition (Work(TaskClock 123L)) after after)

    [<Fact>]
    let ``retrying invalid Connect shows the error again without starting a session`` () =
        let model =
            { initial () with
                Secrets = LoginSecrets("", "") }

        let failed, effects = ControllerState.update Connect model
        Assert.Empty effects
        Assert.Single(ControllerNotifications.transition Connect model failed) |> ignore

        let retried, retryEffects = ControllerState.update Connect failed
        Assert.Empty retryEffects
        Assert.Equal(Offline, retried.Session.Stage)

        Assert.Single(ControllerNotifications.transition Connect failed retried)
        |> ignore

    [<Fact>]
    let ``connection progress is quiet and success is reported only on becoming ready`` () =
        let before = initial ()

        let starting =
            { before with
                Session = Connecting "Starting" }

        Assert.Single(ControllerNotifications.transition Connect before starting)
        |> ignore

        let progress =
            { starting with
                Session = Connecting "Uploading" }

        Assert.Empty(ControllerNotifications.transition (SessionChanged progress.Session) starting progress)

        let ready =
            { progress with
                Session = Connected None }

        match ControllerNotifications.transition (SessionChanged ready.Session) progress ready with
        | [ SuccessNotification value ] -> Assert.Contains("disarmed", value.Message)
        | _ -> failwith "Expected a connection success notification"

        Assert.Empty(ControllerNotifications.transition (SessionChanged ready.Session) ready ready)

    [<Fact>]
    let ``camera task and startup errors are reported with credentials redacted`` () =
        let before = initial ()

        let failed =
            { before with
                Video = VideoFailed "Camera stream ended" }

        Assert.Single(ControllerNotifications.transition (VideoChanged failed.Video) before failed)
        |> ignore

        let taskFailed =
            { before with
                Workspace =
                    { before.Workspace with
                        Status = WorkspaceAttention "Task rejected" } }

        match ControllerNotifications.transition (Work(TaskClock 123L)) before taskFailed with
        | [ ErrorNotification value ] -> Assert.Equal(Some TasksPage, value.Page)
        | _ -> failwith "Expected a task failure notification"

        let startup =
            { before with
                Error = Some("Could not load " + before.Secrets.Password) }

        match ControllerNotifications.initial startup with
        | [ ErrorNotification value ] ->
            Assert.DoesNotContain(before.Secrets.Password, value.Message)
            Assert.Contains("<redacted>", value.Message)
        | _ -> failwith "Expected a redacted startup error"

    [<Fact>]
    let ``preparation rejection notifies across pages once and a new failed attempt notifies again`` () =
        let model = TaskFixtures.ready ReviewInference

        let preparing =
            { model with
                Workspace =
                    { model.Workspace with
                        Page = ManualPage
                        Preparation =
                            { Preparation.empty with
                                Stage = PlanningPreparation RaiseToCarry
                                Supported = Some true } } }

        let reason =
            "No validated compact preparation route. SDK torso/arm collision check rejected the preparation route"

        let reply =
            System.Text.Json.JsonSerializer.Serialize
                {| carry_policy = "forward_fold_v1"
                   kind = "task_preparation"
                   supported = true
                   carry_available = false
                   stage = "interrupted"
                   message = reason |}

        let failed, effects = PreparationState.feedback reply preparing
        Assert.Empty effects
        Assert.Equal(PreparationInterrupted, failed.Workspace.Preparation.Stage)

        match ControllerNotifications.transition (Work(TaskClock 1L)) preparing failed with
        | [ ErrorNotification value ] ->
            Assert.Equal("Preparation stopped", value.Title)
            Assert.Equal(reason, value.Message)
            Assert.Equal(Some TasksPage, value.Page)
        | _ -> failwith "A rejected preparation route must notify even outside Tasks"

        let unchanged, _ = PreparationState.feedback reply failed
        Assert.Empty(ControllerNotifications.transition (Work(TaskClock 2L)) failed unchanged)
        Assert.Empty(ControllerNotifications.transition (ControlsSampled(failed.Runtime, failed.Arms)) failed failed)
        let retry, _ = PreparationState.update PlanCompactRaise failed
        Assert.Equal(PlanningPreparation RaiseToCarry, retry.Workspace.Preparation.Stage)
        let rejectedAgain, _ = PreparationState.feedback reply retry

        Assert.Single(ControllerNotifications.transition (Work(TaskClock 3L)) retry rejectedAgain)
        |> ignore

        let reset, _ = PreparationState.update CancelPreparation failed
        Assert.Empty(ControllerNotifications.transition (Work(Preparation CancelPreparation)) failed reset)
        Assert.Empty(ControllerNotifications.initial reset)

    [<Fact>]
    let ``local preparation rejections and transport failures notify without waiting for robot feedback`` () =
        let before = initial ()
        let rejected, effects = PreparationState.update PlanCompactRaise before
        Assert.Empty effects
        let message = Work(Preparation PlanCompactRaise)

        match ControllerNotifications.transition message before rejected with
        | [ ErrorNotification value ] ->
            Assert.Equal("Preparation action failed", value.Title)
            Assert.Equal(Some TasksPage, value.Page)
        | _ -> failwith "A local preparation rejection must notify"

        let retry, _ = PreparationState.update PlanCompactRaise rejected

        Assert.Single(ControllerNotifications.transition message rejected retry)
        |> ignore

        Assert.Empty(ControllerNotifications.transition (Work(TaskClock 1L)) retry retry)

        let transport =
            PreparationTransportFinished(Error "Preparation command was not delivered")

        let failed, _ = PreparationState.update transport before

        match ControllerNotifications.transition (Work(Preparation transport)) before failed with
        | [ ErrorNotification value ] -> Assert.Equal("Preparation command was not delivered", value.Message)
        | _ -> failwith "A preparation transport failure must notify"

    [<Fact>]
    let ``preparation negotiation timeout notifies and progress remains quiet`` () =
        let model = TaskFixtures.ready ReviewInference
        let before, _ = PreparationState.update CheckPreparationSupport model
        Assert.Empty(ControllerNotifications.transition (Work(Preparation CheckPreparationSupport)) model before)

        let expired =
            { before with
                Workspace =
                    { before.Workspace with
                        Preparation =
                            { before.Workspace.Preparation with
                                Support =
                                    SupportChecking(
                                        model.Arms.Telemetry.Value.Generation,
                                        System.Diagnostics.Stopwatch.GetTimestamp()
                                        - 9L * System.Diagnostics.Stopwatch.Frequency
                                    ) } } }

        let failed, _ = PreparationState.synchronizeSupport expired

        match ControllerNotifications.transition (Work(TaskClock 1L)) expired failed with
        | [ ErrorNotification value ] -> Assert.Equal("Preparation unavailable", value.Title)
        | _ -> failwith "A timed-out preparation negotiation must notify"

        Assert.Empty(ControllerNotifications.transition (Work(TaskClock 2L)) failed failed)

    [<Fact>]
    let ``preparation notification redacts credentials and accepted work clears local rejection`` () =
        let before = initial ()
        let reason = "Could not deliver " + before.Secrets.Password
        let message = PreparationTransportFinished(Error reason)
        let failed, _ = PreparationState.update message before

        match ControllerNotifications.transition (Work(Preparation message)) before failed with
        | [ ErrorNotification value ] ->
            Assert.DoesNotContain(before.Secrets.Password, value.Message)
            Assert.Contains("<redacted>", value.Message)
        | _ -> failwith "Expected one redacted preparation notification"

        let connected =
            { failed with
                Session = Connected None
                Arms = (TaskFixtures.ready ReviewInference).Arms }

        let checking, _ = PreparationState.update CheckPreparationSupport connected
        Assert.Empty(ControllerNotifications.initial checking)

    [<Fact>]
    let ``missing table footprint notification leads to Setup and accepts existing height`` () =
        let before = TaskFixtures.ready ReviewInference

        let before =
            { before with
                Policy =
                    { before.Policy with
                        TableHeight = "0.762"
                        TableFootprint = "" } }

        let rejected, _ = TaskState.update StartTaskFlow before

        match ControllerNotifications.transition (Work StartTaskFlow) before rejected with
        | [ ErrorNotification notice ] ->
            Assert.Equal(Some SetupPage, notice.Page)
            Assert.Contains("Table height is set", notice.Message)
            Assert.False notice.PoseControls
        | _ -> failwith "Expected the missing-footprint notification"


    [<Fact>]
    let ``task snapshot failures surface as actionable notifications`` () =
        let before = TaskFixtures.started ReviewInference
        let run = before.Workspace.Run.Value

        let reason =
            "Camera snapshot transfer expired (5.010 s; limit 5 s); capture fresh views"

        let raw =
            System.Text.Json.JsonSerializer.Serialize
                {| kind = "task_failed"
                   run_id = string run.Id
                   reason = reason |}

        let after, _ = TaskState.update (TaskWireReceived raw) before
        Assert.True after.Workspace.Run.IsNone

        let notices =
            ControllerNotifications.transition (Work(TaskWireReceived raw)) before after

        Assert.Contains(
            notices,
            function
            | ErrorNotification value -> value.Title = "Task needs attention" && value.Message = reason
            | _ -> false
        )
