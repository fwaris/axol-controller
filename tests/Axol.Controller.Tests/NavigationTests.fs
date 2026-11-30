namespace Axol.Controller.Tests

open System
open System.Diagnostics
open Axol.Client
open Axol.Controller
open Xunit

module NavigationTests =
    let fixture () =
        let pose = ArmPose.ofValues (List.replicate 14 0.)

        let saved =
            { Id = Guid.NewGuid()
              Name = "Navigation camera pose"
              RobotHost = "axol"
              ModelId = String.replicate 64 "a"
              Pose = pose }

        let arms: ArmTelemetry =
            { Generation = Guid.NewGuid()
              Epoch = 1L
              Phase = HoldingArms
              Enabled = true
              ModeActive = true
              Measured = pose
              Target = pose
              CapturedAt = Stopwatch.GetTimestamp()
              ModelId = saved.ModelId
              Simulation = false
              Plan = None
              Fault = None
              Reason = "Target reached"
              LowestParts = None
              MaxErrorRadians = 0. }

        let robot: RobotStatus =
            { Generation = Guid.NewGuid()
              Epoch = 1L
              Armed = false
              Enabled = true
              Requested = JellyMotion.zero
              Lift = None
              Parked = true
              Fault = None
              Simulation = false
              Reason = "Stopped" }

        let model =
            { ControllerState.init ConnectionSettings.defaults (LoginSecrets("", "")) false None with
                Session = Connected None
                Arms = ArmsConnected arms
                ClearWorkspace = true
                Runtime =
                    { Connection = ConnectionState.Connected
                      Robot = Some robot
                      Error = None }
                ArmWorkspace =
                    { Chat = ArmChatSettings.defaults
                      Poses = [ saved ] }
                Navigation =
                    { Navigation.empty with
                        SelectedPose = Some saved.Id
                        Destination = "Next doorway" } }

        model, saved, arms

    let held () =
        let model, pose, arms = fixture ()

        { model with
            Arms =
                ArmsConnected
                    { arms with
                        Phase = NavigationHoldingArms }
            Navigation =
                { model.Navigation with
                    Stage = ReadyForObservation
                    HeldPose = Some pose } },
        pose,
        arms

    let target () =
        { Frame =
            { Session = Guid.NewGuid()
              SourceId = Guid.NewGuid()
              Slot = LeftWrist
              Sequence = 17L
              Width = 320
              Height = 240
              ReceivedAt = Stopwatch.GetTimestamp()
              Jpeg = [| 0xffuy; 0xd8uy; 0xffuy; 0xd9uy |]
              Bgra = None }
          X = 0.5
          Y = 0.4 }

    let reviewed () =
        let model, pose, arms = held ()
        let target = target ()
        let picked, _ = ControllerState.update (NavigationTargetPicked target) model
        let observing, effects = ControllerState.update ObserveNavigation picked

        let id =
            match observing.Navigation.Stage with
            | ObservingNavigation id -> id
            | _ -> failwith "Expected observing"

        Assert.Contains(
            effects,
            fun effect ->
                match effect with
                | InterpretNavigation _ -> true
                | _ -> false
        )

        let reviewed, _ =
            ControllerState.update
                (NavigationObserved(
                    id,
                    arms.Generation,
                    target,
                    Ok(RecommendNavigationStep(ForwardStep, "Doorway visible ahead"))
                ))
                observing

        reviewed, pose, arms

    [<Fact>]
    let ``preparation only plans and navigation requires reached pose and confirmation`` () =
        let model, pose, arms = fixture ()
        let prepared, effects = ControllerState.update PrepareNavigation model
        Assert.Equal(PreparingNavigation pose, prepared.Navigation.Stage)
        Assert.Contains(SendArmCommand(PlanArmAction(MoveToSavedPose pose)), effects)

        Assert.DoesNotContain(
            effects,
            fun effect ->
                match effect with
                | ExecuteNavigationStep _
                | ArmWheels -> true
                | _ -> false
        )

        let reached, _ =
            ControllerState.update (ControlsSampled(model.Runtime, ArmsConnected arms)) prepared

        Assert.Equal(NavigationPosePrepared pose, reached.Navigation.Stage)
        let denied, effects = ControllerState.update EnterNavigation reached
        Assert.Empty effects
        Assert.True denied.Error.IsSome
        let confirmed, _ = ControllerState.update (NavigationClearanceChanged true) reached
        let entering, effects = ControllerState.update EnterNavigation confirmed
        Assert.Equal(EnteringNavigation pose, entering.Navigation.Stage)
        Assert.Equal<ControllerEffect list>([ SendArmCommand(EnterNavigationHold pose) ], effects)

    [<Fact>]
    let ``review creates no movement and every step requires renewed clearance`` () =
        let model, _, _ = reviewed ()
        Assert.False model.Navigation.ClearanceConfirmed
        let rejected, effects = ControllerState.update StartNavigationStep model
        Assert.Empty effects
        Assert.True rejected.Error.IsSome
        let approved, _ = ControllerState.update (NavigationClearanceChanged true) model
        let starting, effects = ControllerState.update StartNavigationStep approved

        Assert.True(
            match starting.Navigation.Stage with
            | StartingNavigation _ -> true
            | _ -> false
        )
        // Approval cannot be reused because Starting is not Reviewing.
        Assert.True starting.Navigation.ClearanceConfirmed

        Assert.Contains(
            effects,
            fun effect ->
                match effect with
                | ExecuteNavigationStep _ -> true
                | _ -> false
        )

        let _, repeated = ControllerState.update StartNavigationStep starting
        Assert.Empty repeated

    [<Fact>]
    let ``focus loss cancels proposal and ignores late inference without releasing idle hold`` () =
        let model, _, _ = reviewed ()
        let next, _ = ControllerState.update (ControlStopObserved WindowDeactivated) model
        Assert.Equal(ReadyForObservation, next.Navigation.Stage)
        Assert.True next.Navigation.HeldPose.IsSome
        Assert.True next.Navigation.Target.IsNone
        Assert.False next.Navigation.ClearanceConfirmed

        let reply, effects =
            ControllerState.update
                (NavigationObserved(
                    Guid.NewGuid(),
                    Guid.NewGuid(),
                    target (),
                    Ok(RecommendNavigationStep(ForwardStep, "late"))
                ))
                next

        Assert.Equal(next.Navigation, reply.Navigation)
        Assert.Empty effects

    [<Fact>]
    let ``disconnect and stop require preparation again`` () =
        for message in [ Stop; Disconnect; SessionChanged SessionSnapshot.offline ] do
            let model, _, _ = reviewed ()
            let next, _ = ControllerState.update message model
            Assert.True next.Navigation.HeldPose.IsNone
            Assert.Equal(NavigationStopped, next.Navigation.Stage)

    [<Fact>]
    let ``expired review cannot start`` () =
        let model, _, _ = reviewed ()

        let proposal =
            match model.Navigation.Stage with
            | ReviewingNavigation p -> p
            | _ -> failwith "Expected proposal"

        let expired =
            { proposal with
                Step =
                    { proposal.Step with
                        ObservedAt = Stopwatch.GetTimestamp() - 6L * Stopwatch.Frequency } }

        let model =
            { model with
                Navigation =
                    { model.Navigation with
                        Stage = ReviewingNavigation expired
                        ClearanceConfirmed = true } }

        let next, effects = ControllerState.update StartNavigationStep model
        Assert.Empty effects
        Assert.True next.Error.IsSome

    [<Fact>]
    let ``step completion requires a newer frame and another observation`` () =
        let model, _, _ = reviewed ()
        let approved, _ = ControllerState.update (NavigationClearanceChanged true) model
        let starting, _ = ControllerState.update StartNavigationStep approved

        let robot =
            { model.Runtime.Robot.Value with
                Epoch = model.Runtime.Robot.Value.Epoch + 1L
                Reason = "Navigation step completed; new observation and review required" }

        let doneModel, effects =
            ControllerState.update
                (ControlsSampled(
                    { model.Runtime with
                        Robot = Some robot },
                    model.Arms
                ))
                starting

        Assert.Empty effects
        Assert.Equal(ReadyForObservation, doneModel.Navigation.Stage)
        Assert.False doneModel.Navigation.ClearanceConfirmed

        let old =
            match model.Navigation.Stage with
            | ReviewingNavigation p -> p.Target
            | _ -> failwith "Expected proposal"

        let denied, _ = ControllerState.update (NavigationTargetPicked old) doneModel
        Assert.True denied.Navigation.Target.IsNone

    [<Fact>]
    let ``arm hold loss stops wheels and revokes navigation`` () =
        let model, _, arms = reviewed ()

        let next, effects =
            ControllerState.update (ControlsSampled(model.Runtime, ArmsConnected arms)) model

        Assert.True next.Navigation.HeldPose.IsNone
        Assert.Contains(StopWheels, effects)

    [<Theory>]
    [<InlineData("{\"status\":\"ready\",\"action\":\"reverse\",\"explanation\":\"bad\"}")>]
    [<InlineData("{\"status\":\"ready\",\"action\":\"forward\",\"explanation\":\"bad\",\"speed\":1}")>]
    [<InlineData("{\"status\":\"stop\",\"action\":\"forward\",\"explanation\":\"bad\"}")>]
    [<InlineData("not json")>]
    let ``navigation schema rejects invented commands and motor parameters`` raw =
        Assert.True(Navigation.parse raw |> Result.isError)

    [<Fact>]
    let ``navigation prompt binds target and describes RGB limitations`` () =
        let request = Navigation.prompt "Doorway" (target ())
        Assert.Contains("two seven-joint arms", request)
        Assert.Contains("RGB does not measure clearance", request)
        Assert.Contains("operator confirms room entry", request)
        Assert.Contains("x=0.5000", request)

    [<Fact>]
    let ``typed navigation wire supplies no model motor values`` () =
        let model, _, _ = reviewed ()

        let p =
            match model.Navigation.Stage with
            | ReviewingNavigation p -> p
            | _ -> failwith "Expected proposal"

        let input =
            { InputSnapshot.empty with
                CanDrive = true
                CapturedAt = Stopwatch.GetTimestamp() }

        let bytes =
            Protocol.encode model.Runtime.Robot.Value 12L (ControlCommand.NavigationStart(p.Step, input))

        use json = Text.Json.JsonDocument.Parse bytes
        Assert.Equal("navigation_start", json.RootElement.GetProperty("kind").GetString())
        Assert.Equal("forward", json.RootElement.GetProperty("action").GetString())
        Assert.Equal(p.Step.CameraSequence, json.RootElement.GetProperty("camera_sequence").GetInt64())
        Assert.False(json.RootElement.TryGetProperty("forward") |> fst)

    [<Fact>]
    let ``inference timeout stops without a proposal and fresh selection permits retry`` () =
        let model, _, arms = held ()
        let selected = target ()
        let picked, _ = ControllerState.update (NavigationTargetPicked selected) model
        let observing, _ = ControllerState.update ObserveNavigation picked

        let id =
            match observing.Navigation.Stage with
            | ObservingNavigation id -> id
            | _ -> failwith "Expected observation"

        let failed, effects =
            ControllerState.update
                (NavigationObserved(id, arms.Generation, selected, Error "Cosmos navigation failed: inference timeout"))
                observing

        Assert.Equal(NavigationFault "Cosmos navigation failed: inference timeout", failed.Navigation.Stage)
        Assert.Contains(StopWheels, effects)
        let _, startEffects = ControllerState.update StartNavigationStep failed
        Assert.Empty startEffects
        Assert.Contains("timeout", String.concat " " failed.Navigation.History)
        let retry, _ = ControllerState.update (NavigationTargetPicked(target ())) failed
        Assert.Equal(ReadyForObservation, retry.Navigation.Stage)

    [<Fact>]
    let ``stale camera frame cannot become an observation`` () =
        let model, _, _ = held ()
        let selected = target ()

        let old =
            { selected with
                Frame =
                    { selected.Frame with
                        ReceivedAt = Stopwatch.GetTimestamp() - Stopwatch.Frequency } }

        let rejected, _ = ControllerState.update (NavigationTargetPicked old) model
        Assert.True rejected.Navigation.Target.IsNone
        let _, effects = ControllerState.update ObserveNavigation rejected
        Assert.Empty effects

    [<Fact>]
    let ``clarification and stop responses never expose startable motion`` () =
        for reply in
            [ NavigationClarification "Target is ambiguous"
              NavigationStop "View is obscured" ] do
            let model, _, arms = held ()
            let selected = target ()
            let picked, _ = ControllerState.update (NavigationTargetPicked selected) model
            let observing, _ = ControllerState.update ObserveNavigation picked

            let id =
                match observing.Navigation.Stage with
                | ObservingNavigation id -> id
                | _ -> failwith "Expected observation"

            let resolved, effects =
                ControllerState.update (NavigationObserved(id, arms.Generation, selected, Ok reply)) observing

            Assert.Equal(ReadyForObservation, resolved.Navigation.Stage)
            Assert.True resolved.Navigation.Target.IsNone
            Assert.Contains(StopWheels, effects)
            let _, starts = ControllerState.update StartNavigationStep resolved
            Assert.Empty starts
