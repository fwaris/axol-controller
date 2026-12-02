namespace Axol.Controller

open System
open Axol.Client

type NotificationContent =
    { Title: string
      Message: string
      Page: WorkspacePage option
      PoseControls: bool }

type UserNotification =
    | ErrorNotification of NotificationContent
    | WarningNotification of NotificationContent
    | InformationNotification of NotificationContent
    | SuccessNotification of NotificationContent

module ControllerNotifications =
    let private content title message page =
        { Title = title
          Message = message
          Page = page
          PoseControls = title.StartsWith("Preparation", StringComparison.Ordinal) || title = "Arm fault" }

    let private errors (model: Model) =
        [ model.Session.Error
          |> Option.map (fun message -> content "Connection failed" message (Some SetupPage))
          model.Error
          |> Option.map (fun message ->
              match model.Arms with
              | ArmsInspected(reason, _)
              | ArmsOffline reason when reason = message -> content "Arm connection lost" message (Some SetupPage)
              | _ ->
                  let item = content "Action needs attention" message (Some model.Workspace.Page)

                  match model.Operator.Stage with
                  | OperatorProblem reason when reason = message -> { item with PoseControls = true }
                  | _ -> item)
          model.Runtime.Error
          |> Option.map (fun message -> content "Robot connection" message (Some SetupPage))
          model.Runtime.Robot
          |> Option.bind _.Fault
          |> Option.map (fun message -> content "Wheel fault" message (Some ManualPage))
          model.Arms.Telemetry
          |> Option.bind _.Fault
          |> Option.map (fun message -> content "Arm fault" message (Some ManualPage))
          match model.Video with
          | VideoFailed message -> Some(content "Camera connection failed" message (Some SetupPage))
          | _ -> None
          match model.Workspace.Visualization with
          | VisualizationError message -> Some(content "Visualization needs attention" message (Some TasksPage))
          | _ -> None
          match model.Workspace.Status with
          | WorkspaceAttention message ->
              let page =
                  match PolicyTrial.workspace model.Policy with
                  | Error validation when validation = message -> SetupPage
                  | _ -> TasksPage

              Some(content "Task needs attention" message (Some page))
          | _ -> None
          let preparation = model.Workspace.Preparation

          match preparation.Support with
          | SupportUnavailable reason -> Some(content "Preparation unavailable" reason (Some TasksPage))
          | _ -> None

          match preparation.Stage with
          | PreparationInterrupted -> Some(content "Preparation stopped" preparation.Notice (Some TasksPage))
          | PreparationUnsupported -> Some(content "Preparation unavailable" preparation.Notice (Some TasksPage))
          | _ ->
              preparation.Failure
              |> Option.map (fun message -> content "Preparation action failed" message (Some TasksPage))

          match model.Workspace.MotionReady with
          | ServiceUnavailable message -> Some(content "Motion model unavailable" message (Some SetupPage))
          | _ -> None

          match model.Workspace.VerifierReady with
          | ServiceUnavailable message -> Some(content "Completion checker unavailable" message (Some SetupPage))
          | _ -> None ]
        |> List.choose id
        |> List.distinctBy _.Message

    let private redact (models: Model list) notification =
        let clean (value: NotificationContent) =
            let secrets =
                models
                |> List.collect (fun model -> [ model.Secrets.Password; model.Secrets.SudoPassword ])
                |> List.filter (String.IsNullOrEmpty >> not)
                |> List.distinct
                |> List.sortByDescending _.Length

            { value with
                Message =
                    secrets
                    |> List.fold (fun (text: string) secret -> text.Replace(secret, "<redacted>")) value.Message }

        match notification with
        | ErrorNotification value -> ErrorNotification(clean value)
        | WarningNotification value -> WarningNotification(clean value)
        | InformationNotification value -> InformationNotification(clean value)
        | SuccessNotification value -> SuccessNotification(clean value)

    let initial (model: Model) : UserNotification list =
        errors model |> List.map (ErrorNotification >> redact [ model ])

    /// Derive notifications from accepted state transitions, never from every telemetry frame.
    let transition (message: Msg) (before: Model) (after: Model) : UserNotification list =
        let repeatFailure =
            match message with
            | Connect
            | InputRejected _
            | ActionFinished(Error _) -> true
            | _ -> false

        let repeatedPreparationFailure =
            match message with
            | Work(Preparation(ConfirmPreparationEnvelope _ | ConfirmParkedGeometry false | PreparationTransportFinished(Ok()))) ->
                None
            | Work(Preparation _) -> after.Workspace.Preparation.Failure
            | _ -> None

        let previous = errors before |> List.map _.Message |> Set.ofList

        let failures =
            errors after
            |> List.filter (fun item ->
                repeatFailure
                || repeatedPreparationFailure = Some item.Message
                || not (Set.contains item.Message previous))
            |> List.map ErrorNotification

        let notices =
            [ if after.Session.Stage <> before.Session.Stage then
                  match after.Session with
                  | Connecting _ ->
                      InformationNotification(
                          content "Connecting" "Opening the robot connection. Wheels stay disarmed." None
                      )
                  | Connected _ ->
                      SuccessNotification(content "Connected" "Wheels are disarmed. Arm control starts read-only." None)
                  | Disconnected feedback when feedback.Error.IsNone && feedback.HostKey.IsNone ->
                      InformationNotification(content "Disconnected" feedback.Message None)
                  | _ -> ()

              if after.Session.HostKey <> before.Session.HostKey then
                  match after.Session.HostKey with
                  | Some challenge ->
                      WarningNotification(
                          content
                              "Verify the SSH host"
                              $"Verify {challenge.Host}'s fingerprint in Setup before connecting: {challenge.Fingerprint}"
                              (Some SetupPage)
                      )
                  | None -> ()

              if after.Workspace.Status <> before.Workspace.Status then
                  match after.Workspace.Status with
                  | WorkspacePaused
                  | WorkspaceFrozen
                  | WorkspaceAtStart ->
                      InformationNotification(content "Task status" after.Workspace.Notice (Some TasksPage))
                  | HoldUnconfirmed ->
                      WarningNotification(content "Hold unconfirmed" after.Workspace.Notice (Some TasksPage))
                  | _ -> ()

              match message with
              | ClipboardFinished(Ok()) -> SuccessNotification(content "Copied" "Details copied to the clipboard." None)
              | Work(TaskStorageFailed _) ->
                  WarningNotification(content "Could not save history" after.Workspace.Notice (Some TasksPage))
              | Work AddTask when after.Workspace.Notice <> before.Workspace.Notice ->
                  let value = content "Task queue" after.Workspace.Notice (Some TasksPage)

                  if after.Workspace.Cards.Length > before.Workspace.Cards.Length then
                      InformationNotification value
                  else
                      WarningNotification value
              | Work(TaskServicesChecked _) when
                  after.Workspace.MotionReady = ServiceReady
                  && after.Workspace.VerifierReady = ServiceReady
                  && (before.Workspace.MotionReady <> ServiceReady
                      || before.Workspace.VerifierReady <> ServiceReady)
                  ->
                  SuccessNotification(
                      content "Local models ready" "Motion and completion services are available." (Some SetupPage)
                  )
              | _ -> () ]

        failures @ notices |> List.map (redact [ before; after ])
