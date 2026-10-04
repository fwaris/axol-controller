namespace Axol.Controller

open System
open System.Diagnostics
open System.Runtime.InteropServices
open Avalonia
open Avalonia.Controls
open Avalonia.Controls.ApplicationLifetimes
open Avalonia.FuncUI.Elmish
open Avalonia.FuncUI.Hosts
open Avalonia.Input
open Avalonia.Interactivity
open Avalonia.Themes.Fluent
open Avalonia.Styling
open Avalonia.Threading
open Axol.Client
open Elmish

module Keyboard =
    let driveKey =
        function
        | Key.W -> Some DriveKey.Forward
        | Key.S -> Some DriveKey.Backward
        | Key.A -> Some DriveKey.Left
        | Key.D -> Some DriveKey.Right
        | Key.Q -> Some DriveKey.Counterclockwise
        | Key.E -> Some DriveKey.Clockwise
        | Key.LeftShift
        | Key.RightShift -> Some DriveKey.Deadman
        | _ -> None

module private PhysicalKeyboard =
    [<DllImport("user32.dll")>]
    extern int16 GetAsyncKeyState(int virtualKey)

    let allReleased () =
        [ 0x57; 0x53; 0x41; 0x44; 0x51; 0x45; 0xA0; 0xA1; 0x20 ]
        |> List.forall (fun key -> (int (GetAsyncKeyState key) &&& 0x8000) = 0)

type MainWindow(?settingsRepository: SettingsRepository) as this =
    inherit HostWindow()
    let runtime = new ControllerRuntime()
    let repository = defaultArg settingsRepository (SettingsRepository.Default())

    let simulation =
        if Environment.GetEnvironmentVariable "AXOL_MODE" = "simulation" then
            Some(
                Uri(
                    Environment.GetEnvironmentVariable "AXOL_ENDPOINT"
                    |> Option.ofObj
                    |> Option.defaultValue "ws://127.0.0.1:8766/control"
                )
            )
        else
            None

    let connection =
        ManagedConnection(
            runtime,
            (fun settings secrets progress -> SshRobotSession(settings, secrets, progress)),
            simulation
        )

    let timer = DispatcherTimer(Interval = TimeSpan.FromMilliseconds 20.0)
    let mutable pressed: Set<Key> = Set.empty
    let mutable dispatch: (Msg -> unit) option = None
    let mutable closing = false
    let mutable closeApproved = false

    let context () =
        let editing =
            this.FocusManager
            |> Option.ofObj
            |> Option.bind (fun manager -> manager.GetFocusedElement() |> Option.ofObj)
            |> Option.exists (fun element -> element :? TextBox)

        { Active = this.IsActive
          Minimized = this.WindowState = WindowState.Minimized
          EditingText = editing }

    let stop () =
        pressed <- Set.empty
        runtime.Stop()

    let capture () =
        let allowed = ControllerPolicy.canDrive (context ())

        if not allowed then
            pressed <- Set.empty

        runtime.SubmitInput
            { Keys = pressed |> Set.toList |> List.choose Keyboard.driveKey |> Set.ofList
              CanDrive = allowed
              CapturedAt = Stopwatch.GetTimestamp() }

    do
        this.Title <- "Axol · Jelly manual controller"
        this.Width <- 760.0
        this.Height <- 790.0
        this.MinWidth <- 650.0
        this.MinHeight <- 730.0
        timer.Tick.Add(fun _ -> capture ())

        this.AddHandler(
            InputElement.KeyDownEvent,
            EventHandler<KeyEventArgs>(fun _ args ->
                if ControllerPolicy.canDrive (context ()) then
                    match args.Key, Keyboard.driveKey args.Key with
                    | Key.Space, _ ->
                        stop ()
                        args.Handled <- true
                    | _, Some _ ->
                        pressed <- Set.add args.Key pressed
                        capture ()
                        args.Handled <- true
                    | _ -> ()),
            RoutingStrategies.Tunnel
        )

        this.AddHandler(
            InputElement.KeyUpEvent,
            EventHandler<KeyEventArgs>(fun _ args ->
                if Keyboard.driveKey args.Key |> Option.isSome then
                    pressed <- Set.remove args.Key pressed
                    capture ()
                    args.Handled <- true
                elif args.Key = Key.Space && ControllerPolicy.canDrive (context ()) then
                    args.Handled <- true),
            RoutingStrategies.Tunnel
        )

        this.Deactivated.Add(fun _ -> stop ())

        this.GotFocus.Add(fun _ ->
            if (context ()).EditingText then
                stop ())

        this.Closing.Add(fun args ->
            if not closeApproved then
                args.Cancel <- true

                if not closing then
                    closing <- true
                    timer.Stop()
                    stop ()

                    async {
                        do! connection.DisconnectAsync() |> Async.AwaitTask

                        Dispatcher.UIThread.Post(
                            Action(fun () ->
                                closeApproved <- true
                                this.Close())
                        )
                    }
                    |> Async.StartImmediate)

        this.Closed.Add(fun _ ->
            timer.Stop()
            (runtime :> IDisposable).Dispose())

        runtime.Changed.Add(fun value ->
            Dispatcher.UIThread.Post(
                Action(fun () -> dispatch |> Option.iter (fun send -> send (RuntimeChanged value)))
            ))

        connection.Changed.Add(fun value ->
            Dispatcher.UIThread.Post(
                Action(fun () -> dispatch |> Option.iter (fun send -> send (SessionChanged value)))
            ))

        let view model send =
            let handle message =
                match message with
                | Arm when not (PhysicalKeyboard.allReleased ()) ->
                    send (InputRejected "Release all drive keys, Shift, and Space before arming.")
                | Arm ->
                    capture ()
                    send Arm
                | Stop
                | Disconnect ->
                    pressed <- Set.empty
                    send message
                | _ -> send message

            dispatch <- Some handle
            ControllerView.view model handle

        Program.mkProgram
            (ControllerEffects.initialize repository connection.Simulation)
            (ControllerEffects.update runtime connection repository)
            view
        |> Program.withHost this
        |> Program.run

        timer.Start()

type App() =
    inherit Application()

    override this.Initialize() =
        this.RequestedThemeVariant <- ThemeVariant.Dark
        this.Styles.Add(FluentTheme())

    override this.OnFrameworkInitializationCompleted() =
        match this.ApplicationLifetime with
        | :? IClassicDesktopStyleApplicationLifetime as desktop -> desktop.MainWindow <- MainWindow()
        | _ -> ()

        base.OnFrameworkInitializationCompleted()

module Program =
    [<EntryPoint; STAThread>]
    let main args =
        AppBuilder.Configure<App>().UsePlatformDetect().StartWithClassicDesktopLifetime(args)
