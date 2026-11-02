namespace Axol.Controller

open System
open System.Runtime.InteropServices

module MoveResizeAuthority =
    type State =
        | Idle
        | Tracking
        | Revoked

    type Signal =
        | Begin
        | Pulse
        | Stop
        | End

    type Effect =
        | SuspendWheels
        | CaptureArms
        | StopArms

    let update signal state =
        match signal, state with
        | Begin, Idle -> Tracking, [ SuspendWheels; CaptureArms ]
        | Pulse, Tracking -> Tracking, [ CaptureArms ]
        | Stop, Tracking -> Revoked, [ StopArms ]
        | End, _ -> Idle, []
        | _ -> state, []

module private NativeMoveMessages =
    [<Struct; StructLayout(LayoutKind.Sequential)>]
    type Message =
        val mutable Window: nativeint
        val mutable Kind: uint32
        val mutable Parameter: unativeint
        val mutable Data: nativeint
        val mutable Time: uint32
        val mutable X: int
        val mutable Y: int
        val mutable Private: uint32

    [<UnmanagedFunctionPointer(CallingConvention.Winapi)>]
    type KeyboardProc = delegate of int * nativeint * nativeint -> nativeint

    [<DllImport("user32.dll", SetLastError = true)>]
    extern unativeint SetTimer(nativeint window, unativeint id, uint32 interval, nativeint callback)

    [<DllImport("user32.dll")>]
    extern bool KillTimer(nativeint window, unativeint id)

    [<DllImport("user32.dll", EntryPoint = "SetWindowsHookExW", SetLastError = true)>]
    extern nativeint SetWindowsHookEx(int kind, KeyboardProc callback, nativeint instance, uint32 thread)

    [<DllImport("user32.dll")>]
    extern bool UnhookWindowsHookEx(nativeint hook)

    [<DllImport("user32.dll")>]
    extern nativeint CallNextHookEx(nativeint hook, int code, nativeint key, nativeint flags)

    [<DllImport("kernel32.dll")>]
    extern uint32 GetCurrentThreadId()

/// Fresh arm-only captures from the native UI message loop during window dragging.
/// There is no background timestamp refresh: a blocked UI still expires at 100 ms.
type NativeMoveResizeFeed(suspendWheels: unit -> unit, captureArms: unit -> unit, stopArms: unit -> unit) =
    let owner =
        if OperatingSystem.IsWindows() then
            NativeMoveMessages.GetCurrentThreadId()
        else
            0u

    let mutable state = MoveResizeAuthority.Idle
    let mutable timer = 0un
    let mutable window = 0n
    let mutable keyboard = 0n

    let apply signal =
        let next, effects = MoveResizeAuthority.update signal state
        state <- next

        for effect in effects do
            match effect with
            | MoveResizeAuthority.SuspendWheels -> suspendWheels ()
            | MoveResizeAuthority.CaptureArms -> captureArms ()
            | MoveResizeAuthority.StopArms -> stopArms ()

    let fail () =
        state <- MoveResizeAuthority.Revoked
        stopArms ()

    // Observe this UI thread's queue before the native move loop consumes keys.
    let keys =
        NativeMoveMessages.KeyboardProc(fun code removed pointer ->
            if code = 0 && removed = 1n && pointer <> 0n then
                try
                    let message =
                        Marshal.PtrToStructure(pointer, typeof<NativeMoveMessages.Message>)
                        |> Option.ofObj
                        |> Option.map unbox<NativeMoveMessages.Message>
                        |> Option.defaultWith (fun () -> invalidOp "Missing native UI message")

                    if
                        (message.Kind = 0x0100u || message.Kind = 0x0104u)
                        && (message.Parameter = 0x1Bun || message.Parameter = 0x20un)
                    then
                        apply MoveResizeAuthority.Stop
                with _ ->
                    fail ()

            NativeMoveMessages.CallNextHookEx(0n, code, removed, pointer))

    let finish () =
        apply MoveResizeAuthority.End

        if timer <> 0un then
            NativeMoveMessages.KillTimer(window, timer) |> ignore
            timer <- 0un

        if keyboard <> 0n then
            NativeMoveMessages.UnhookWindowsHookEx keyboard |> ignore
            keyboard <- 0n

    member _.Begin(handle: nativeint) =
        if OperatingSystem.IsWindows() && state = MoveResizeAuthority.Idle then
            if NativeMoveMessages.GetCurrentThreadId() <> owner then
                invalidOp "Native move capture must run on its UI thread"

            window <- handle
            keyboard <- NativeMoveMessages.SetWindowsHookEx(3, keys, 0n, owner)
            let requested = if handle = 0n then 0un else 0x41584F4Cun
            let assigned = NativeMoveMessages.SetTimer(handle, requested, 20u, 0n)

            timer <-
                if assigned = 0un || handle = 0n then
                    assigned
                else
                    requested

            if keyboard = 0n || timer = 0un then
                finish ()
                stopArms ()
            else
                try
                    apply MoveResizeAuthority.Begin
                with _ ->
                    fail ()

    member _.OnTimer(handle: nativeint, id: unativeint) =
        if timer <> 0un && handle = window && id = timer then
            if state = MoveResizeAuthority.Tracking then
                try
                    apply MoveResizeAuthority.Pulse
                with _ ->
                    fail ()

            true
        else
            false

    member _.End() = finish ()

    interface IDisposable with
        member _.Dispose() = finish ()
