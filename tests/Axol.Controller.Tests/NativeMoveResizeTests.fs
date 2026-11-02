namespace Axol.Controller.Tests

open System
open System.Diagnostics
open System.Runtime.InteropServices
open System.Threading
open System.Threading.Tasks
open Axol.Client
open Axol.Controller
open Xunit

module private NativeMovePump =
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

    [<DllImport("user32.dll", EntryPoint = "PeekMessageW")>]
    extern bool Peek(Message& message, nativeint window, uint32 first, uint32 last, uint32 remove)

    [<DllImport("user32.dll", EntryPoint = "DispatchMessageW")>]
    extern nativeint Dispatch(Message& message)

    [<DllImport("user32.dll", EntryPoint = "PostThreadMessageW", SetLastError = true)>]
    extern bool Post(uint32 thread, uint32 message, unativeint parameter, nativeint data)

    [<DllImport("kernel32.dll")>]
    extern uint32 GetCurrentThreadId()

    let pump (feed: NativeMoveResizeFeed) milliseconds =
        let watch = Stopwatch.StartNew()

        while watch.Elapsed.TotalMilliseconds < float milliseconds do
            let mutable message = Unchecked.defaultof<Message>

            while Peek(&message, 0n, 0u, 0u, 1u) do
                if message.Kind = 0x0113u then
                    feed.OnTimer(message.Window, message.Parameter) |> ignore
                else
                    Dispatch(&message) |> ignore

            Thread.Sleep 2

    let onOwnedThread action =
        let result =
            TaskCompletionSource<unit>(TaskCreationOptions.RunContinuationsAsynchronously)

        let thread =
            Thread(
                ThreadStart(fun () ->
                    try
                        action ()
                        result.SetResult()
                    with error ->
                        result.SetException error)
            )

        thread.IsBackground <- true
        thread.SetApartmentState ApartmentState.STA
        thread.Start()
        result.Task.WaitAsync(TimeSpan.FromSeconds 6.).GetAwaiter().GetResult()

module NativeMoveResizeTests =
    [<Fact>]
    let ``native move pulses only capture arms and suspend wheels once`` () =
        let state, effects =
            MoveResizeAuthority.update MoveResizeAuthority.Begin MoveResizeAuthority.Idle

        Assert.Equal(MoveResizeAuthority.Tracking, state)

        Assert.Equal<MoveResizeAuthority.Effect list>(
            [ MoveResizeAuthority.SuspendWheels; MoveResizeAuthority.CaptureArms ],
            effects
        )

        let next, pulse = MoveResizeAuthority.update MoveResizeAuthority.Pulse state
        Assert.Equal(state, next)
        Assert.Equal<MoveResizeAuthority.Effect list>([ MoveResizeAuthority.CaptureArms ], pulse)

    [<Fact>]
    let ``native stop stays revoked until interaction ends`` () =
        let state, stop =
            MoveResizeAuthority.update MoveResizeAuthority.Stop MoveResizeAuthority.Tracking

        Assert.Equal(MoveResizeAuthority.Revoked, state)
        Assert.Equal<MoveResizeAuthority.Effect list>([ MoveResizeAuthority.StopArms ], stop)

        for signal in
            [ MoveResizeAuthority.Pulse
              MoveResizeAuthority.Begin
              MoveResizeAuthority.Stop ] do
            let next, effects = MoveResizeAuthority.update signal state
            Assert.Equal(state, next)
            Assert.Empty effects

        let ended, effects = MoveResizeAuthority.update MoveResizeAuthority.End state
        Assert.Equal(MoveResizeAuthority.Idle, ended)
        Assert.Empty effects

    [<Fact>]
    let ``native UI loop captures stay fresh without Avalonia jobs but a blocked thread expires`` () =
        NativeMovePump.onOwnedThread (fun () ->
            let captures = ResizeArray<int64>()
            let threads = ResizeArray<int>()
            let mutable wheelStops = 0
            let mutable armStops = 0

            use feed =
                new NativeMoveResizeFeed(
                    (fun () -> wheelStops <- wheelStops + 1),
                    (fun () ->
                        captures.Add(Stopwatch.GetTimestamp())
                        threads.Add Environment.CurrentManagedThreadId),
                    (fun () -> armStops <- armStops + 1)
                )

            feed.Begin(0n)
            NativeMovePump.pump feed 700
            Assert.Equal(1, wheelStops)
            Assert.Equal(0, armStops)
            Assert.True(captures.Count >= 10, sprintf "Only %d native captures" captures.Count)
            Assert.All(threads, fun value -> Assert.Equal(Environment.CurrentManagedThreadId, value))

            let latest =
                { CanMove = true
                  CapturedAt = captures[captures.Count - 1] }

            Assert.True(ArmAuthority.fresh (Stopwatch.GetTimestamp()) latest)
            Thread.Sleep 140
            Assert.False(ArmAuthority.fresh (Stopwatch.GetTimestamp()) latest)
            feed.End()
            let count = captures.Count
            NativeMovePump.pump feed 120
            Assert.Equal(count, captures.Count))

    [<Theory>]
    [<InlineData(0x1B)>]
    [<InlineData(0x20)>]
    let ``native modal loop retains Escape and Space Stop`` key =
        NativeMovePump.onOwnedThread (fun () ->
            let mutable armStops = 0
            let mutable captures = 0

            use feed =
                new NativeMoveResizeFeed(
                    ignore,
                    (fun () -> captures <- captures + 1),
                    (fun () -> armStops <- armStops + 1)
                )

            feed.Begin(0n)
            NativeMovePump.pump feed 100
            Assert.True(NativeMovePump.Post(NativeMovePump.GetCurrentThreadId(), 0x0100u, unativeint key, 0n))
            NativeMovePump.pump feed 100
            Assert.Equal(1, armStops)
            let count = captures
            NativeMovePump.pump feed 100
            Assert.Equal(count, captures))
