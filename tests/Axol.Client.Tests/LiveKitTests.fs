namespace Axol.Client.Tests

open System
open System.Text
open Axol.LiveKit
open Xunit
open System.Threading
open System.Threading.Tasks

module LiveKitTests =
    [<Fact>]
    let ``Encoded media data preserves a complete access unit within the existing frame window`` () =
        task {
            Assert.Equal("data_v1", EncodedVideoTransport.wire EncodedDataChannel)
            let channel = LogicalChannel((fun _ _ _ -> Task.CompletedTask), "/stream", ignore)
            let header = Encoding.UTF8.GetBytes "{\"keyframe\":true}"
            let accessUnit = Array.zeroCreate<byte> (4 + header.Length + 200000)
            System.Buffers.Binary.BinaryPrimitives.WriteInt32LittleEndian(accessUnit.AsSpan(0, 4), header.Length)
            Array.Copy(header, 0, accessUnit, 4, header.Length)
            // The camera server allows only two unacknowledged frames.
            channel.Post(true, accessUnit)
            channel.Post(true, accessUnit)

            for _ in 1..2 do
                let! kind, payload = channel.Read CancellationToken.None
                Assert.Equal(System.Net.WebSockets.WebSocketMessageType.Binary, kind)
                Assert.Equal<byte>(accessUnit, payload)
        }

    [<Fact>]
    let ``Authority clock replies keep the latest sequence without dropping motion commands`` () =
        task {
            let channel =
                LogicalChannel((fun _ _ _ -> Task.CompletedTask), "/authority", ignore)

            for sequence in 1..100 do
                channel.Post(false, Encoding.UTF8.GetBytes(string sequence))

            let! _, payload = channel.Read CancellationToken.None
            Assert.Equal("100", Encoding.UTF8.GetString payload)
            let commands = LogicalChannel((fun _ _ _ -> Task.CompletedTask), "/arms", ignore)

            for _ in 1..4 do
                commands.Post(false, [| 1uy |])

            Assert.Throws<ReceiveBacklog>(fun () -> commands.Post(false, [| 2uy |]))
            |> ignore
        }

    [<Fact>]
    let ``Video backlog discards dependent frames until a recovery keyframe`` () =
        task {
            let channel = LogicalChannel((fun _ _ _ -> Task.CompletedTask), "/stream", ignore)

            let packet keyframe =
                let header =
                    Encoding.UTF8.GetBytes(
                        if keyframe then
                            "{\"keyframe\":true}"
                        else
                            "{\"keyframe\":false}"
                    )

                let bytes = Array.zeroCreate<byte> (5 + header.Length)
                System.Buffers.Binary.BinaryPrimitives.WriteInt32LittleEndian(bytes.AsSpan(0, 4), header.Length)
                Array.Copy(header, 0, bytes, 4, header.Length)
                bytes

            let keyframe, delta = packet true, packet false

            for _ in 1..4 do
                channel.Post(true, keyframe)

            channel.Post(true, delta) // A full decoder backlog must not end control.

            for _ in 1..4 do
                let! _ = channel.Read CancellationToken.None
                ()

            channel.Post(true, delta) // Still depends on the discarded frame.
            channel.Post(true, keyframe)
            let! _, payload = channel.Read CancellationToken.None
            Assert.Equal<byte>(keyframe, payload)
        }

    [<Fact>]
    let ``A planner burst retains order with a bounded one MiB inbox`` () =
        task {
            let channel = LogicalChannel((fun _ _ _ -> Task.CompletedTask), "/planner", ignore)

            for index in 0..127 do
                let bytes = Array.create 8192 (byte index)
                channel.Post(true, bytes)

            Assert.Throws<ReceiveBacklog>(fun () -> channel.Post(true, [| 1uy |])) |> ignore

            for index in 0..127 do
                let! _, bytes = channel.Read CancellationToken.None
                Assert.Equal(8192, bytes.Length)
                Assert.Equal(byte index, bytes[0])

            Assert.Throws<InvalidOperationException>(fun () -> channel.Post(true, Array.zeroCreate 8193))
            |> ignore

        }

    [<Fact>]
    let ``Base replies buffered during a stall drain in order including the Stop slot`` () =
        task {
            let control = LogicalChannel((fun _ _ _ -> Task.CompletedTask), "/control", ignore)

            for sequence in 1 .. ControlWindow.Capacity do
                control.Post(false, [| byte sequence |])

            Assert.Throws<ReceiveBacklog>(fun () -> control.Post(false, [| 0uy |]))
            |> ignore

            for sequence in 1 .. ControlWindow.Capacity do
                let! _, bytes = control.Read CancellationToken.None
                Assert.Equal(byte sequence, bytes[0])

            Assert.Throws<InvalidOperationException>(fun () ->
                control.Post(false, Array.zeroCreate (ControlWindow.MaximumReplyBytes + 1)))
            |> ignore
        }

    [<Fact>]
    let ``Large binary planning messages round trip with bounded fragments`` () =
        let stream = Guid.Parse "12345678-1234-1234-1234-123456789abc"
        let bytes = Array.init 100_000 (fun i -> byte (i % 251))
        let packets = Wire.encode stream 42u (StreamData(bytes, true))
        Assert.All(packets, fun packet -> Assert.InRange(packet.Length, 32, 8224))
        Assert.Equal(0x78uy, packets.Head[4]) // Python UUID.bytes_le wire order.

        let _, received =
            packets
            |> List.fold (fun (state, _) packet -> Wire.accept state (Wire.decode packet)) (Wire.empty, None)

        match received with
        | Some(id, StreamData(actual, true)) ->
            Assert.Equal(stream, id)
            Assert.Equal<byte>(bytes, actual)
        | _ -> failwith "Binary message was not reconstructed"

    [<Fact>]
    let ``Truncated reordered and changed fragments cannot reconstruct a plan`` () =
        let packets =
            Wire.encode (Guid.NewGuid()) 10u (StreamData(Array.zeroCreate 20000, true))

        Assert.Throws<InvalidOperationException>(fun () -> Wire.accept Wire.empty (Wire.decode packets[1]) |> ignore)
        |> ignore

        let state, _ = Wire.accept Wire.empty (Wire.decode packets[0])
        let changed = Wire.decode packets[1]

        Assert.Throws<InvalidOperationException>(fun () -> Wire.accept state { changed with Sequence = 11u } |> ignore)
        |> ignore

        let bad = Array.copy packets.Head
        bad[28] <- 1uy
        Assert.Throws<ArgumentException>(fun () -> Wire.decode bad |> ignore) |> ignore

        Assert.Throws<ArgumentException>(fun () -> Wire.decode [| 1uy |] |> ignore)
        |> ignore

    [<Fact>]
    let ``SEI metadata is exact and ambiguous provenance is rejected`` () =
        let marker = Guid("3e9dc3ba-9382-4a61-83b9-dace214ba312").ToByteArray()
        let text = "{\"frame_id\":42}"
        let data = Array.append marker (Encoding.UTF8.GetBytes text)

        let sei =
            Array.concat
                [ [| 0uy; 0uy; 0uy; 1uy; 0x4euy; 1uy; 5uy; byte data.Length |]
                  data
                  [| 0x80uy |] ]

        let coded = [| 0uy; 0uy; 1uy; 0x26uy; 1uy; 0xffuy |]
        Assert.Equal(Some text, HevcMetadata.read (Array.append sei coded))
        Assert.Equal(None, HevcMetadata.read coded)

        Assert.Throws<InvalidOperationException>(fun () ->
            HevcMetadata.read (Array.concat [ sei; sei; coded ]) |> ignore)
        |> ignore

    [<Fact>]
    let ``Only a registered LiveKit session can be used as an endpoint`` () =
        Assert.False(SessionSocket.IsManagedEndpoint(Uri "lkws://old-session/arms"))
        Assert.False(SessionSocket.IsManagedEndpoint(Uri "ws://127.0.0.1:8768/arms"))

    [<Fact>]
    let ``Native H265 pixels pair exactly in either arrival order and reject changed headers`` () =
        let generation = Guid.NewGuid()

        let header =
            Encoding.UTF8.GetBytes
                $"{{\"version\":2,\"codec\":\"hevc\",\"width\":1920,\"height\":1200,\"generation\":\"{generation}\",\"frame_id\":42}}"

        let frame =
            { Generation = generation
              Sequence = 42L
              HeaderDigest = Security.Cryptography.SHA256.HashData header
              Bgra = Array.zeroCreate (1920 * 1200 * 4) }

        let headers, none = NativeFrames.header header NativeFrames.empty
        Assert.True(none.IsNone)
        let doneHeader, result = NativeFrames.decoded frame headers
        Assert.True(doneHeader.Headers.IsEmpty)
        Assert.True(result.IsSome)
        let pixels, none = NativeFrames.decoded frame NativeFrames.empty
        Assert.True(none.IsNone)
        let donePixels, same = NativeFrames.header header pixels
        Assert.True(donePixels.Frames.IsEmpty)
        Assert.Equal<byte>(result.Value, same.Value)

        let changed =
            { frame with
                HeaderDigest = Array.zeroCreate 32 }

        Assert.Throws<InvalidOperationException>(fun () -> NativeFrames.decoded changed headers |> ignore)
        |> ignore

        let other, result =
            NativeFrames.decoded
                { frame with
                    Generation = Guid.NewGuid() }
                headers

        Assert.True(result.IsNone)
        Assert.Single(other.Headers) |> ignore

    [<Fact>]
    let ``Native pairing keeps only two decoded frames and thirty two small headers`` () =
        let generation = Guid.NewGuid()

        let header sequence =
            Encoding.UTF8.GetBytes
                $"{{\"version\":2,\"codec\":\"hevc\",\"width\":1920,\"height\":1200,\"generation\":\"{generation}\",\"frame_id\":{sequence}}}"

        let state =
            [ 1..100 ]
            |> List.fold (fun state index -> NativeFrames.header (header index) state |> fst) NativeFrames.empty

        Assert.Equal(32, state.Headers.Length)

        let frame =
            { Generation = generation
              Sequence = 1L
              HeaderDigest = [||]
              Bgra = [||] }

        let state =
            [ 1..100 ]
            |> List.fold
                (fun state index -> NativeFrames.decoded { frame with Sequence = int64 index } state |> fst)
                NativeFrames.empty

        Assert.Equal<int64 list>([ 100L; 99L ], state.Frames |> List.map _.Sequence)

    [<Fact>]
    let ``Managed native frame event retains an independent metadata snapshot`` () =
        let metadata =
            LiveKit.Proto.FrameMetadata(
                FrameId = 42u,
                UserTimestamp = 1000UL,
                UserData = Google.Protobuf.ByteString.CopyFromUtf8("capture")
            )

        let frame = LiveKit.Rtc.VideoFrame.Create(1, 1, LiveKit.Proto.VideoBufferType.Bgra)

        let event =
            LiveKit.Rtc.VideoFrameEvent(frame, 1000L, LiveKit.Proto.VideoRotation._0, metadata)

        metadata.FrameId <- 99u
        let retained = event.Metadata |> Option.ofObj |> Option.get
        Assert.Equal(42u, retained.FrameId)
        Assert.Equal("capture", retained.UserData.ToStringUtf8())


    [<Fact>]
    let ``Native generation changes discard pending old pixels and duplicate receipt`` () =
        let generation = Guid.NewGuid()

        let header generation sequence =
            Encoding.UTF8.GetBytes
                $"{{\"version\":2,\"codec\":\"hevc\",\"width\":1920,\"height\":1200,\"generation\":\"{generation}\",\"frame_id\":{sequence}}}"

        let bytes = header generation 1

        let frame =
            { Generation = generation
              Sequence = 1L
              HeaderDigest = Security.Cryptography.SHA256.HashData bytes
              Bgra = Array.zeroCreate (1920 * 1200 * 4) }

        let waiting, _ = NativeFrames.header bytes NativeFrames.empty
        let accepted, result = NativeFrames.decoded frame waiting
        Assert.True(result.IsSome)
        let duplicate, result = NativeFrames.decoded frame accepted
        Assert.True(result.IsNone)
        Assert.Empty(duplicate.Frames)
        let next, _ = NativeFrames.header (header (Guid.NewGuid()) 1) accepted
        let old, result = NativeFrames.decoded frame next
        Assert.True(result.IsNone)
        Assert.Empty(old.Frames)

    [<Fact>]
    let ``All traffic joins one session room with distinct lane and video identities`` () =
        let id = Guid.NewGuid()

        let binding =
            { Session = id
              Server = Uri "ws://127.0.0.1:7880"
              RobotIdentity = "robot-" + id.ToString("N")
              DesktopIdentity = "desktop-" + id.ToString("N")
              RoomPrefix = "axol-" + id.ToString("N") }

        let lanes = [ Control; Media; Bulk ]
        Assert.Equal<string list>([ binding.RoomPrefix ], lanes |> List.map (RoomNames.name binding) |> List.distinct)

        let identities =
            [ for side in [ binding.RobotIdentity; binding.DesktopIdentity ] do
                  for lane in lanes do
                      yield side + "-" + RoomNames.suffix lane ]
            @ [ binding.DesktopIdentity + "-video" ]

        Assert.Equal(7, identities |> List.distinct |> List.length)

        let next =
            { binding with
                Session = Guid.NewGuid()
                RoomPrefix = "axol-" + Guid.NewGuid().ToString("N") }

        Assert.NotEqual<string>(RoomNames.name binding Control, RoomNames.name next Control)
        Assert.Equal("single_room_separate_links_v1", RoomNames.topology)

    [<Theory>]
    [<InlineData("tmows", "QUIC")>]
    [<InlineData("lkws", "LiveKit")>]
    let ``Delayed base replies survive a full sender window on both transports`` (scheme, transport: string) =
        task {
            let messages = Event<Guid * StreamMessage>()
            let failures = Event<string>()
            let mutable stream = Guid.Empty

            let link =
                { Messages = messages.Publish
                  Failed = failures.Publish
                  StartAsync = fun _ -> Task.CompletedTask
                  StopAsync = fun () -> Task.CompletedTask
                  Send =
                    fun _ id _ message _ _ ->
                        if message = OpenStream "/control" then
                            stream <- id

                        Task.CompletedTask }

            let binding =
                { Session = Guid.NewGuid()
                  RobotIdentity = "robot"
                  DesktopIdentity = "desktop"
                  Server = Uri "http://localhost"
                  RoomPrefix = "offline" }

            let session =
                RealtimeSession(binding, Map.ofList [ Control, link ], None, 0, scheme = scheme)

            let mutable failure = None
            session.Failed.Add(fun reason -> failure <- Some reason)
            use timeout = new CancellationTokenSource(TimeSpan.FromSeconds 5.)
            do! session.StartAsync timeout.Token
            use socket = new SessionSocket()
            do! socket.ConnectAsync(session.Endpoint "/control", timeout.Token)

            let post i =
                messages.Trigger(stream, StreamData([| byte i |], false))

            for i in 1 .. ControlWindow.Capacity do
                post i

            Assert.True(failure.IsNone)
            let buffer = Array.zeroCreate<byte> 1

            for i in 1 .. ControlWindow.Capacity do
                let! _ = socket.ReceiveAsync(ArraySegment<byte>(buffer), timeout.Token)
                Assert.Equal(byte i, buffer[0])

            for i in 1 .. ControlWindow.Capacity + 1 do
                post i

            Assert.Equal(
                Some $"{transport} transport failure: component=control code=receive_backlog",
                failure |> Option.bind Axol.Client.RobotTransportDiagnostics.sessionFailure
            )

            do! session.StopAsync()
        }
