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

            Assert.Throws<InvalidOperationException>(fun () -> commands.Post(false, [| 2uy |]))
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

            Assert.Throws<InvalidOperationException>(fun () -> channel.Post(true, [| 1uy |]))
            |> ignore

            for index in 0..127 do
                let! _, bytes = channel.Read CancellationToken.None
                Assert.Equal(8192, bytes.Length)
                Assert.Equal(byte index, bytes[0])

            Assert.Throws<InvalidOperationException>(fun () -> channel.Post(true, Array.zeroCreate 8193))
            |> ignore

            let control = LogicalChannel((fun _ _ _ -> Task.CompletedTask), "/control", ignore)

            for _ in 1..4 do
                control.Post(false, [| 1uy |])

            Assert.Throws<InvalidOperationException>(fun () -> control.Post(false, [| 1uy |]))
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
