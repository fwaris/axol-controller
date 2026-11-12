namespace Axol.LiveKit

open System
open System.Security.Cryptography
open System.Text.Json

/// Exact native RTP identity. Pixels are never matched by arrival time.
type internal DecodedFrame =
    { Generation: Guid
      Sequence: int64
      HeaderDigest: byte array
      Bgra: byte array }

type internal FramePairs =
    { Generation: Guid option
      LastSequence: int64
      Headers: ((Guid * int64) * byte array) list
      Frames: DecodedFrame list }

module internal NativeFrames =
    let empty =
        { Generation = None
          LastSequence = 0L
          Headers = []
          Frames = [] }

    let identity (header: byte array) : Guid * int64 =
        if header.Length < 1 || header.Length > 32768 then
            invalidOp "Native video metadata exceeds bounds"

        use document = JsonDocument.Parse(ReadOnlyMemory header)
        let root = document.RootElement

        if
            root.GetProperty("version").GetInt32() <> 2
            || root.GetProperty("codec").GetString() <> "hevc"
            || root.GetProperty("width").GetInt32() <> 1920
            || root.GetProperty("height").GetInt32() <> 1200
        then
            invalidOp "Incompatible native H.265 capture metadata"

        let sequence = root.GetProperty("frame_id").GetInt64()

        if sequence < 1L || sequence > int64 UInt32.MaxValue then
            invalidOp "Native video frame identity outside bounds"

        root.GetProperty("generation").GetGuid(), sequence

    let private packet (header: byte array) (frame: DecodedFrame) =
        if
            frame.Bgra.Length <> 1920 * 1200 * 4
            || frame.HeaderDigest.Length <> 32
            || not (
                CryptographicOperations.FixedTimeEquals(
                    ReadOnlySpan(SHA256.HashData header),
                    ReadOnlySpan frame.HeaderDigest
                )
            )
        then
            invalidOp "Native video pixels do not match capture metadata"
        // This envelope stays within the PC. The network carried only H.265 RTP.
        use document = JsonDocument.Parse(ReadOnlyMemory header)
        use stream = new IO.MemoryStream()
        use writer = new Utf8JsonWriter(stream)
        writer.WriteStartObject()

        for property in document.RootElement.EnumerateObject() do
            if property.Name <> "native_decoded" then
                property.WriteTo writer

        writer.WriteBoolean("native_decoded", true)
        writer.WriteEndObject()
        writer.Flush()
        let metadata = stream.ToArray()
        let bytes = Array.zeroCreate<byte> (4 + metadata.Length + frame.Bgra.Length)
        Buffers.Binary.BinaryPrimitives.WriteInt32LittleEndian(bytes.AsSpan(0, 4), metadata.Length)
        metadata.CopyTo(bytes, 4)
        frame.Bgra.CopyTo(bytes, 4 + metadata.Length)
        bytes

    let private completed sequence state =
        { state with
            LastSequence = sequence
            Headers = state.Headers |> List.filter (fun ((_, id), _) -> id > sequence)
            Frames = state.Frames |> List.filter (fun frame -> frame.Sequence > sequence) }

    let header (bytes: byte array) (state: FramePairs) : FramePairs * byte array option =
        let generation, sequence = identity bytes

        let state =
            match state.Generation with
            | Some current when current <> generation ->
                { empty with
                    Generation = Some generation }
            | None ->
                { state with
                    Generation = Some generation
                    Frames = state.Frames |> List.filter (fun frame -> frame.Generation = generation) }
            | _ -> state

        let key = generation, sequence

        if sequence <= state.LastSequence then
            state, None
        else
            match
                state.Frames
                |> List.tryFind (fun frame -> (frame.Generation, frame.Sequence) = key)
            with
            | Some frame -> completed sequence state, Some(packet bytes frame)
            | None ->
                { state with
                    Headers =
                        (key, bytes) :: (state.Headers |> List.filter (fun (id, _) -> id <> key))
                        |> List.truncate 32 },
                None

    let decoded (frame: DecodedFrame) (state: FramePairs) : FramePairs * byte array option =
        let key = frame.Generation, frame.Sequence

        if
            frame.Sequence <= state.LastSequence
            || (state.Generation.IsSome && state.Generation <> Some frame.Generation)
        then
            state, None
        else
            match state.Headers |> List.tryFind (fun (id, _) -> id = key) with
            | Some(_, bytes) -> completed frame.Sequence state, Some(packet bytes frame)
            | None ->
                { state with
                    Frames =
                        frame
                        :: (state.Frames |> List.filter (fun f -> (f.Generation, f.Sequence) <> key))
                        |> List.truncate 2 },
                None
