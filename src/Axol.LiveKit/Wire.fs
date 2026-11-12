namespace Axol.LiveKit

open System
open System.Buffers.Binary
open System.Text

type StreamMessage =
    | OpenStream of string
    | StreamData of byte array * binary: bool
    | CloseStream

type StreamPart =
    { Stream: Guid
      Sequence: uint32
      Kind: byte
      Binary: bool
      Index: int
      Count: int
      Bytes: byte array }

type AssemblyState =
    private
        { Parts: Map<Guid, StreamPart list> }

/// Bounded framing shared with robot/rtc_wire.py. Targeted participant links authenticate the sender;
/// existing robot messages retain their own tokens, epochs and deadlines.
module Wire =
    let empty = { Parts = Map.empty }
    let maximumMessage = 32 * 1024 * 1024
    let private fragmentSize = 8192

    let encode stream sequence message =
        let kind, binary, payload =
            match message with
            | OpenStream path -> 1uy, false, Encoding.UTF8.GetBytes path
            | StreamData(bytes, binary) -> 2uy, binary, bytes
            | CloseStream -> 3uy, false, [||]

        if payload.Length > maximumMessage then
            invalidArg "message" "LiveKit message exceeds its bound"

        let count = max 1 ((payload.Length + fragmentSize - 1) / fragmentSize)

        [ for index in 0 .. count - 1 ->
              let size = min fragmentSize (payload.Length - index * fragmentSize)
              let bytes = Array.zeroCreate<byte> (32 + size)
              bytes[0] <- 1uy
              bytes[1] <- kind
              bytes[2] <- if binary then 1uy else 0uy
              (stream: Guid).TryWriteBytes(bytes.AsSpan(4, 16)) |> ignore
              BinaryPrimitives.WriteUInt32LittleEndian(bytes.AsSpan(20, 4), sequence)
              BinaryPrimitives.WriteUInt16LittleEndian(bytes.AsSpan(24, 2), uint16 index)
              BinaryPrimitives.WriteUInt16LittleEndian(bytes.AsSpan(26, 2), uint16 count)
              BinaryPrimitives.WriteInt32LittleEndian(bytes.AsSpan(28, 4), size)
              Array.Copy(payload, index * fragmentSize, bytes, 32, size)
              bytes ]

    let decode (bytes: byte array) =
        if
            bytes.Length < 32
            || bytes.Length > fragmentSize + 32
            || bytes[0] <> 1uy
            || bytes[3] <> 0uy
        then
            invalidArg "bytes" "Invalid LiveKit fragment"

        let part =
            { Stream = Guid(bytes.AsSpan(4, 16))
              Sequence = BinaryPrimitives.ReadUInt32LittleEndian(bytes.AsSpan(20, 4))
              Kind = bytes[1]
              Binary = bytes[2] = 1uy
              Index = int (BinaryPrimitives.ReadUInt16LittleEndian(bytes.AsSpan(24, 2)))
              Count = int (BinaryPrimitives.ReadUInt16LittleEndian(bytes.AsSpan(26, 2)))
              Bytes = bytes[32..] }

        if
            not (List.contains part.Kind [ 1uy; 2uy; 3uy ])
            || bytes[2] > 1uy
            || BinaryPrimitives.ReadInt32LittleEndian(bytes.AsSpan(28, 4)) <> part.Bytes.Length
            || part.Count < 1
            || part.Count > maximumMessage / fragmentSize
            || part.Index >= part.Count
            || (part.Kind <> 2uy && part.Count <> 1)
        then
            invalidArg "bytes" "Invalid LiveKit fragment fields"

        part

    let accept state part =
        let previous = Map.tryFind part.Stream state.Parts |> Option.defaultValue []

        if state.Parts.Count >= 16 && not (Map.containsKey part.Stream state.Parts) then
            invalidOp "Too many LiveKit streams"

        let chunks =
            if part.Index = 0 then
                [ part ]
            else
                match previous with
                | head :: _ when
                    head.Sequence = part.Sequence
                    && head.Kind = part.Kind
                    && head.Binary = part.Binary
                    && head.Count = part.Count
                    && previous.Length = part.Index
                    ->
                    part :: previous
                | _ -> invalidOp "LiveKit fragment sequence changed"

        let updated = { Parts = Map.add part.Stream chunks state.Parts }

        let total =
            updated.Parts
            |> Map.toSeq
            |> Seq.sumBy (snd >> List.sumBy (fun p -> p.Bytes.Length))

        if total > maximumMessage * 2 then
            invalidOp "LiveKit reassembly capacity exceeded"

        if part.Index + 1 < part.Count then
            updated, None
        else
            let payload = chunks |> List.rev |> List.map _.Bytes |> Array.concat

            let message =
                match part.Kind with
                | 1uy -> OpenStream(UTF8Encoding(false, true).GetString payload)
                | 2uy -> StreamData(payload, part.Binary)
                | _ -> CloseStream

            { Parts = Map.remove part.Stream updated.Parts }, Some(part.Stream, message)
