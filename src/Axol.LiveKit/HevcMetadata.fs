namespace Axol.LiveKit

open System
open System.IO
open System.Text

/// Capture provenance rides in the same encoded access unit as the pixels.
/// FFmpeg ignores this registered application UUID; no image re-encoding occurs.
module HevcMetadata =
    let private marker = Guid("3e9dc3ba-9382-4a61-83b9-dace214ba312").ToByteArray()
    let maximumBytes = 32768

    let private unescape (bytes: byte array) =
        use output = new MemoryStream()
        let mutable zeros = 0

        for value in bytes do
            if zeros >= 2 && value = 3uy then
                zeros <- 0
            else
                output.WriteByte value
                zeros <- if value = 0uy then zeros + 1 else 0

        output.ToArray()

    let private units (encoded: byte array) =
        let positions =
            [ for i in 0 .. encoded.Length - 4 do
                  if encoded[i] = 0uy && encoded[i + 1] = 0uy && encoded[i + 2] = 1uy then
                      yield i + 3 ]

        positions
        |> List.mapi (fun i start ->
            let finish =
                if i + 1 < positions.Length then
                    positions[i + 1] - 3
                else
                    encoded.Length

            encoded[start .. finish - 1])

    let read (encoded: byte array) : string option =
        if encoded.Length > 8 * 1024 * 1024 then
            invalidArg "encoded" "HEVC access unit exceeds bound"

        let matches =
            units encoded
            |> List.filter (fun unit -> unit.Length >= 3 && (int unit[0] >>> 1) &&& 63 = 39)
            |> List.collect (fun unit ->
                let payload = unescape unit[2..]

                let rec number index total =
                    if index >= payload.Length then
                        invalidOp "Truncated HEVC SEI"

                    let value = int payload[index]

                    if value = 255 then
                        number (index + 1) (total + 255)
                    else
                        total + value, index + 1

                let rec scan index found =
                    if index >= payload.Length || payload[index] = 0x80uy then
                        List.rev found
                    else
                        let kind, index = number index 0
                        let length, index = number index 0

                        if length > payload.Length - index then
                            invalidOp "Truncated HEVC SEI payload"

                        let data = payload[index .. index + length - 1]

                        let found =
                            if kind = 5 && data.Length >= 16 && data[..15] = marker then
                                if data.Length - 16 > maximumBytes then
                                    invalidOp "HEVC metadata exceeds bound"

                                UTF8Encoding(false, true).GetString(data, 16, data.Length - 16) :: found
                            else
                                found

                        scan (index + length) found

                scan 0 [])

        match matches with
        | [] -> None
        | [ value ] -> Some value
        | _ -> invalidOp "Ambiguous HEVC capture metadata"
