namespace Axol.Client

#nowarn "9"
#nowarn "51"

open System
open System.IO
open System.Runtime.InteropServices
open Microsoft.FSharp.NativeInterop
open FFmpeg.AutoGen

/// One persistent codec context per stream. All native resources stay at this boundary.
type internal HevcDecoder() =
    do ffmpeg.RootPath <- Path.Combine(AppContext.BaseDirectory, "video")
    let codec = ffmpeg.avcodec_find_decoder AVCodecID.AV_CODEC_ID_HEVC
    let mutable context = ffmpeg.avcodec_alloc_context3 codec
    let mutable packet = ffmpeg.av_packet_alloc ()
    let mutable frame = ffmpeg.av_frame_alloc ()
    let mutable scaler = NativePtr.ofNativeInt<SwsContext> 0n

    let check result =
        if result < 0 then
            invalidOp $"H.265 codec error {result}"

    do
        if NativePtr.toNativeInt context = 0n then
            invalidOp "HEVC decoder unavailable"

        let mutable settings = NativePtr.read context
        settings.thread_count <- 2
        settings.thread_type <- ffmpeg.FF_THREAD_SLICE
        NativePtr.write context settings
        ffmpeg.avcodec_open2 (context, codec, NativePtr.ofNativeInt 0n) |> check

    member _.Reset() = ffmpeg.avcodec_flush_buffers context

    member _.Decode(identity: int64, encoded: byte array) : (int64 * byte array) list =
        ffmpeg.av_packet_unref packet
        ffmpeg.av_new_packet (packet, encoded.Length) |> check
        let mutable data = NativePtr.read packet
        Marshal.Copy(encoded, 0, NativePtr.toNativeInt data.data, encoded.Length)
        data.pts <- identity
        data.dts <- identity
        NativePtr.write packet data
        ffmpeg.avcodec_send_packet (context, packet) |> check
        let mutable result = ffmpeg.avcodec_receive_frame (context, frame)
        let mutable output = []

        while result >= 0 do
            let decoded = NativePtr.read frame

            if decoded.width <> 1920 || decoded.height <> 1200 then
                invalidOp "Unexpected HEVC dimensions"

            scaler <-
                ffmpeg.sws_getCachedContext (
                    scaler,
                    1920,
                    1200,
                    enum<AVPixelFormat> decoded.format,
                    1920,
                    1200,
                    AVPixelFormat.AV_PIX_FMT_BGRA,
                    int SwsFlags.SWS_BILINEAR,
                    NativePtr.ofNativeInt 0n,
                    NativePtr.ofNativeInt 0n,
                    NativePtr.ofNativeInt 0n
                )

            if NativePtr.toNativeInt scaler = 0n then
                invalidOp "HEVC color conversion unavailable"

            let pixels = Array.zeroCreate<byte> (1920 * 1200 * 4)
            use pin = fixed pixels
            let mutable target = byte_ptrArray4 ()
            let mutable stride = int_array4 ()
            target[0u] <- pin
            stride[0u] <- 1920 * 4

            ffmpeg.sws_scale (scaler, decoded.data, decoded.linesize, 0, 1200, target, stride)
            |> check

            output <- (decoded.pts, pixels) :: output
            ffmpeg.av_frame_unref frame
            result <- ffmpeg.avcodec_receive_frame (context, frame)

        if result <> ffmpeg.AVERROR(ffmpeg.EAGAIN) then
            check result

        List.rev output

    interface IDisposable with
        member _.Dispose() =
            if NativePtr.toNativeInt scaler <> 0n then
                ffmpeg.sws_freeContext scaler

            ffmpeg.av_frame_free &&frame
            ffmpeg.av_packet_free &&packet
            ffmpeg.avcodec_free_context &&context
