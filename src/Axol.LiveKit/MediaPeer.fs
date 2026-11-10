namespace Axol.LiveKit

open System
open System.Collections.Generic
open System.IO
open System.Net.WebSockets
open System.Threading
open System.Threading.Tasks
open Google.Protobuf
open Livekit.Server.Sdk.Dotnet
open SIPSorcery.Net

/// Receive-only LiveKit signaling plus an encoded H.265 WebRTC peer. The room
/// SDK continues handling data elsewhere; this boundary never enables motors.
type MediaPeer(server: Uri, roomName: string, identity: string, token: string) =
    let socket = new ClientWebSocket()

    let peer =
        new RTCPeerConnection(RTCConfiguration(iceServers = List<RTCIceServer>()))

    let lifetime = new CancellationTokenSource()
    let sendGate = new SemaphoreSlim(1, 1)
    let frames = Event<byte array>()
    let frameGate = obj ()
    let mutable closing = false
    let failed = Event<string>()

    let joined =
        TaskCompletionSource(TaskCreationOptions.RunContinuationsAsynchronously)

    let mutable receiveTask: Task = Task.CompletedTask
    let mutable videoAdded = false

    let send (message: SignalRequest) =
        task {
            do! sendGate.WaitAsync(lifetime.Token)

            try
                let bytes = message.ToByteArray()
                do! socket.SendAsync(bytes.AsMemory(), WebSocketMessageType.Binary, true, lifetime.Token)
            finally
                sendGate.Release() |> ignore
        }

    let receive () =
        task {
            use buffer = new MemoryStream()
            let bytes = Array.zeroCreate<byte> 16384
            let mutable completed = false

            while not completed do
                let! packet = socket.ReceiveAsync(bytes.AsMemory(), lifetime.Token)

                if packet.MessageType = WebSocketMessageType.Close then
                    raise (IOException "LiveKit media signaling closed")

                if packet.MessageType <> WebSocketMessageType.Binary then
                    invalidOp "Expected LiveKit protobuf signaling"

                buffer.Write(bytes, 0, packet.Count)

                if buffer.Length > 1024L * 1024L then
                    invalidOp "LiveKit signaling exceeds bound"

                completed <- packet.EndOfMessage

            return SignalResponse.Parser.ParseFrom(buffer.ToArray())
        }

    let pump () =
        task {
            try
                while not lifetime.IsCancellationRequested do
                    let! message = receive ()

                    match message.MessageCase with
                    | SignalResponse.MessageOneofCase.Join ->
                        if
                            message.Join.Room.Name <> roomName
                            || message.Join.Participant.Identity <> identity
                        then
                            invalidOp "LiveKit media room identity changed"

                        joined.TrySetResult() |> ignore
                    | SignalResponse.MessageOneofCase.Offer ->
                        if
                            not videoAdded
                            && message.Offer.Sdp.Contains("m=video ", StringComparison.Ordinal)
                        then
                            peer.addTrack (
                                MediaStreamTrack(
                                    SDPMediaTypesEnum.video,
                                    false,
                                    List<SDPAudioVideoMediaFormat>(
                                        [ SDPAudioVideoMediaFormat(SDPMediaTypesEnum.video, 98, "H265", 90000, 0, null) ]
                                    ),
                                    MediaStreamStatusEnum.RecvOnly
                                )
                            )

                            peer.MaxReconstructedVideoFrameSize <- 8 * 1024 * 1024
                            videoAdded <- true

                        let result =
                            peer.setRemoteDescription (
                                RTCSessionDescriptionInit(``type`` = RTCSdpType.offer, sdp = message.Offer.Sdp)
                            )

                        if result <> SetDescriptionResultEnum.OK then
                            invalidOp $"LiveKit video offer rejected: {result}"

                        let answer = peer.createAnswer ()
                        do! peer.setLocalDescription answer
                        do! send (SignalRequest(Answer = SessionDescription(Type = "answer", Sdp = answer.sdp)))
                    | SignalResponse.MessageOneofCase.Trickle when message.Trickle.Target = SignalTarget.Subscriber ->
                        let mutable candidate = Unchecked.defaultof<RTCIceCandidateInit>

                        if RTCIceCandidateInit.TryParse(message.Trickle.CandidateInit, &candidate) then
                            peer.addIceCandidate candidate
                    | SignalResponse.MessageOneofCase.Leave -> invalidOp "LiveKit media participant was removed"
                    | _ -> ()
            with
            | _ when lifetime.IsCancellationRequested -> ()
            | error ->
                joined.TrySetException(error) |> ignore
                failed.Trigger error.Message
                lifetime.Cancel()
        }

    do
        peer.add_OnVideoFrameReceived (fun _ _ payload _ ->
            lock frameGate (fun () ->
                if not closing then
                    frames.Trigger payload))

        peer.add_onicecandidate (fun candidate ->
            if not lifetime.IsCancellationRequested && socket.State = WebSocketState.Open then
                send (
                    SignalRequest(
                        Trickle = TrickleRequest(CandidateInit = candidate.toJSON (), Target = SignalTarget.Subscriber)
                    )
                )
                |> ignore)

    member _.Frames = frames.Publish
    member _.Failed = failed.Publish

    member _.StartAsync(cancellation: CancellationToken) =
        task {
            let endpoint = UriBuilder(server)
            endpoint.Path <- "/rtc"

            endpoint.Query <-
                $"access_token={Uri.EscapeDataString token}&auto_subscribe=1&protocol=15&sdk=axol-encoded&version=1"

            do! socket.ConnectAsync(endpoint.Uri, cancellation)
            receiveTask <- pump ()
            do! joined.Task.WaitAsync(TimeSpan.FromSeconds 10., cancellation)

            task {
                try
                    while not lifetime.IsCancellationRequested do
                        do! Task.Delay(5000, lifetime.Token)
                        do! send (SignalRequest(Ping = DateTimeOffset.UtcNow.ToUnixTimeMilliseconds()))
                with :? OperationCanceledException ->
                    ()
            }
            |> ignore
        }

    member _.StopAsync() =
        task {
            lock frameGate (fun () -> closing <- true)
            lifetime.Cancel()
            peer.Close "Session ending"
            socket.Abort()
            do! receiveTask
            socket.Dispose()
        }
