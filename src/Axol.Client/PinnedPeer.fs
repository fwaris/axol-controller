namespace Axol.Client

open System
open System.Buffers.Binary
open System.Diagnostics
open System.IO
open System.Net
open System.Net.Sockets
open System.Text.Json.Nodes
open System.Threading
open System.Threading.Tasks

/// A single complete message accepted by the Axol peer's local pipe.
type QuicPeerEvent =
    | Record of channel: uint16 * recovery: bool * payload: byte array
    | Diagnostic of byte array

module private QuicPipe =
    let limit = 512 * 1024

    let read (stream: Stream) (token: CancellationToken) =
        task {
            let header = Array.zeroCreate<byte> 8
            do! stream.ReadExactlyAsync(header.AsMemory(), token)

            let length =
                BinaryPrimitives.ReadUInt32LittleEndian(ReadOnlySpan<byte>(header, 4, 4))

            if length > uint32 limit || header[3] > 1uy then
                raise (InvalidDataException "Invalid QUIC peer frame")

            let payload = Array.zeroCreate<byte> (int length)
            do! stream.ReadExactlyAsync(payload.AsMemory(), token)

            return
                header[0],
                BinaryPrimitives.ReadUInt16LittleEndian(ReadOnlySpan<byte>(header, 1, 2)),
                header[3] = 1uy,
                payload
        }

/// The native client requires a concrete port. Keep its preferred port when available.
module internal QuicClientBind =
    let reserve (path: string) =
        let profile = JsonNode.Parse(File.ReadAllText path) |> nonNull
        let peer = profile["peer"] |> nonNull
        let configured = IPEndPoint.Parse((nonNull peer["bind"]).GetValue<string>())

        let selectPort port =
            let socket =
                new Socket(configured.AddressFamily, SocketType.Dgram, ProtocolType.Udp)

            try
                socket.ExclusiveAddressUse <- true
                socket.Bind(IPEndPoint(configured.Address, port))
                socket, (nonNull socket.LocalEndPoint :?> IPEndPoint)
            with _ ->
                socket.Dispose()
                reraise ()

        try
            selectPort configured.Port
        with :? SocketException as error when
            error.SocketErrorCode = SocketError.AddressAlreadyInUse
            || error.SocketErrorCode = SocketError.AccessDenied ->
            selectPort 0

    let withProfile (path: string) (selected: IPEndPoint) start =
        task {
            let profile = JsonNode.Parse(File.ReadAllText path) |> nonNull
            let peer = profile["peer"] |> nonNull
            let configured = IPEndPoint.Parse((nonNull peer["bind"]).GetValue<string>())

            if selected.Address <> configured.Address then
                invalidOp "QUIC interface changed during startup; reconnect to negotiate a new endpoint"

            if selected.Equals configured then
                return! start path
            else
                peer["bind"] <- JsonValue.Create(selected.ToString())
                let directory = Path.GetDirectoryName(Path.GetFullPath path) |> nonNull
                let temporary = Path.Combine(directory, $"peer-{Guid.NewGuid():N}.json")

                try
                    File.WriteAllText(temporary, profile.ToJsonString())
                    return! start temporary
                finally
                    File.Delete temporary
        }

/// Owns one native peer process. Only the session pump may call ReceiveAsync.
type PinnedPeer private (child: Process) =
    let writeGate = new SemaphoreSlim(1, 1)
    let lifetime = new CancellationTokenSource()
    let input = child.StandardInput.BaseStream
    let output = child.StandardOutput.BaseStream
    let mutable closed = 0

    let stop () =
        if Interlocked.Exchange(&closed, 1) = 0 then
            lifetime.Cancel()

            try
                if not child.HasExited then
                    child.Kill(true)
            with :? InvalidOperationException ->
                ()

    static member StartAsync
        (executable: string, profile: string, cancellation: CancellationToken, ?cameraChannel: string)
        =
        task {
            let info = ProcessStartInfo(Path.GetFullPath executable)
            info.UseShellExecute <- false
            info.CreateNoWindow <- true
            info.RedirectStandardInput <- true
            info.RedirectStandardOutput <- true

            cameraChannel
            |> Option.iter (fun settings -> info.Environment["AXOL_QUIC_CAMERA_CHANNEL"] <- settings)

            info.ArgumentList.Add(Path.GetFullPath profile)

            let child =
                Process.Start(info)
                |> Option.ofObj
                |> Option.defaultWith (fun () -> invalidOp "Unable to start QUIC peer")

            let peer = new PinnedPeer(child)

            try
                use budget = CancellationTokenSource.CreateLinkedTokenSource(cancellation)
                budget.CancelAfter(TimeSpan.FromSeconds 20.)
                let! kind, channel, recovery, payload = QuicPipe.read child.StandardOutput.BaseStream budget.Token

                if kind <> 2uy || channel <> 0us || recovery || payload.Length <> 0 then
                    raise (InvalidDataException "QUIC peer failed its startup handshake")

                return peer
            with error ->
                (peer :> IDisposable).Dispose()
                return raise error
        }

    member _.ReceiveAsync(cancellation: CancellationToken) =
        task {
            use budget =
                CancellationTokenSource.CreateLinkedTokenSource(lifetime.Token, cancellation)

            try
                let! kind, channel, recovery, payload = QuicPipe.read output budget.Token

                match kind with
                | 1uy when channel <> 0us -> return Record(channel, recovery, payload)
                | 3uy when channel = 0us && not recovery -> return Diagnostic payload
                | _ -> return raise (InvalidDataException "Unexpected QUIC peer event")
            with error ->
                // Cancellation may have consumed a partial pipe header.
                stop ()
                return raise error
        }

    member _.SendAsync
        (channel: uint16, recovery: bool, payload: ReadOnlyMemory<byte>, cancellation: CancellationToken)
        =
        task {
            if channel = 0us || payload.Length > QuicPipe.limit then
                invalidArg (nameof payload) "Invalid channel or payload length"

            use budget =
                CancellationTokenSource.CreateLinkedTokenSource(lifetime.Token, cancellation)

            do! writeGate.WaitAsync budget.Token

            try
                try
                    let header = Array.zeroCreate<byte> 8
                    header[0] <- 1uy
                    BinaryPrimitives.WriteUInt16LittleEndian(header.AsSpan(1), channel)
                    header[3] <- if recovery then 1uy else 0uy
                    BinaryPrimitives.WriteUInt32LittleEndian(header.AsSpan(4), uint32 payload.Length)
                    do! input.WriteAsync(header.AsMemory(), budget.Token)
                    do! input.WriteAsync(payload, budget.Token)
                    do! input.FlushAsync(budget.Token)
                with error ->
                    stop ()
                    return raise error
            finally
                writeGate.Release() |> ignore
        }

    interface IDisposable with
        member _.Dispose() =
            stop ()
            child.Dispose()
