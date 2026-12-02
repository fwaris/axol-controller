namespace Axol.Client

open System
open System.Runtime.InteropServices
open Microsoft.Win32.SafeHandles

module internal NativeAuthority =
    [<UnmanagedFunctionPointer(CallingConvention.Cdecl)>]
    type Tick = delegate of int64 -> int

    [<DllImport("axol_camera", CallingConvention = CallingConvention.Cdecl)>]
    extern nativeint private axol_pose_lease_new()

    [<DllImport("axol_camera", CallingConvention = CallingConvention.Cdecl)>]
    extern void private axol_pose_lease_free(nativeint handle)

    type Lease() as this =
        inherit SafeHandleZeroOrMinusOneIsInvalid(true)
        do this.SetHandle(axol_pose_lease_new ())

        override _.ReleaseHandle() =
            axol_pose_lease_free (this.handle)
            true

    [<DllImport("axol_camera", CallingConvention = CallingConvention.Cdecl)>]
    extern void private axol_pose_lease_reset(Lease handle, Guid& request)

    [<DllImport("axol_camera", CallingConvention = CallingConvention.Cdecl)>]
    extern int private axol_pose_lease_matches(Lease handle, Guid& request)

    [<DllImport("axol_camera", CallingConvention = CallingConvention.Cdecl)>]
    extern int private axol_pose_lease_plan(Lease handle, Guid& request, Guid& plan, int bind)

    [<DllImport("axol_camera", CallingConvention = CallingConvention.Cdecl)>]
    extern int private axol_authority_run(Lease lease, uint32 period, Tick callback)

    [<DllImport("axol_camera", CallingConvention = CallingConvention.Cdecl)>]
    extern int private axol_pose_heartbeat(
        Lease lease,
        Guid& request,
        byte[] wireRequest,
        byte[] generation,
        int64 epoch,
        int64 sequence,
        float deadline,
        float gap,
        [<Out>] byte[] output,
        unativeint capacity
    )

    let heartbeat lease (request: Guid) (generation: Guid) epoch sequence deadline gap =
        let mutable id = request
        let bytes = Array.zeroCreate<byte> 512

        let count =
            axol_pose_heartbeat (
                lease,
                &id,
                id.ToByteArray(true),
                generation.ToByteArray(true),
                epoch,
                sequence,
                deadline,
                gap,
                bytes,
                unativeint bytes.Length
            )

        if count <= 0 then
            invalidOp "Invalid native pose heartbeat"

        ReadOnlyMemory<byte>(bytes, 0, count)

    [<DllImport("axol_camera", CallingConvention = CallingConvention.Cdecl)>]
    extern int private axol_pose_lease_active(Lease handle, int active)

    let observeActive lease active =
        axol_pose_lease_active (lease, (if active then 1 else 0)) <> 0

    let reset lease (request: Guid) =
        let mutable id = request
        axol_pose_lease_reset (lease, &id)

    let matches lease (request: Guid) =
        let mutable id = request
        axol_pose_lease_matches (lease, &id) <> 0

    let plan lease (request: Guid) (plan: Guid) bind =
        let mutable id = request
        let mutable p = plan
        axol_pose_lease_plan (lease, &id, &p, (if bind then 1 else 0)) <> 0

    let run lease period callback =
        if axol_authority_run (lease, period, Tick(callback)) <> 0 then
            invalidOp "Rust authority timer failed"
