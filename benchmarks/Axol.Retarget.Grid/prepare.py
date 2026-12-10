"""Generate the offline replay against the current controller guard implementations."""
from pathlib import Path
here=Path(__file__).resolve().parent
repo=here.parents[1]
original=(repo/'src/Axol.Motion/CartesianPlanner.fs').read_text()
header=original[:original.index('/// Numerical posture')]+"""open System.Runtime.InteropServices
open Microsoft.FSharp.Reflection

module Grid =
    [<DllImport("grid", CallingConvention = CallingConvention.Cdecl)>]
    extern int grid_run(float[] links, int count, float[] request, int levels, float dz, [<Out>] float[] output)

    [<DllImport("axol_replay_primary", CallingConvention = CallingConvention.Cdecl)>]
    extern int primary([<MarshalAs(UnmanagedType.LPUTF8Str)>] string path, [<MarshalAs(UnmanagedType.LPUTF8Str)>] string tip, float[] seed, float[] pose, [<Out>] float[] output)

    let acquireSlot () =
        match Environment.GetEnvironmentVariable "AXOL_REPLAY_GPU_SLOT" with
        | null -> null
        | directory ->
            let timer = Stopwatch.StartNew()
            let waiting = IO.Path.Combine(directory,"inference.waiting")
            let path = IO.Path.Combine(directory,"device.lock")
            let mutable lease : IO.FileStream | null = null
            while isNull lease do
                if timer.Elapsed.TotalSeconds >= TaskSurfaceRetarget.ikBudgetSeconds then invalidOp "GPU slot deadline exceeded"
                if not (IO.File.Exists waiting) then
                    try
                        let slot = new IO.FileStream(path, IO.FileMode.OpenOrCreate, IO.FileAccess.ReadWrite, IO.FileShare.None)
                        if IO.File.Exists waiting then slot.Dispose() else lease <- slot
                    with :? IO.IOException as e when e.HResult &&& 65535 = 32 -> ()
                if isNull lease then Thread.Sleep 1
            lease

    let mutable gpuCalls = 0
    let mutable gpuSeconds = 0.
    // Inspect the opaque FsIK chain only in this offline harness.
    let pack (chain: Chain) =
        let _, fields = FSharpValue.GetUnionFields(chain, typeof<Chain>, true)
        nonNull fields[0] :?> Joint list
        |> List.collect (fun j ->
            let p, q, a = j.Origin.Position, j.Origin.Orientation, j.Axis
            [p.X;p.Y;p.Z;q.W;q.X;q.Y;q.Z;a.X;a.Y;a.Z;(match j.Kind with Fixed -> 0. | Revolute _ -> 1.)])
        |> List.toArray

"""
body=original[original.index('    let private arms'):original.index('        let solve side')]
guards=original[original.index('        let checkEdge'):original.index('        let alternatives')]
loop=original[original.index('        let rec loop index'):original.index('        let approach ()')]
entry=original[original.index('    let solveJointChunkWithin'):original.index('    let solveJointChunk shortCycle')]
search=(here/'search.fragment').read_text()
(here/'Grid.fs').write_text(header+body+guards+search+'\n'+loop+'''
        if shortCycle || maximumFraction <> 1. then invalidOp "Unsupported approach policy in grid experiment"
        match checkEdge state state with
        | Error why -> [], [], Some why, None
        | Ok () -> let rows, errors, why = loop 0 state [] [] targets in rows, errors, why, None

'''+entry)
runner=(repo/'benchmarks/Axol.Preflight.Replay/Program.fs').read_text().replace('CartesianPlanner.solveJointChunkWithin fraction sequential model state prediction token','(if Environment.GetEnvironmentVariable "REPLAY_GRID" <> "0" && not (String.IsNullOrEmpty(Environment.GetEnvironmentVariable "REPLAY_GRID")) then Grid.solveJointChunkWithin else CartesianPlanner.solveJointChunkWithin) fraction sequential model state prediction token')
runner=runner.replace('let sw = Stopwatch.StartNew()', 'Grid.gpuCalls <- 0\n            Grid.gpuSeconds <- 0.\n            let sw = Stopwatch.StartNew()').replace('trial = trial','trial = trial\n                   gpu_calls = Grid.gpuCalls\n                   gpu_seconds = Grid.gpuSeconds')
(here/'Program.fs').write_text(runner)

