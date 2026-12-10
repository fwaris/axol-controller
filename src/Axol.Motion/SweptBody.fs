namespace Axol.Motion

open System
open System.Runtime.CompilerServices
open System.Runtime.InteropServices
open System.Threading
open System.Text.Json
open FsIK

module SweptBody =
    open NativePairs

    [<UnmanagedFunctionPointer(CallingConvention.Cdecl)>]
    type private Cancelled = delegate of unit -> int

    [<DllImport("axol_camera", CallingConvention = CallingConvention.Cdecl)>]
    extern int private axol_check_swept_path(
        NativeFrames.Mounted[] tree,
        unativeint n,
        Shape[] shapes,
        unativeint ns,
        BoxShape[] boxes,
        unativeint nb,
        Rule[] rules,
        unativeint nc,
        unativeint total,
        float[] path,
        unativeint count,
        float[] reserves,
        Violation& result,
        Cancelled cancelled
    )

    [<DllImport("axol_camera", CallingConvention = CallingConvention.Cdecl)>]
    extern int private axol_sweep_margins(
        float[] path,
        unativeint count,
        float radius,
        float extra,
        [<Out>] float[] output
    )

    type private Scene =
        { Tree: NativeFrames.Mounted array
          Shapes: Shape array
          Boxes: BoxShape array
          Rules: Rule array }

    let private scenes = ConditionalWeakTable<MotionModel, Scene>()

    let private buildScene (model: MotionModel) =
        let tree, links = NativeFrames.tree model.Robot model.NativeJoints

        let shapes, boxes, rules =
            pack links model.Shapes model.BoxShapes (model.PairRules @ model.BoxRules)

        { Tree = tree
          Shapes = shapes
          Boxes = boxes
          Rules = rules }

    let private evaluate (model: MotionModel) (path: JsonElement) marginSource (token: CancellationToken) =
        let scene = scenes.GetValue(model, fun key -> buildScene key)
        let tree, shapes, boxes, rules = scene.Tree, scene.Shapes, scene.Boxes, scene.Rules
        let count = path.GetArrayLength()

        if count < 2 || count > 18000 then
            invalidOp "Invalid swept trajectory dimensions"

        let rows = Array.zeroCreate<float> (count * 14)

        let mutable offset = 0

        for row in path.EnumerateArray() do
            token.ThrowIfCancellationRequested()

            if row.GetArrayLength() <> 14 then
                invalidOp "Invalid swept joint row"

            for coordinate in row.EnumerateArray() do
                rows[offset] <- MotionJson.number coordinate
                offset <- offset + 1

        let reserves: float array = marginSource rows count

        if reserves.Length <> count then
            invalidOp "Incomplete swept margins"

        let mutable result = Unchecked.defaultof<Violation>

        let code =
            axol_check_swept_path (
                tree,
                unativeint tree.Length,
                shapes,
                unativeint shapes.Length,
                boxes,
                unativeint boxes.Length,
                rules,
                unativeint model.PairRules.Length,
                unativeint rules.Length,
                rows,
                unativeint count,
                reserves,
                &result,
                Cancelled(fun () -> if token.IsCancellationRequested then 1 else 0)
            )

        let collision =
            match code with
            | 0 -> None
            | 1 ->
                let rule = rules[result.Rule]

                let second =
                    if result.Rule < model.PairRules.Length then
                        model.ShapeNames[rule.Second]
                    else
                        model.BoxShapes[rule.Second].Name

                Some(result.Sample, model.ShapeNames[rule.First], second, result.Distance, result.Required)
            | 2 -> raise (OperationCanceledException(token))
            | _ -> invalidOp "Invalid Rust swept path or collision profile"

        collision, Array.max reserves

    let check model path reserves token =
        evaluate model path (fun _ _ -> reserves) token |> fst

    let checkMotion model path radius extra token =
        let movingMargins rows count =
            let margins = Array.zeroCreate<float> count

            if axol_sweep_margins (rows, unativeint count, radius, extra, margins) <> 0 then
                invalidOp "Invalid swept motion inputs"

            margins

        evaluate model path movingMargins token
