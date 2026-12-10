namespace Axol.Motion

open System
open System.Diagnostics
open System.IO
open System.Text.Json
open System.Threading

open FsMotion

module WorkstationPreflight =
    let python () =
        let rec find (directory: DirectoryInfo option) =
            match directory with
            | None -> "python"
            | Some d ->
                let relative =
                    if OperatingSystem.IsWindows() then
                        ".venv/Scripts/python.exe"
                    else
                        ".venv/bin/python"

                let candidate = Path.Combine(d.FullName, relative)

                if File.Exists candidate then
                    candidate
                else
                    find (Option.ofObj d.Parent)

        match Environment.GetEnvironmentVariable "AXOL_SIMULATOR_PYTHON" with
        | configured when not (String.IsNullOrWhiteSpace configured) -> nonNull configured
        | _ -> find (Some(DirectoryInfo AppContext.BaseDirectory))

    let private runProcess (executable: string) (argument: string) (message: string) (token: CancellationToken) =
        token.ThrowIfCancellationRequested()
        let info = ProcessStartInfo(executable)
        info.ArgumentList.Add(argument)
        info.UseShellExecute <- false
        info.CreateNoWindow <- true
        info.RedirectStandardInput <- true
        info.RedirectStandardOutput <- true
        info.RedirectStandardError <- true

        use worker = new Process(StartInfo = info)

        if not (worker.Start()) then
            invalidOp "Could not start workstation trajectory preflight"

        use registration =
            token.Register(fun () ->
                try
                    if not worker.HasExited then
                        worker.Kill(true)
                with :? InvalidOperationException ->
                    ())

        let output = worker.StandardOutput.ReadToEndAsync()
        let errors = worker.StandardError.ReadToEndAsync()

        worker.StandardInput.Write(message)
        worker.StandardInput.Close()
        worker.WaitForExit()
        token.ThrowIfCancellationRequested()

        if worker.ExitCode <> 0 then
            invalidOp $"Workstation trajectory preflight failed: {errors.Result}"

        use doc = JsonDocument.Parse(output.Result)
        doc.RootElement.Clone()

    let run message token =
        runProcess
            (python ())
            (Path.Combine(AppContext.BaseDirectory, "preflight", "workstation_preflight.py"))
            message
            token

    let private runNative command message token =
        let name =
            if OperatingSystem.IsWindows() then
                "axol-backend.exe"
            else
                "axol-backend"

        runProcess (Path.Combine(AppContext.BaseDirectory, name)) command message token

    let runSolved message token =
        runNative "preflight-solved-v1" message token

    let checkArmScene
        model
        (rows: float list array)
        radius
        extra
        (table: TableBounds option)
        (token: CancellationToken)
        =
        let last = rows.Length - 1

        let edge a b =
            radius * (List.map2 (fun x y -> abs (x - y)) a b |> List.sum)

        let mutable previous = 0.

        for i in 0..last do
            token.ThrowIfCancellationRequested()
            let next = if i < last then edge rows[i] rows[i + 1] else 0.
            let required = 0.1 + extra + max previous next
            previous <- next

            let points =
                MotionGeometry.linksFromFrames (MotionModel.frames model rows[i])
                |> List.toArray

            let segment j : Capsule =
                { A = points[j]
                  B = points[j + 1]
                  Radius = 0. }

            for a in 0..7 do
                for b in 9..16 do
                    let d = Collision.distance (segment a) (segment b)

                    if d < required then
                        invalidOp $"Cross-arm swept clearance at sample {i}: {d:F6} m; requires {required:F6} m"

            match table with
            | None -> ()
            | Some t ->
                for j in [ 0..7 ] @ [ 9..16 ] do
                    let a, b = points[j], points[j + 1]

                    for k in 0..11 do
                        let mix x y = x + (y - x) * float k / 11.
                        let x, y, z = mix a.X b.X, mix a.Y b.Y, mix a.Z b.Z

                        if
                            x >= t.Near - 0.035
                            && x <= t.Far + 0.035
                            && y >= t.Right - 0.035
                            && y <= t.Left + 0.035
                            && z <= t.Height + 0.035
                        then
                            invalidOp $"Arm/table clearance below 35 mm at sample {i}"


    [<System.Runtime.InteropServices.UnmanagedFunctionPointer(System.Runtime.InteropServices.CallingConvention.Cdecl)>]
    type private Cancel = delegate of unit -> int

    [<System.Runtime.InteropServices.UnmanagedFunctionPointer(System.Runtime.InteropServices.CallingConvention.Cdecl)>]
    type private Reply = delegate of nativeint * unativeint -> unit

    [<System.Runtime.InteropServices.DllImport("axol_camera",
                                               CallingConvention =
                                                   System.Runtime.InteropServices.CallingConvention.Cdecl)>]
    extern int private axol_preflight_task(
        byte[] request,
        unativeint length,
        NativeFrames.Mounted[] tree,
        unativeint n,
        unativeint[] links,
        SurfaceClearance.Hull[] hulls,
        unativeint nh,
        NativePairs.Point[] points,
        unativeint nv,
        NativePairs.Shape[] shapes,
        unativeint ns,
        NativePairs.BoxShape[] boxes,
        unativeint nb,
        NativePairs.Rule[] rules,
        unativeint nc,
        unativeint nr,
        float surfaceRadius,
        float radius,
        float margin,
        float pathReserve,
        Cancel cancel,
        Reply reply
    )

    let private taskScene model =
        let _, links = NativeFrames.tree model.Robot model.NativeJoints

        let indices =
            [| for side in [ "left"; "right" ] do
                   for suffix in [ "s2"; "s3"; "e1"; "e2"; "w0"; "w1"; "w2"; "gripper" ] ->
                       Array.findIndex ((=) (side + "_" + suffix)) links |> unativeint |]

        let shapes, boxes, rules =
            NativePairs.pack links model.Shapes model.BoxShapes (model.PairRules @ model.BoxRules)

        let hull = SurfaceClearance.taskHulls model

        let radius =
            0.5
            + (Model.jointDefinitions model.Robot
               |> Seq.sumBy (fun j -> FsIK.Geometry.norm j.Origin.Position))

        System.Func<byte array, CancellationToken, JsonElement>(fun request token ->
            let mutable bytes = Array.empty<byte>

            let reply =
                Reply(fun address count ->
                    if count <= 65536un then
                        bytes <- Array.zeroCreate (int count)
                        System.Runtime.InteropServices.Marshal.Copy(address, bytes, 0, bytes.Length))

            let code =
                axol_preflight_task (
                    request,
                    unativeint request.Length,
                    hull.Tree,
                    unativeint hull.Tree.Length,
                    indices,
                    hull.Hulls,
                    unativeint hull.Hulls.Length,
                    hull.Points,
                    unativeint hull.Points.Length,
                    shapes,
                    unativeint shapes.Length,
                    boxes,
                    unativeint boxes.Length,
                    rules,
                    unativeint model.PairRules.Length,
                    unativeint rules.Length,
                    model.SurfaceRadius,
                    radius,
                    SurfacePolicy.Margin,
                    TaskSurfaceRetarget.pathReserve,
                    Cancel(fun () -> if token.IsCancellationRequested then 1 else 0),
                    reply
                )

            token.ThrowIfCancellationRequested()

            if code <> 0 || bytes.Length = 0 then
                invalidOp "Invalid workstation Rust preflight request or response"

            use doc = JsonDocument.Parse(bytes)
            let r = doc.RootElement

            let num key =
                MotionJson.number (r.GetProperty(key: string))

            match MotionJson.optional "kind" r |> Option.map MotionJson.text with
            | Some("surface" | "terminal" as kind) ->
                let part = hull.Names[r.GetProperty("part").GetInt32()]
                let low, required = num "low", num "required"

                let why =
                    if kind = "terminal" then
                        $"Terminal clearance: {part} reaches {low:F6} m; requires {required:F6} m"
                    else
                        SurfaceClearance.describe
                            { Part = part
                              Height = low
                              Minimum = required }

                JsonSerializer.SerializeToElement {| rejected = why |}
            | Some "body" ->
                let index = r.GetProperty("rule").GetInt32()
                let first = model.ShapeNames[rules[index].First]

                let second =
                    if index < model.PairRules.Length then
                        model.ShapeNames[rules[index].Second]
                    else
                        model.BoxShapes[rules[index].Second].Name

                JsonSerializer.SerializeToElement
                    {| first = first
                       second = second
                       sample = r.GetProperty("sample").GetInt32()
                       distance = num "distance"
                       required = num "required"
                       reserve = num "reserve" |}
            | None -> r.Clone()
            | _ -> invalidOp "Unknown Rust trajectory verdict")

    let private taskScenes =
        System.Runtime.CompilerServices.ConditionalWeakTable<
            MotionModel,
            System.Func<byte array, CancellationToken, JsonElement>
         >()

    let nativeTaskScene model =
        model.RustNumerics && NativeFrames.isCanonical model.FrameProvider

    let checkSolvedTask model message token =
        taskScenes.GetValue(model, fun key -> taskScene key).Invoke(message, token)

    let private validateRest model (rows: JsonElement) token =
        let measure q =
            MotionModel.collisionMeasurements model (MotionModel.frames model (MotionJson.numbers 14 q))

        let initial = measure rows[0]
        let last = rows.GetArrayLength() - 1

        for i in 0..last do
            (token: CancellationToken).ThrowIfCancellationRequested()

            List.iter2
                (fun struct (_, _, start, floor) struct (first, second, distance, _) ->
                    // Exported rules include a two-micrometre workstation cushion.
                    let required =
                        if i < last && start < floor - 0.000002 then
                            start - 0.000001
                        else
                            floor

                    if not (Double.IsFinite distance) || distance < required then
                        invalidOp $"Workstation SDK rest clearance: {first}/{second} at sample {i}")
                initial
                (measure rows[i])

    let private desktopTrajectory
        (model: MotionModel)
        (request: string)
        (context: JsonElement)
        (plan: JsonElement)
        token
        =
        let message =
            JsonSerializer.Serialize
                {| urdf = model.UrdfPath
                   profile_id = model.ProfileId
                   request_text = request
                   context = context
                   plan = plan |}

        use doc = JsonDocument.Parse request
        let action = doc.RootElement.GetProperty "action"

        let ordinary =
            [ "hold"; "joint"; "saved"; "rest"; "translate" ]
            |> List.contains (MotionJson.text (action.GetProperty "kind"))

        let reply =
            if ordinary then
                runNative "preflight-basic-v1" message token
            else
                run message token

        match MotionJson.optional "rejected" reply with
        | Some error -> invalidOp $"Workstation trajectory preflight: {MotionJson.text error}"
        | None ->
            if ordinary then
                let rows =
                    plan.GetProperty("path").EnumerateArray()
                    |> Seq.map (MotionJson.numbers 14)
                    |> Seq.toArray

                let floor =
                    MotionJson.optional "minimum_tip_height" action |> Option.map MotionJson.number

                let table =
                    MotionJson.optional "workspace" action |> Option.map MotionGeometry.table

                SurfaceClearance.checkPath { model with MinimumTipHeight = floor } (Array.toList rows) token
                checkArmScene model rows 0. 0. table token

            for check in (reply.GetProperty "checks").EnumerateArray() do
                let rows =
                    MotionJson.optional "rows" check
                    |> Option.defaultWith (fun () -> plan.GetProperty "path")

                if check.GetProperty("rest").GetBoolean() then
                    validateRest model rows token
                elif model.RustNumerics then
                    let margins = Array.zeroCreate<float> (rows.GetArrayLength())

                    match SweptBody.check model rows margins token with
                    | Some(i, a, b, d, f) ->
                        invalidOp
                            $"Workstation SDK body clearance: {a}/{b} at sample {i}: {d * 1000.:F3} mm; requires {f * 1000.:F3} mm"
                    | None -> ()
                else
                    rows.EnumerateArray()
                    |> Seq.iteri (fun i q ->
                        token.ThrowIfCancellationRequested()

                        match MotionModel.timedBodyViolation model (MotionJson.numbers 14 q) 0. with
                        | Some(a, b, d, f) ->
                            invalidOp
                                $"Workstation SDK body clearance: {a}/{b} at sample {i}: {d * 1000.:F3} mm; requires {f * 1000.:F3} mm"
                        | None -> ())

        plan

    let desktop (model: MotionModel) (request: string) (context: JsonElement) (plan: JsonElement) token =
        use doc = JsonDocument.Parse request
        let action = doc.RootElement.GetProperty "action"

        if
            MotionJson.text (action.GetProperty "kind") = "task_visualization"
            && (MotionJson.optional "cartesian" action).IsNone
        then
            let revision =
                MotionJson.optional "validator_revision" context
                |> Option.orElseWith (fun () -> MotionJson.optional "validator_revision" action)

            if
                revision
                |> Option.exists (fun r ->
                    MotionJson.text r
                    <> "46acc2601c2eb3c0beeb291ddc1ff88cbd9b7d0263b0ae99cac930fc8d777768")
            then
                invalidOp "Workstation and Jetson validation revisions differ. Update the Jetson adapter and reconnect."

            PoseSceneOverride.enabled action |> ignore

            if
                plan.GetProperty("visualization_only").ValueKind <> JsonValueKind.True
                || MotionJson.text (plan.GetProperty "model_id") <> model.Id
                || [ "path"
                     "path16"
                     "digest"
                     "id"
                     "surface_recovery_policy"
                     "pose_scene_override_policy" ]
                   |> List.exists (fun name -> (plan.TryGetProperty name |> fst))
                || (MotionJson.optional "preparation_profile" plan
                    |> Option.exists (fun v -> MotionJson.text v = "surface_recovery"))
            then
                invalidOp "Display geometry must carry no executable plan or motion override"

            let states =
                Array.append
                    [| action.GetProperty "state" |]
                    (action.GetProperty("actions").EnumerateArray() |> Seq.toArray)

            let frames = plan.GetProperty "links"

            if states.Length <> 33 || frames.GetArrayLength() <> 33 then
                invalidOp "Invalid original display values"

            for i in 0..32 do
                (token: CancellationToken).ThrowIfCancellationRequested()
                let row = MotionJson.numbers 16 states[i]

                if row |> List.exists (fun v -> abs v > 100.) then
                    invalidOp "Invalid original display values"

                let expected = MotionGeometry.links model (row[..6] @ row[8..14])

                if frames[i].GetArrayLength() <> 18 then
                    invalidOp "Invalid display geometry"

                expected
                |> List.iteri (fun j point ->
                    let actual = MotionJson.numbers 3 (frames[i].[j])

                    if List.exists2 (fun x y -> abs y > 3. || abs (x - y) > 1e-6) point actual then
                        invalidOp $"Display geometry differs from the observation at sample {i}, link {j}")

            plan
        else
            desktopTrajectory model request context plan token
