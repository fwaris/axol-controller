namespace Axol.Motion

open System

type DefaultPose =
    | VrReady
    | TableReady

module DefaultPose =
    let policy = "compact_defaults_v1"

    let name =
        function
        | VrReady -> "VR ready"
        | TableReady -> "Table ready"

    let profile =
        function
        | VrReady -> "preparation_default_vr"
        | TableReady -> "preparation_default_table"

    let parse =
        function
        | "preparation_default_vr" -> Some VrReady
        | "preparation_default_table" -> Some TableReady
        | _ -> None

    let target (model: MotionModel) =
        function
        | TableReady -> model.TrainingReady
        | VrReady ->
            let left =
                [ -9.; -5.; 0.; 18.; 0.; 0.; -9. ]
                |> List.map (fun angle -> angle * Math.PI / 180.)

            left @ List.map (~-) left
