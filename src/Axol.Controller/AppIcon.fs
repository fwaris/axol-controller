namespace Axol.Controller

open System
open Avalonia.Controls
open Avalonia.Platform

module AppIcon =
    let load () : WindowIcon =
        use stream = AssetLoader.Open(Uri "avares://Axol.Controller/Assets/axol.ico")
        new WindowIcon(stream)
