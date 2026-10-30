namespace Axol.Controller

open System
open System.IO
open Avalonia.Controls

module WorkspaceTray =
    let private icon () =
        use stream = new MemoryStream()
        use writer = new BinaryWriter(stream, Text.Encoding.UTF8, true)
        writer.Write(uint16 0)
        writer.Write(uint16 1)
        writer.Write(uint16 1)
        writer.Write(byte 16)
        writer.Write(byte 16)
        writer.Write(uint16 0)
        writer.Write(uint16 1)
        writer.Write(uint16 32)
        writer.Write(1128)
        writer.Write(22)
        writer.Write(40)
        writer.Write(16)
        writer.Write(32)
        writer.Write(uint16 1)
        writer.Write(uint16 32)

        for value in [ 0; 1024; 0; 0; 0; 0 ] do
            writer.Write(value)

        for y in 0..15 do
            for x in 0..15 do
                let visible = (x - 8) * (x - 8) + (y - 8) * (y - 8) < 49
                writer.Write(if visible then 0xFF55D6BEu else 0u)

        writer.Write(Array.zeroCreate<byte> 64)
        writer.Flush()
        stream.Position <- 0L
        new WindowIcon(stream)

    let create show freeze =
        let menu = NativeMenu()
        let openItem = NativeMenuItem("Show Axol")
        let freezeItem = NativeMenuItem("Freeze / Hold")
        openItem.Click.Add(fun _ -> show ())
        freezeItem.Click.Add(fun _ -> freeze ())
        menu.Add openItem
        menu.Add freezeItem
        let tray = new TrayIcon()
        tray.Icon <- icon ()
        tray.ToolTipText <- "Axol · Freeze / Hold"
        tray.Menu <- menu
        tray.IsVisible <- true
        tray
