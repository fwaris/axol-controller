namespace Axol.Controller

open Avalonia.Controls

module WorkspaceTray =
    let create show freeze =
        let menu = NativeMenu()
        let openItem = NativeMenuItem("Show Axol")
        let freezeItem = NativeMenuItem("Freeze / Hold")
        openItem.Click.Add(fun _ -> show ())
        freezeItem.Click.Add(fun _ -> freeze ())
        menu.Add openItem
        menu.Add freezeItem
        let tray = new TrayIcon()
        tray.Icon <- AppIcon.load ()
        tray.ToolTipText <- "Axol · Freeze / Hold"
        tray.Menu <- menu
        tray.IsVisible <- true
        tray
