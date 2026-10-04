namespace Axol.Controller.Tests

open System.IO
open Avalonia
open Avalonia.Controls
open Avalonia.Headless
open Avalonia.Input
open Avalonia.VisualTree
open Avalonia.Threading
open Axol.Controller
open Axol.Client
open Xunit

module ViewTests =
    [<Fact>]
    let ``desktop view renders offline without connecting or enabling hardware`` () =
        AppBuilder
            .Configure<App>()
            .UseSkia()
            .UseHeadless(AvaloniaHeadlessPlatformOptions(UseHeadlessDrawing = false))
            .SetupWithoutStarting()
        |> ignore

        let vault =
            { new ICredentialStore with
                member _.Read _ = None
                member _.Write(_, _, _) = ()
                member _.Delete _ = () }

        let settingsPath =
            Path.Combine(Path.GetTempPath(), "Axol.Tests", System.Guid.NewGuid().ToString(), "settings.json")

        let repository = SettingsRepository(settingsPath, vault)

        repository.Save(
            { ConnectionSettings.defaults with
                Username = "user" },
            LoginSecrets("", "")
        )

        let window = MainWindow(repository)
        window.Show()
        Dispatcher.UIThread.RunJobs()

        let connect =
            window.GetVisualDescendants()
            |> Seq.pick (function
                | :? Button as button when button.Content :? string && string button.Content = "Connect" -> Some button
                | _ -> None)

        connect.Focus() |> ignore
        window.KeyPressQwerty(PhysicalKey.Space, RawInputModifiers.None)
        window.KeyReleaseQwerty(PhysicalKey.Space, RawInputModifiers.None)
        Dispatcher.UIThread.RunJobs()

        Assert.True(
            window.GetVisualDescendants()
            |> Seq.exists (function
                | :? TextBlock as label -> label.Text = "OFFLINE"
                | _ -> false)
        )

        Assert.True(
            window.GetVisualDescendants()
            |> Seq.exists (function
                | :? TextBox as box -> box.PasswordChar <> System.Char.MinValue
                | _ -> false)
        )

        AvaloniaHeadlessPlatform.ForceRenderTimerTick()

        use bitmap =
            window.CaptureRenderedFrame()
            |> Option.ofObj
            |> Option.defaultWith (fun () -> failwith "No rendered desktop frame")

        Assert.True(bitmap.PixelSize.Width >= 760)
        Assert.True(bitmap.PixelSize.Height >= 790)
        let directory = Path.GetFullPath(Path.Combine(__SOURCE_DIRECTORY__, "../../temp"))
        Directory.CreateDirectory directory |> ignore
        bitmap.Save(Path.Combine(directory, "controller-preview.png"))
        window.Close()
        let deadline = System.DateTime.UtcNow.AddSeconds 2.0

        while window.IsVisible && System.DateTime.UtcNow < deadline do
            Dispatcher.UIThread.RunJobs()
            System.Threading.Thread.Sleep 10

        Assert.False(window.IsVisible)
