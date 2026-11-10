namespace Axol.Controller.Tests

open System
open System.IO
open System.Text.Json
open Axol.Client
open Axol.Controller
open Xunit

module DesktopLogTests =
    let private withDirectory verify =
        let directory =
            Path.Combine(Path.GetTempPath(), "Axol-log-tests-" + Guid.NewGuid().ToString("N"))

        try
            verify directory
        finally
            if Directory.Exists directory then
                Directory.EnumerateFiles directory |> Seq.iter File.Delete
                Directory.Delete directory

    [<Fact>]
    let ``Authority and desktop transfer failures are recorded at default verbosity`` () =
        withDirectory (fun directory ->
            let log = DesktopLog directory
            let record = DesktopDiagnostics.robotPolicy log
            let arm = (TaskFixtures.ready ReviewInference).Arms.Telemetry.Value

            record
                arm
                """{"kind":"task_feedback","diagnostics":[{"at":1.0,"kind":"authority_packet","outcome":"expired","ui_age_ms":12.0,"receive_gap_ms":610.0,"token":"private-data"},{"at":2.0,"kind":"desktop_exchange_failed","stage":"upload","seconds":12.0,"code":"timeout","images":["private-data"]}]}"""

            log.CloseAsync().GetAwaiter().GetResult()
            let lines = File.ReadAllLines(Path.Combine(directory, "desktop.jsonl"))
            Assert.Equal(2, lines.Length)
            Assert.Contains("receive_gap_ms", lines[0])
            Assert.Contains("610", lines[0])
            Assert.Contains("upload", lines[1])
            Assert.Contains("timeout", lines[1])
            Assert.All(lines, fun line -> Assert.DoesNotContain("private-data", line)))

    [<Fact>]
    let ``Observation retries record exact timing and machine code without image payloads`` () =
        withDirectory (fun directory ->
            let log = DesktopLog directory
            let record = DesktopDiagnostics.robotPolicy log
            let arm = (TaskFixtures.ready ReviewInference).Arms.Telemetry.Value

            record
                arm
                """{"kind":"task_observation_retry","version":1,"code":"history_gap","capture_age_ms":320.5,"sample_gap_ms":212.0,"before_exposure_ms":110.0,"after_exposure_ms":102.0,"history_count":34,"images":["private-data"],"token":"private-data"}"""

            log.CloseAsync().GetAwaiter().GetResult()
            let raw = File.ReadAllText(Path.Combine(directory, "desktop.jsonl"))
            Assert.Contains("history_gap", raw)
            Assert.Contains("320.5", raw)
            Assert.Contains("sample_gap_ms", raw)
            Assert.Contains("before_exposure_ms", raw)
            Assert.Contains("history_count", raw)
            Assert.DoesNotContain("private-data", raw))

    [<Fact>]
    let ``Rolling files keep only the newest entries within the configured byte cap`` () =
        withDirectory (fun directory ->
            let log = DesktopLog(directory, fileBytes = 2048, fileCount = 3)

            for index in 0..49 do
                log.Write(
                    LogInformation,
                    "test",
                    "sample",
                    box
                        {| index = index
                           value = String('a', 200) |}
                )

            log.CloseAsync().GetAwaiter().GetResult()

            let files = Directory.GetFiles(directory, "desktop.jsonl*")
            Assert.Equal(3, files.Length)
            Assert.All(files, fun path -> Assert.InRange(FileInfo(path).Length, 1L, 2048L))
            Assert.True(files |> Array.sumBy (fun path -> FileInfo(path).Length) <= 6144L)
            let lines = files |> Array.collect File.ReadAllLines

            let indices =
                lines
                |> Array.map (fun line ->
                    use document = JsonDocument.Parse line
                    document.RootElement.GetProperty("entry").GetProperty("fields").GetProperty("index").GetInt32())

            Assert.Contains(49, indices)
            Assert.DoesNotContain(0, indices))

    [<Fact>]
    let ``Verbosity changes take effect immediately and persist across reload`` () =
        withDirectory (fun directory ->
            let log = DesktopLog directory
            log.Write(LogDebug, "test", "ignored", null)
            log.Write(LogInformation, "test", "visible", null)
            log.Level <- LogTrace
            log.Write(LogTrace, "test", "verbose", null)
            log.Level <- LogOff
            log.Write(LogError, "test", "disabled", null)
            log.CloseAsync().GetAwaiter().GetResult()

            let text = File.ReadAllText(Path.Combine(directory, "desktop.jsonl"))
            Assert.Contains("visible", text)
            Assert.Contains("verbose", text)
            Assert.DoesNotContain("ignored", text)
            Assert.DoesNotContain("disabled", text)

            let path = Path.Combine(directory, "tasks.json")
            let empty, policy = TaskWorkspaceStore.loadFrom path
            Assert.Equal(LogInformation, empty.DiagnosticVerbosity)

            TaskWorkspaceStore.saveTo
                path
                { empty with
                    DiagnosticVerbosity = LogTrace }
                policy

            let restored, _ = TaskWorkspaceStore.loadFrom path
            Assert.Equal(LogTrace, restored.DiagnosticVerbosity))

    [<Fact>]
    let ``Robot trace records timing once without writing payloads or credentials`` () =
        withDirectory (fun directory ->
            let log = DesktopLog directory
            let record = DesktopDiagnostics.robotPolicy log
            let arm = (TaskFixtures.ready ReviewInference).Arms.Telemetry.Value

            let raw =
                """{"kind":"task_feedback","token":"private-data","diagnostics":[{"kind":"handoff","at":10.0,"seconds":0.42,"token":"private-data"},{"kind":"joint_tracking_failure","at":10.2,"joint":"left_shoulder_1","reason":"Task joint tracking exceeded two degrees","error_deg":2.2,"images":["private-data"]}]}"""

            record arm raw
            record arm raw
            log.CloseAsync().GetAwaiter().GetResult()
            let lines = File.ReadAllLines(Path.Combine(directory, "desktop.jsonl"))
            Assert.Equal(2, lines.Length)
            Assert.Contains("0.42", lines[0])
            Assert.Contains("left_shoulder_1", lines[1])
            Assert.All(lines, fun line -> Assert.DoesNotContain("private-data", line)))

    [<Fact>]
    let ``Recovery surface failures retain numeric reasons at default verbosity`` () =
        withDirectory (fun directory ->
            let log = DesktopLog directory
            let record = DesktopDiagnostics.robotPolicy log
            let arm = (TaskFixtures.ready ReviewInference).Arms.Telemetry.Value

            record
                arm
                """{"kind":"task_motion_diagnostics","reason":"Upward recovery measured left_finger_1 is 0.5746 m; requires 0.5748 m; hold retained","diagnostics":[{"kind":"tip_height_violation","at":11.0,"measured_part":"left_finger_1","measured_height_m":0.5799,"target_part":"right_elbow","target_height_m":0.585,"reason":"Upward recovery measured left_finger_1 is 0.5746 m; requires 0.5748 m; hold retained"}]}"""

            log.CloseAsync().GetAwaiter().GetResult()
            let lines = File.ReadAllLines(Path.Combine(directory, "desktop.jsonl"))
            Assert.Equal(2, lines.Length)
            Assert.All(lines, fun line -> Assert.Contains("left_finger_1", line))
            use entry = JsonDocument.Parse lines[1]
            Assert.Contains("measured_height_m", lines[1])
            Assert.Contains("0.5799", lines[1])
            Assert.Contains("target_height_m", lines[1])
            Assert.Contains("right_elbow", lines[1])
            Assert.Equal("Error", entry.RootElement.GetProperty("entry").GetProperty("level").GetString())
            Assert.Equal("[details in Axol]", DesktopDiagnostics.robotReason "Upward recovery password=private"))
