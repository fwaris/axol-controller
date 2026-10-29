namespace Axol.Client

open System
open System.IO
open System.Security.Cryptography
open System.Threading
open System.Threading.Tasks

type DeploymentArtifact =
    { Name: string
      Length: int64
      Sha256: string
      Executable: bool
      OpenRead: unit -> Stream }

type RemoteArtifact =
    { Length: int64
      Sha256: string
      Executable: bool }

/// The transport owns SSH/SFTP resources; deployment policy is independently testable.
type IArtifactStore =
    abstract Inspect: string list * CancellationToken -> Task<Map<string, RemoteArtifact>>
    abstract Upload: string * Stream * CancellationToken -> Task
    abstract Commit: string * string * bool -> unit
    abstract DeleteTemporary: string -> unit

module AdapterDeployment =
    let artifact (name: string) executable (openRead: unit -> Stream) =
        if
            String.IsNullOrWhiteSpace name
            || name.Contains('/')
            || name.Contains('\\')
            || name = "."
            || name = ".."
        then
            invalidArg (nameof name) "An adapter artifact must have a simple file name."

        use stream = openRead ()

        { Name = name
          Length = stream.Length
          Sha256 = SHA256.HashData stream |> Convert.ToHexStringLower
          Executable = executable
          OpenRead = openRead }

    let matches (expected: DeploymentArtifact) (actual: RemoteArtifact) =
        expected.Length = actual.Length
        && String.Equals(expected.Sha256, actual.Sha256, StringComparison.OrdinalIgnoreCase)

    let deploy (store: IArtifactStore) (artifacts: DeploymentArtifact list) progress (token: CancellationToken) =
        task {
            token.ThrowIfCancellationRequested()
            let! current = store.Inspect(artifacts |> List.map _.Name, token)

            let changed =
                artifacts
                |> List.filter (fun item ->
                    Map.tryFind item.Name current
                    |> Option.exists (fun actual -> matches item actual && (not item.Executable || actual.Executable))
                    |> not)

            let staged =
                changed
                |> List.map (fun item -> item, $".{item.Name}.upload-{Guid.NewGuid():N}")

            try
                for item, temporary in staged do
                    token.ThrowIfCancellationRequested()
                    progress $"Uploading {item.Name} ({float item.Length / 1048576.0:F1} MiB)…"
                    use stream = item.OpenRead()
                    do! store.Upload(temporary, stream, token)

                if not staged.IsEmpty then
                    progress "Verifying uploaded adapter hashes before installation…"
                    let! uploaded = store.Inspect(staged |> List.map snd, token)

                    for item, temporary in staged do
                        if not (Map.tryFind temporary uploaded |> Option.exists (matches item)) then
                            raise (
                                IOException $"Uploaded {item.Name} failed SHA256 verification; previous file preserved."
                            )

                    // Cancellation before commit leaves every destination intact. Once commit
                    // begins, finish the short atomic-rename batch before observing cancellation.
                    token.ThrowIfCancellationRequested()

                    for item, temporary in staged do
                        store.Commit(temporary, item.Name, item.Executable)

                progress
                    $"Adapter files verified: {artifacts.Length - changed.Length} unchanged, {changed.Length} updated."
            finally
                for _, temporary in staged do
                    try
                        store.DeleteTemporary temporary
                    with _ ->
                        () // A disconnected transport may leave only uniquely named staging files.
        }

module ConnectionBudgets =
    let deployment = TimeSpan.FromMinutes 5.0
    let robotStartup = TimeSpan.FromSeconds 60.0
    let handshake = TimeSpan.FromSeconds 6.0
    let overall = deployment + robotStartup + handshake + TimeSpan.FromSeconds 10.0
