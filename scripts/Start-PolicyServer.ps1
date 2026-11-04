[CmdletBinding()]
param(
    [string]$ModelRoot='D:\s\models\axol-experiments-20261029\cosmos-axol-pretraining\vllm-policy\model',
    [string]$FrameworkRoot='D:\s\repos\Cosmos-Framework',
    [switch]$Build
)
$ErrorActionPreference='Stop'
$root=Split-Path $PSScriptRoot -Parent
$containerName='axol-policy-preview'
$imageName='axol-policy-vllm:0.30.0-direct.1'
$modelPath=(Resolve-Path -LiteralPath $ModelRoot).Path
if (-not (Test-Path -LiteralPath (Join-Path $modelPath 'transformer\diffusion_pytorch_model.safetensors.index.json'))) { throw 'Fine-tuned export missing.' }
docker info --format '{{.ServerVersion}}' > $null 2>&1
if ($LASTEXITCODE -ne 0) { docker desktop start; if ($LASTEXITCODE -ne 0) { throw 'Docker engine unavailable.' } }
docker image inspect $imageName > $null 2>&1
if ($Build -or $LASTEXITCODE -ne 0) {
    $frameworkPath=(Resolve-Path -LiteralPath $FrameworkRoot).Path
    $frameworkRevision=git -C $frameworkPath rev-parse HEAD
    if ($LASTEXITCODE -ne 0 -or $frameworkRevision -ne '7738e9e7969e30160163b9d7941782fefd6eaa5c') { throw 'Expected the pinned Cosmos-Framework revision for the vLLM policy sampler.' }
    docker build --build-context "cosmos-framework=$frameworkPath" -t $imageName -f (Join-Path $root 'policy\Dockerfile') (Join-Path $root 'policy')
    if ($LASTEXITCODE -ne 0) { throw 'Could not build direct-vLLM policy image.' }
}
$imageId=docker image inspect $imageName --format '{{.Id}}'
$exists=docker ps -a --filter "name=^$containerName$" --format '{{.Names}}'
if ($exists) {
    $current=(docker inspect $containerName | ConvertFrom-Json)[0]
    $modelMount=$current.Mounts | Where-Object { $_.Destination -eq '/model' -and -not $_.RW }
    if (-not $modelMount -or -not [string]::Equals($modelMount.Source,$modelPath,[StringComparison]::OrdinalIgnoreCase)) { throw 'Existing container has different model mounts; inspect before replacing.' }
    $direct=$current.Image -eq $imageId -and $current.Config.Entrypoint[0] -eq 'vllm' -and
        -not $current.HostConfig.PortBindings.'8011/tcp' -and
        ($current.HostConfig.PortBindings.'8000/tcp' | Where-Object { $_.HostIp -eq '127.0.0.1' -and $_.HostPort -eq '8009' })
    if ($direct) {
        if (-not $current.State.Running) { docker start $containerName; if ($LASTEXITCODE -ne 0) { throw 'Policy container did not start.' } }
        Write-Output 'Direct vLLM policy service: http://127.0.0.1:8009. No hardware is initialized.'
        exit 0
    }
    # Migrate only the known application-owned policy container. Preserve a rollback copy.
    if ($current.Config.Image -notin @('axol-cosmos-vllm-omni:0.30.0',$imageName) -or
        ($current.Config.Cmd -join ' ') -notmatch 'vllm|/model') { throw 'Unrecognized policy container; inspect before replacing.' }
    $rollbackName=$containerName+'-rollback-'+(Get-Date -Format 'yyyyMMddHHmmss')
    docker stop --timeout 30 $containerName
    if ($LASTEXITCODE -ne 0) { throw 'Could not stop old policy container.' }
    docker rename $containerName $rollbackName
    if ($LASTEXITCODE -ne 0) { throw 'Could not preserve rollback container.' }
}
docker run -d --name $containerName --gpus all --shm-size 8g `
    -p '127.0.0.1:8009:8000' --mount "type=bind,source=$modelPath,target=/model,readonly" $imageName
if ($LASTEXITCODE -ne 0) {
    if ($rollbackName) { docker rename $rollbackName $containerName; docker start $containerName }
    throw 'Direct policy container failed; previous container restored when possible.'
}
Write-Output 'Loading direct vLLM at http://127.0.0.1:8009; wait for /health and the versioned /v1/models entry. No hardware is initialized.'
