[CmdletBinding()]
param(
    [string]$ModelRoot='D:\s\models\axol-cartesian-experiment\exports\cartesian-1000\model',
    [ValidateSet('Continuous','OneChunk')][string]$Execution='Continuous',
    [switch]$Build
)
$ErrorActionPreference='Stop'
$root=Split-Path $PSScriptRoot -Parent
$modelPath=(Resolve-Path -LiteralPath $ModelRoot).Path
$contract=Get-Content -LiteralPath (Join-Path $modelPath 'axol-action-contract.json') -Raw | ConvertFrom-Json
if ($contract.representation -ne 'axol_cartesian_tools_v1' -or $contract.raw_action_dim -ne 20) { throw 'Cartesian export required.' }
$served='axol-cartesian-v1-'+$contract.contract_id.Substring(0,12)+'-iter-1000'
$wireExecution=if ($Execution -eq 'Continuous') { 'continuous_v1' } else { 'single_chunk_v1' }
$image='axol-policy-vllm:0.30.0-cartesian-continuous.1'
$name=if ($Execution -eq 'Continuous') { 'axol-cartesian-continuous' } else { 'axol-cartesian-single-chunk-v2' }
docker image inspect $image > $null 2>&1
if ($Build -or $LASTEXITCODE -ne 0) {
    docker build -t $image -f (Join-Path $root 'policy\Dockerfile.cartesian') (Join-Path $root 'policy')
    if ($LASTEXITCODE -ne 0) { throw 'Cartesian image build failed.' }
}
$exists=docker ps -a --filter "name=^$name$" --format '{{.Names}}'
if ($exists) {
    $current=(docker inspect $name | ConvertFrom-Json)[0]
    $imageId=docker image inspect $image --format '{{.Id}}'
    $mount=$current.Mounts | Where-Object { $_.Destination -eq '/model' -and -not $_.RW }
    if ($current.Image -ne $imageId -or -not $mount -or
        -not [string]::Equals($mount.Source,$modelPath,[StringComparison]::OrdinalIgnoreCase) -or
        $current.Config.Env -notcontains "AXOL_EXECUTION=$wireExecution" -or
        $current.Config.Env -notcontains "AXOL_SERVED_MODEL=$served") { throw 'Existing container differs; inspect before replacing.' }
    if (-not $current.State.Running) { docker start $name; if ($LASTEXITCODE -ne 0) { throw 'Container start failed.' } }
} else {
    docker run -d --name $name --gpus all --ipc host -p '127.0.0.1:8010:8000' `
        --mount "type=bind,source=$modelPath,target=/model,readonly" `
        -e 'AXOL_ACTION_CONTRACT=/model/axol-action-contract.json' -e "AXOL_SERVED_MODEL=$served" `
        -e "AXOL_EXECUTION=$wireExecution" $image serve /model --omni --served-model-name $served `
        --model-class-name Cosmos3OmniDiffusersPipeline --host 0.0.0.0 --port 8000 --init-timeout 1800 --no-guardrails
    if ($LASTEXITCODE -ne 0) { throw 'Cartesian container launch failed; existing containers are retained.' }
}
Write-Output "Cartesian $Execution service: http://127.0.0.1:8010. Model loading grants no robot authority."
