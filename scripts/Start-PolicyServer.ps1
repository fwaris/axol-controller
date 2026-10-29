[CmdletBinding()]
param(
 [string]$ModelRoot='D:\s\models\axol-experiments-20261029\cosmos-axol-pretraining\vllm-policy\model'
)
$ErrorActionPreference='Stop'
$root=Split-Path $PSScriptRoot -Parent
if (-not (Test-Path -LiteralPath (Join-Path $ModelRoot 'transformer\diffusion_pytorch_model.safetensors.index.json'))) { throw 'Fine-tuned export missing.' }
docker desktop start
if ($LASTEXITCODE -ne 0) { throw 'Docker engine unavailable.' }
$name='axol-policy-preview'
$exists=docker ps -a --filter "name=^$name$" --format '{{.Names}}'
if ($exists) {
 $mounts=docker inspect $name --format '{{json .Mounts}}' | ConvertFrom-Json
 if (-not ($mounts | Where-Object {$_.Destination -eq '/model' -and $_.Source -eq $ModelRoot -and -not $_.RW})) { throw 'Existing container has different model mounts; inspect before restarting.' }
 $policyRoot=Join-Path $root 'policy'
 if (-not ($mounts | Where-Object {$_.Destination -eq '/opt/axol-policy' -and $_.Source -eq $policyRoot -and -not $_.RW})) { throw 'Existing container has different policy source mounts; inspect before restarting.' }
 docker restart $name
} else {
 $arguments=@('run','-d','--name',$name,'--gpus','all','--shm-size','8g','-p','127.0.0.1:8009:8000','-p','127.0.0.1:8011:8011',
 '--mount',"type=bind,source=$ModelRoot,target=/model,readonly",'--mount',"type=bind,source=$(Join-Path $root 'policy'),target=/opt/axol-policy,readonly",
 '-e','PYTHONPATH=/opt/axol-policy','-e','AXOL_POLICY_EXTENSION=1',
 '-e','HF_HUB_OFFLINE=1','-e','TRANSFORMERS_OFFLINE=1','--entrypoint','/bin/bash','axol-cosmos-vllm-omni:0.30.0','-lc',
 'python3 -u /opt/axol-policy/gateway.py & exec vllm serve /model --omni --served-model-name axol-cosmos-edge --model-class-name Cosmos3OmniDiffusersPipeline --host 0.0.0.0 --port 8000 --init-timeout 1800 --no-guardrails')
 docker @arguments
}
if ($LASTEXITCODE -ne 0) { throw 'Policy container failed; no robot was connected.' }
Write-Output 'Loading local-v1. Check http://127.0.0.1:8011/health. This server cannot move the robot.'
