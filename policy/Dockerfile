# Bootstrap the pinned GPU runtime with Dockerfile.runtime when not already installed.
ARG GPU_RUNTIME_IMAGE=axol-cosmos-vllm-omni:0.30.0
FROM ${GPU_RUNTIME_IMAGE}
# Only the in-process Axol embodiment extension is included. No gateway/HTTP server.
COPY axol_extension.py axol_rtc.py cartesian_contract.py axol_contract_api.py sitecustomize.py /opt/axol-policy/
# vLLM's policy sampler imports these pinned numerical helpers; no framework server runs.
COPY --from=cosmos-framework /cosmos_framework /opt/cosmos-framework/cosmos_framework
COPY --from=cosmos-framework /LICENSE /NOTICE /opt/cosmos-framework/
ENV PYTHONPATH=/opt/axol-policy:/opt/cosmos-framework
ENV AXOL_POLICY_EXTENSION=1
ENV HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1
RUN python3 -c "from cosmos_framework.model.generator.diffusion.samplers.fm_solvers_unipc import FlowUniPCMultistepScheduler"
LABEL bot.almond.axol.framework="7738e9e7969e30160163b9d7941782fefd6eaa5c"
EXPOSE 8000
LABEL bot.almond.axol.policy.contract="direct-v1" bot.almond.axol.checkpoint="local-v1/iter_000001000"
ENTRYPOINT ["vllm"]
CMD ["serve","/model","--omni","--served-model-name","axol-local-v1-iter_000001000","--model-class-name","Cosmos3OmniDiffusersPipeline","--host","0.0.0.0","--port","8000","--init-timeout","1800","--no-guardrails"]
