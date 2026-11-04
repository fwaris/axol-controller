FROM vllm/vllm-openai:v0.30.0
# Keep the known-working GPU runtime; add the matching released Omni server.
RUN python3 -c "import importlib.metadata as m; names=['vllm','torch','torchvision','torchaudio']; open('/tmp/gpu-constraints.txt','w').write('\n'.join(n+'=='+m.version(n) for n in names))" \
    && python3 -m pip install --no-cache-dir -c /tmp/gpu-constraints.txt 'vllm-omni==0.30.0'
ENV PYTHONPATH=/opt/axol-policy
ENV AXOL_POLICY_EXTENSION=1
ENTRYPOINT ["vllm"]
