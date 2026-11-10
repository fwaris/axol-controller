"""Register the Axol recipe and run NVIDIA's trainer unchanged."""
import runpy
import training.experiment  # noqa: F401

if __name__ == "__main__":
    runpy.run_module("cosmos_framework.scripts.train", run_name="__main__")
