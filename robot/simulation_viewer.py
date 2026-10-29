"""Read-only browser view of desktop simulation's measured joints."""
from __future__ import annotations

import argparse
import socket
import time
from pathlib import Path

import numpy as np
import viser
import yourdfpy
from viser.extras import ViserUrdf
from simulation_telemetry import LatestTelemetry

SUFFIXES = ("s1_0", "s2_0", "s3_0", "e1_0", "e2_0", "w1_0", "w2_0")
NAMES = [f"{side}_{joint}" for side in ("left", "right") for joint in SUFFIXES]


def main(urdf_path, port, telemetry_port):
    # No hardware SDK imports and no command endpoint. Bind only loopback.
    receiver = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    receiver.bind(("127.0.0.1", telemetry_port))
    receiver.setblocking(False)
    urdf = yourdfpy.URDF.load(str(urdf_path), mesh_dir=str(urdf_path.parent))
    server = viser.ViserServer(host="127.0.0.1", port=port)
    robot = ViserUrdf(server, urdf_or_path=urdf, root_node_name="/robot")
    order = robot.get_actuated_joint_names()
    if not all(name in order for name in NAMES):
        raise ValueError("Viewer URDF does not match the Axol arm layout")
    indices = [NAMES.index(name) if name in NAMES else -1 for name in order]
    server.scene.add_grid("/grid", width=2., height=2.)
    server.gui.add_markdown("## Axol live simulation\nRead-only measured joints from the F# controller.")
    status = server.gui.add_markdown("**Waiting for Simulation connection.**")
    server.gui.add_markdown("Connect in Simulation, enable arms, apply a proposal, review, then Start. "
                            "Browser interaction never authorizes movement. Stale telemetry retains the last pose.")

    @server.on_client_connect
    def camera(client):
        client.camera.look_at = (0., 0., .43)
        client.camera.position = (1.25, 1.35, .95)

    latest = LatestTelemetry()
    rendered = None
    previous_status = None
    print(f"LIVE_VIEWER_READY http://127.0.0.1:{port}", flush=True)
    try:
        while True:
            # Bound work per frame; UDP receive buffer and latest state bound memory.
            for _ in range(256):
                try:
                    raw, peer = receiver.recvfrom(4096)
                except BlockingIOError:
                    break
                if peer[0] == "127.0.0.1":
                    latest.accept(raw, time.monotonic())
            identity = (latest.generation, latest.sequence)
            if latest.joints is not None and identity != rendered:
                robot.update_cfg(np.array([latest.joints[index] if index >= 0 else 0. for index in indices]))
                rendered = identity
            fresh = latest.fresh(time.monotonic())
            message = ("**Live · Simulation telemetry connected.**" if fresh else
                       "**Telemetry stale / disconnected · last pose retained.**" if latest.joints is not None else
                       "**Waiting for Simulation connection.**")
            if message != previous_status:
                status.content = message
                previous_status = message
            time.sleep(1/30.)
    finally:
        receiver.close()
        server.stop()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--urdf", type=Path, required=True)
    parser.add_argument("--port", type=int, default=8002)
    parser.add_argument("--telemetry-port", type=int, default=8003)
    args = parser.parse_args()
    main(args.urdf, args.port, args.telemetry_port)
