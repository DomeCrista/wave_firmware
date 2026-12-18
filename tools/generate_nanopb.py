"""Regenerate checked-in nanopb bindings (nanopb 0.4.9.1, grpcio-tools required)."""
from pathlib import Path
import subprocess
import sys

root = Path(__file__).resolve().parents[1]
output = root / "lib" / "TelemetryProto" / "src"
output.mkdir(parents=True, exist_ok=True)
subprocess.run([
    sys.executable, "-m", "nanopb.generator.nanopb_generator",
    "-I", str(root / "proto"), "-D", str(output),
    *(str(root / "proto" / name) for name in (
        "telemetry.proto", "mobile_network.proto", "device_health.proto", "radio_diagnostics.proto", "driving_v3.proto")),
], check=True)
