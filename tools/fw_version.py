"""PlatformIO pre-script: define WAVECAR_FW_VERSION from git (<=23 chars), "unknown" if unavailable."""
import subprocess
Import("env")  # noqa: F821

def _version():
    try:
        out = subprocess.run(["git", "describe", "--tags", "--always", "--dirty", "--abbrev=7"],
                             cwd=env["PROJECT_DIR"], capture_output=True, text=True, timeout=10)  # noqa: F821
        text = out.stdout.strip() if out.returncode == 0 else ""
    except Exception:
        text = ""
    return (text or "unknown")[:23]

env.Append(CPPDEFINES=[("WAVECAR_FW_VERSION", env.StringifyMacro(_version()))])  # noqa: F821
