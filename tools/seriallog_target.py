"""PlatformIO command launcher. No firmware dependency and no changes to monitor."""
import subprocess
import sys
from pathlib import Path

Import("env")


def seriallog(source, target, env):
    script = Path(env.subst("$PROJECT_DIR")) / "tools" / "serial_logger.py"
    process = subprocess.Popen([sys.executable, str(script), "--environment", env.subst("$PIOENV")])
    try:
        return process.wait()
    except KeyboardInterrupt:
        # Child shares the console/process group and receives CTRL+C too; allow its finally to finish.
        try:
            process.wait(timeout=3)
        except subprocess.TimeoutExpired:
            process.terminate()
            process.wait()
        return 0


env.AddCustomTarget("seriallog", None, seriallog, title="Serial log",
                    description="Serial console + timestamped session file in logs/ (CTRL+C to stop)")
