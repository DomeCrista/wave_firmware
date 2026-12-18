"""Serial console + lossless session file; no firmware changes or reset commands."""
from __future__ import annotations

import argparse
import configparser
from dataclasses import dataclass
from datetime import datetime
import fnmatch
import importlib
import os
from pathlib import Path
import signal
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
CHUNK_SIZE = 512


@dataclass
class Settings:
    port: str = ""
    baud: int = 115200
    timestamps: bool = False
    dtr: bool = False
    rts: bool = False
    retry_seconds: float = 1.0


def boolean(value):
    normalized = str(value).strip().lower()
    if normalized in ("1", "true", "yes", "on"):
        return True
    if normalized in ("0", "false", "no", "off", ""):
        return False
    raise ValueError("Invalid boolean: " + str(value))


def project_settings(root, environment=None):
    """Use PlatformIO's own interpolation/inheritance when running in its Python."""
    ini = root / "platformio.ini"
    try:
        from platformio.project.config import ProjectConfig
    except ImportError:
        config = configparser.ConfigParser(interpolation=None)
        config.read(str(ini), encoding="utf-8")
        if not environment:
            defaults = config.get("platformio", "default_envs", fallback="").replace(",", " ").split()
            environment = defaults[0] if defaults else next(
                (s[4:] for s in config.sections() if s.startswith("env:")), None)
        section = "env:" + environment if environment else "env"
        if environment and not config.has_section(section):
            raise ValueError("Unknown PlatformIO environment: " + environment)
        # Simple standalone INI only; never silently misinterpret PlatformIO inheritance.
        if config.has_option(section, "extends") or config.has_option("platformio", "extra_configs"):
            raise ValueError("Use PlatformIO's Python to resolve extends/extra_configs")

        def get(name, default):
            value = config.get(section, name, fallback=config.get("env", name, fallback=default))
            if "${" in str(value):
                raise ValueError("Use PlatformIO's Python to resolve " + name)
            return value
    else:
        config = ProjectConfig(str(ini))
        environment = environment or config.get_default_env()
        section = "env:" + environment if environment else "env"
        if environment and environment not in config.envs():
            raise ValueError("Unknown PlatformIO environment: " + environment)

        def get(name, default):
            return config.get(section, name, default)

    return Settings(
        port=str(get("monitor_port", "") or ""),
        baud=int(get("monitor_speed", 115200)),
        timestamps=boolean(get("custom_seriallog_timestamps", "no")),
        dtr=boolean(get("monitor_dtr", "no")),
        rts=boolean(get("monitor_rts", "no")),
    )


class PortResolver:
    def __init__(self, configured, list_ports):
        self.configured = configured
        self.list_ports = list_ports
        self.identity = None
        self.last_port = None

    def __call__(self):
        ports = list(self.list_ports())
        if self.identity:
            for port in ports:
                if (port.vid, port.pid, port.serial_number) == self.identity:
                    self.last_port = port.device
                    return port.device
            return self.last_port  # Do not switch to another attached device during a reconnect.
        if self.configured:
            if any(char in self.configured for char in "*?["):
                matches = [p.device for p in ports if fnmatch.fnmatchcase(p.device.upper(), self.configured.upper())]
                if len(matches) != 1:
                    raise OSError("monitor_port pattern must match one device: " + self.configured)
                return matches[0]
            return self.configured
        try:
            from platformio.device.finder import SerialPortFinder
        except ImportError:
            candidates = [p for p in ports if p.vid in (0x303A, 0x10C4, 0x1A86, 0x0403)
                          or "esp32" in (p.description or "").lower()]
            candidates = candidates or ports
            if len(candidates) > 1:
                raise OSError("Multiple serial devices; specify --port or monitor_port")
            selected = candidates[0].device if candidates else None
        else:
            # Same finder as pio device monitor, without probe-opening/resetting ports.
            selected = SerialPortFinder(ensure_ready=False, timeout=0).find()
        self.last_port = selected or "COM3"
        for port in ports:
            if port.device == selected and port.serial_number:
                self.identity = (port.vid, port.pid, port.serial_number)
                break
        return self.last_port


def create_log(directory, clock):
    directory.mkdir(parents=True, exist_ok=True)
    stem = "serial_" + clock().strftime("%Y-%m-%d_%H-%M-%S")
    index = 0
    while True:
        path = directory / (stem + ("_%02d" % index if index else "") + ".log")
        try:
            return path, path.open("xb", buffering=4096)
        except FileExistsError:
            index += 1


class Tee:
    """Bounded chunks, no line buffer, and CR/LF preserved even across reads."""
    def __init__(self, file, console, timestamps, clock):
        self.file, self.console = file, console
        self.timestamps, self.clock = timestamps, clock
        self.line_start, self.after_cr = True, False

    def write(self, data):
        if self.timestamps:
            output = bytearray()
            for byte in data:
                if self.line_start and not (self.after_cr and byte == 10):
                    output.extend(("[" + self.clock().strftime("%Y-%m-%d %H:%M:%S.%f")[:-3] + "] ").encode("ascii"))
                output.append(byte)
                self.line_start = byte in (10, 13)
                self.after_cr = byte == 13
            data = bytes(output)
        self.file.write(data)
        self.file.flush()
        self.console.write(data)
        self.console.flush()


def run_logger(settings, serial_api, resolve_port, log_directory, console=None,
               clock=datetime.now, sleep=time.sleep):
    console = console if console is not None else sys.stdout.buffer
    path, file = create_log(log_directory, clock)
    connection = None
    port = settings.port or "auto (fallback COM3)"
    def close_serial():
        if connection is not None:
            try:
                connection.close()
            except (serial_api.SerialException, OSError) as error:
                print("Serial close: " + str(error), file=sys.stderr, flush=True)

    try:
        try:
            port = resolve_port()
        except OSError:
            pass  # Detection can recover in the connection loop below.
        print("Serial logger started\nPort: %s\nBaud: %s\nFormat: 8N1\nLog file: %s" %
              (port, settings.baud, path), flush=True)
        tee = Tee(file, console, settings.timestamps, clock)
        while True:
            try:
                if connection is None:
                    port = resolve_port()
                    connection = serial_api.Serial(port=None, baudrate=settings.baud,
                        bytesize=serial_api.EIGHTBITS, parity=serial_api.PARITY_NONE,
                        stopbits=serial_api.STOPBITS_ONE, timeout=0.2,
                        xonxoff=False, rtscts=False, dsrdtr=False)
                    connection.dtr, connection.rts = settings.dtr, settings.rts
                    connection.port = port
                    connection.open()
                    print("Serial connected: " + port, file=sys.stderr, flush=True)
                data = connection.read(max(1, min(connection.in_waiting, CHUNK_SIZE)))
            except (serial_api.SerialException, OSError) as error:
                print("[%s] Serial error (%s): %s; retry in %.1fs" %
                      (clock().isoformat(timespec="milliseconds"), port, error, settings.retry_seconds),
                      file=sys.stderr, flush=True)
                if connection is not None:
                    close_serial()
                    connection = None
                sleep(settings.retry_seconds)
                continue
            if data:
                tee.write(data)  # File/stdout failures are fatal, never treated as serial disconnects.
    except KeyboardInterrupt:
        pass
    finally:
        try:
            close_serial()
        finally:
            try:
                file.flush()
            finally:
                file.close()
                print("\nSerial logger stopped\nLog saved to: " + str(path), flush=True)
    return path


def serial_module():
    try:
        return importlib.import_module("serial")
    except ImportError:
        core = Path(os.environ.get("PLATFORMIO_CORE_DIR", str(Path.home() / ".platformio")))
        for candidate in (core / "penv/Scripts/python.exe", core / "penv/bin/python"):
            if candidate.is_file() and candidate.resolve() != Path(sys.executable).resolve():
                os.execv(str(candidate), [str(candidate), str(Path(__file__).resolve()), *sys.argv[1:]])
        raise RuntimeError("pyserial missing. Use PlatformIO's Python or run: python -m pip install pyserial")


def interrupt(*_):
    raise KeyboardInterrupt


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--environment", "-e", help="PlatformIO environment (default_envs by default)")
    parser.add_argument("--port", "-p", help="Override monitor_port, e.g. COM3")
    parser.add_argument("--baud", "-b", type=int, help="Override monitor_speed (fallback 115200)")
    timestamps = parser.add_mutually_exclusive_group()
    timestamps.add_argument("--timestamps", dest="timestamps", action="store_true")
    timestamps.add_argument("--no-timestamps", dest="timestamps", action="store_false")
    parser.set_defaults(timestamps=None)
    args = parser.parse_args(argv)
    try:
        serial_api = serial_module()
        from serial.tools import list_ports
        settings = project_settings(ROOT, args.environment)
        if args.port is not None:
            settings.port = args.port
        if args.baud is not None:
            settings.baud = args.baud
        if settings.baud <= 0:
            raise ValueError("Baud must be positive")
        if args.timestamps is not None:
            settings.timestamps = args.timestamps
        if hasattr(signal, "SIGTERM"):
            signal.signal(signal.SIGTERM, interrupt)
        run_logger(settings, serial_api, PortResolver(settings.port, list_ports.comports), ROOT / "logs")
        return 0
    except (OSError, ValueError, RuntimeError) as error:
        print("Serial logger: " + str(error), file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
