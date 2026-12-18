"""PC-only logger tests: no physical COM port is opened."""
import contextlib
from datetime import datetime
import io
from pathlib import Path
import sys
import tempfile
import types
import unittest
import runpy
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import serial_logger as logger

NOW = datetime(2026, 10, 16, 0, 55, 12, 345000)


class SerialError(OSError):
    pass


class Transport:
    def __init__(self, reads=(), open_error=None, close_error=None):
        self.reads = iter(reads)
        self.open_error, self.close_error = open_error, close_error
        self.closed = False
        self.in_waiting = 9000
        self.sizes = []

    def open(self):
        if self.open_error:
            raise self.open_error

    def read(self, size):
        self.sizes.append(size)
        event = next(self.reads, KeyboardInterrupt())
        if isinstance(event, BaseException):
            raise event
        return event

    def close(self):
        self.closed = True
        if self.close_error:
            raise self.close_error


class SerialApi:
    SerialException, EIGHTBITS, PARITY_NONE, STOPBITS_ONE = SerialError, 8, "N", 1

    def __init__(self, *transports):
        self.transports = iter(transports)
        self.calls = []

    def Serial(self, **kwargs):
        self.calls.append(kwargs)
        return next(self.transports)


class FlushedBytes(io.BytesIO):
    def __init__(self):
        super().__init__()
        self.flushes = 0

    def flush(self):
        self.flushes += 1


class LoggerTests(unittest.TestCase):
    def run_session(self, directory, api, settings=None, sleep=lambda _: None):
        console, messages, errors = io.BytesIO(), io.StringIO(), io.StringIO()
        with contextlib.redirect_stdout(messages), contextlib.redirect_stderr(errors):
            path = logger.run_logger(settings or logger.Settings(port="COM3"), api, lambda: "COM3",
                                     directory, console=console, clock=lambda: NOW, sleep=sleep)
        return path, console.getvalue(), messages.getvalue(), errors.getvalue()

    def test_com3_console_file_ctrl_c_and_creation(self):
        data = b"I (1) MODEM: pronto\r\nUTF-8: \xc3\xa8\npartial\xff"
        transport = Transport([data[:5], data[5:], KeyboardInterrupt()])
        api = SerialApi(transport)
        with tempfile.TemporaryDirectory() as root:
            path, console, messages, errors = self.run_session(Path(root) / "logs", api)
            self.assertEqual(path.name, "serial_2026-10-16_00-55-12.log")
            self.assertEqual(path.read_bytes(), data)
            self.assertEqual(console, data)
            self.assertIn("Port: COM3", messages)
            self.assertIn("Serial logger stopped", messages)
            self.assertIn("Log saved to: " + str(path), messages)
            self.assertTrue(transport.closed)
            self.assertEqual(transport.port, "COM3")
            self.assertFalse(transport.dtr)
            self.assertFalse(transport.rts)
            self.assertTrue(all(size <= 512 for size in transport.sizes))
            self.assertEqual(api.calls[0], dict(port=None, baudrate=115200, bytesize=8, parity="N",
                stopbits=1, timeout=0.2, xonxoff=False, rtscts=False, dsrdtr=False))

    def test_flush_and_timestamps_split_crlf_and_long_lines(self):
        file, console = FlushedBytes(), FlushedBytes()
        tee = logger.Tee(file, console, True, lambda: NOW)
        tee.write(b"a\r")
        tee.write(b"\nb\nc")
        prefix = b"[2026-10-16 00:55:12.345] "
        self.assertEqual(file.getvalue(), prefix + b"a\r\n" + prefix + b"b\n" + prefix + b"c")
        self.assertEqual(file.getvalue(), console.getvalue())
        self.assertEqual(file.flushes, 2)
        for _ in range(100):
            tee.write(b"x" * 512)
        self.assertEqual(file.getvalue().count(prefix), 3)  # No giant pending line buffer.
        self.assertEqual(file.flushes, 102)

    def test_unavailable_disconnect_reconnect_and_close_error(self):
        missing = Transport(open_error=SerialError("port unavailable"))
        disconnected = Transport([b"one\r", SerialError("USB disconnected")], close_error=SerialError("already gone"))
        reconnected = Transport([b"\ntwo\n", KeyboardInterrupt()])
        sleeps = []
        with tempfile.TemporaryDirectory() as root:
            path, console, messages, errors = self.run_session(Path(root), SerialApi(missing, disconnected, reconnected), sleep=sleeps.append)
            self.assertEqual(path.read_bytes(), b"one\r\ntwo\n")
            self.assertEqual(console, path.read_bytes())
            self.assertEqual(sleeps, [1.0, 1.0])
            self.assertIn("port unavailable", errors)
            self.assertIn("USB disconnected", errors)
            self.assertIn("already gone", errors)
            self.assertTrue(all(t.closed for t in (missing, disconnected, reconnected)))

    def test_ctrl_c_during_retry_and_open(self):
        for transport in (Transport(open_error=SerialError("busy")), Transport(open_error=KeyboardInterrupt())):
            def interrupt(_):
                raise KeyboardInterrupt
            with tempfile.TemporaryDirectory() as root:
                path, _, messages, _ = self.run_session(Path(root), SerialApi(transport), sleep=interrupt)
                self.assertTrue(transport.closed)
                self.assertEqual(path.read_bytes(), b"")
                self.assertIn("Log saved to:", messages)

    def test_sessions_never_overwrite(self):
        with tempfile.TemporaryDirectory() as root:
            a, first = logger.create_log(Path(root), lambda: NOW)
            with first:
                first.write(b"previous")
            b, second = logger.create_log(Path(root), lambda: NOW)
            second.close()
            self.assertNotEqual(a, b)
            self.assertEqual(b.name, "serial_2026-10-16_00-55-12_01.log")
            self.assertEqual(a.read_bytes(), b"previous")

    def test_config_and_environment(self):
        with tempfile.TemporaryDirectory() as root:
            path = Path(root)
            (path / "platformio.ini").write_text("[platformio]\ndefault_envs = dev\n[env]\nmonitor_speed=57600\n"
                "[env:dev]\nmonitor_port=COM12\nmonitor_speed=115200\ncustom_seriallog_timestamps=yes\n"
                "monitor_dtr=0\nmonitor_rts=1\n", encoding="utf-8")
            settings = logger.project_settings(path)
            self.assertEqual((settings.port, settings.baud, settings.timestamps), ("COM12", 115200, True))
            self.assertFalse(settings.dtr)
            self.assertTrue(settings.rts)
            with self.assertRaises(ValueError):
                logger.project_settings(path, "missing")

    def test_detect_and_pin_usb_identity_across_com_change(self):
        def port(device, serial):
            return types.SimpleNamespace(device=device, vid=0x303A, pid=0x1001, serial_number=serial, description="ESP32")
        devices = [port("COM3", "our-board")]
        finder = mock.Mock()
        finder.find.return_value = "COM3"
        with mock.patch.dict(sys.modules, {"platformio.device.finder": types.SimpleNamespace(SerialPortFinder=lambda **_: finder)}):
            resolver = logger.PortResolver("", lambda: devices)
            self.assertEqual(resolver(), "COM3")
            devices[:] = [port("COM7", "other-board")]
            self.assertEqual(resolver(), "COM3")  # Retry our board; do not capture someone else's device.
            devices.append(port("COM12", "our-board"))
            self.assertEqual(resolver(), "COM12")
            self.assertEqual(logger.PortResolver("COM4", lambda: devices)(), "COM4")
            self.assertEqual(logger.PortResolver("COM1?", lambda: devices)(), "COM12")

    def test_stdout_failure_still_saves_received_bytes_and_closes(self):
        console = mock.Mock()
        console.write.side_effect = BrokenPipeError("closed terminal")
        transport = Transport([b"saved\r\n"])
        with tempfile.TemporaryDirectory() as root, contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
            with self.assertRaises(BrokenPipeError):
                logger.run_logger(logger.Settings(), SerialApi(transport), lambda: "COM3", Path(root), console=console, clock=lambda: NOW)
            self.assertTrue(transport.closed)
            self.assertEqual(next(Path(root).glob("*.log")).read_bytes(), b"saved\r\n")

    def test_fallback_config_defaults_without_platformio(self):
        original_import = __import__
        def import_without_platformio(name, *args, **kwargs):
            if name.startswith("platformio"):
                raise ImportError(name)
            return original_import(name, *args, **kwargs)
        with tempfile.TemporaryDirectory() as root, mock.patch("builtins.__import__", side_effect=import_without_platformio):
            path = Path(root)
            (path / "platformio.ini").write_text("[env:dev]\nboard=esp32-s3-devkitc-1\n", encoding="utf-8")
            settings = logger.project_settings(path)
            self.assertEqual((settings.port, settings.baud, settings.timestamps), ("", 115200, False))
            self.assertEqual(logger.PortResolver("", lambda: [])(), "COM3")

    def test_platformio_target_has_no_firmware_dependency(self):
        env = mock.Mock()
        root = str(Path(__file__).resolve().parents[1])
        env.subst.side_effect = lambda value: {"$PROJECT_DIR": root, "$PIOENV": "esp32-s3-devkitc-1"}[value]
        script = Path(root) / "tools/seriallog_target.py"
        scope = {"env": env, "Import": lambda _: None}
        target = runpy.run_path(str(script), init_globals=scope)
        args, _ = env.AddCustomTarget.call_args
        self.assertEqual(args[:2], ("seriallog", None))
        with mock.patch.object(target["subprocess"], "Popen") as launch:
            launch.return_value.wait.return_value = 0
            self.assertEqual(target["seriallog"](None, None, env), 0)
            self.assertEqual(launch.call_args.args[0], [sys.executable, str(Path(root) / "tools/serial_logger.py"),
                                                       "--environment", "esp32-s3-devkitc-1"])
            launch.return_value.wait.side_effect = [KeyboardInterrupt(), 0]
            self.assertEqual(target["seriallog"](None, None, env), 0)


if __name__ == "__main__":
    unittest.main()
