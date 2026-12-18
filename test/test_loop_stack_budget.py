"""Check target compiler frames, not host ABI estimates (build firmware first)."""
from pathlib import Path
import os

root = Path(__file__).resolve().parents[1]
build = Path(os.environ.get('PLATFORMIO_BUILD_DIR', str(root / '.pio/build')))
if not build.is_absolute():
    build = root / build
sources = build / 'esp32-s3-devkitc-1/src'


def frame(file, signature):
    report = sources / (file + '.su')
    assert report.is_file(), f'Missing {report}: build with -fstack-usage first'
    rows = [line.split('\t') for line in report.read_text().splitlines()
            if signature in line]
    assert len(rows) == 1, (signature, rows)
    assert rows[0][2] == 'static', rows[0]
    return int(rows[0][1])


loop = frame('main.cpp', 'void loop()')
encoder = frame('mqtt_publisher.cpp', 'const telemetry_TelemetryEnvelopeV5&')
# Catch recurrence of the 4096-byte encoder local and large loop snapshot locals.
# These are individual compiler frames, NOT a bound on full runtime stack use.
assert loop <= 1536, f'loop frame grew to {loop} bytes'
assert encoder <= 512, f'v5 encoder frame grew to {encoder} bytes'
print(f'ESP32-S3 stack frames passed: loop={loop}, v5 encoder={encoder} bytes; '
      'runtime high watermark still requires hardware validation')
