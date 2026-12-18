"""Verify restored original layout, including actual build/baseline binaries."""
from pathlib import Path
import os
import struct
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
ORIGINAL = [('nvs', 0x9000, 0x5000), ('otadata', 0xe000, 0x2000),
            ('app0', 0x10000, 0x330000), ('app1', 0x340000, 0x330000),
            ('spiffs', 0x670000, 0x180000), ('coredump', 0x7f0000, 0x10000)]


def decode(path):
    data = path.read_bytes()
    result = []
    for offset in range(0, len(data) - 31, 32):
        magic, _, _, address, size, label, _ = struct.unpack_from('<HBBII16sI', data, offset)
        if magic != 0x50aa:
            break
        result.append((label.rstrip(b'\0').decode(), address, size))
    return result


class OriginalPartitions(unittest.TestCase):
    def test_original_build_layout(self):
        self.assertNotIn('board_build.partitions', (ROOT/'platformio.ini').read_text())
        self.assertFalse((ROOT/'partitions_driving.csv').exists())
        build_dir = Path(os.environ.get('PLATFORMIO_BUILD_DIR', str(ROOT/'.pio/build')))
        if not build_dir.is_absolute():
            build_dir = ROOT/build_dir
        binary = build_dir/'esp32-s3-devkitc-1/partitions.bin'
        self.assertTrue(binary.is_file(), 'Run PlatformIO build before this validation')
        self.assertEqual(decode(binary), ORIGINAL)
        for path in (ROOT/'.pio').glob('i2c-diag-build-*/esp32-s3-devkitc-1/partitions.bin'):
            self.assertEqual(decode(path), ORIGINAL, str(path))


if __name__ == '__main__':
    # PowerShell 5 with ErrorActionPreference=Stop treats native stderr as an
    # error even for a passing unittest run. Keep results on stdout; exit still
    # reflects assertion failures.
    unittest.main(testRunner=unittest.TextTestRunner(stream=sys.stdout, verbosity=2))
