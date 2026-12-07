import os
import struct
import sys
import tempfile
import threading
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scripts'))

from modules.PadMotion import PadMotion  # noqa: E402


class _Log:
    def __init__(self):
        self.errors = []

    def info(self, msg):
        pass

    def warn(self, msg):
        pass

    def error(self, msg):
        self.errors.append(msg)


class _Detector:
    def __init__(self):
        self.resets = 0

    def reset(self):
        self.resets += 1

    def feed(self, *args):
        return None


class PadMotionReaderTest(unittest.TestCase):
    def test_unexpected_error_is_logged_and_the_reader_restarts(self):
        node = tempfile.NamedTemporaryFile()
        calls = []
        second = threading.Event()
        release = threading.Event()

        def read(self_, fd):
            calls.append(fd)
            if len(calls) == 1:
                raise struct.error('unpack requires a buffer of 24 bytes')
            second.set()
            release.wait(5.0)
            raise OSError('pad gone')

        orig_find, orig_read = PadMotion._find, PadMotion._read_evdev
        PadMotion._find = staticmethod(lambda: [(node.name, 'evdev')])
        PadMotion._read_evdev = read
        try:
            log, det = _Log(), _Detector()
            PadMotion(log, det)
            self.assertTrue(second.wait(5.0), 'the reader thread died after the error')
            self.assertEqual(len(log.errors), 1, log.errors)
            self.assertIn('error: unpack requires', log.errors[0])
            self.assertIn('drop stop', log.errors[0])
            self.assertGreaterEqual(det.resets, 2)
        finally:
            release.set()
            PadMotion._find, PadMotion._read_evdev = orig_find, orig_read
            node.close()


if __name__ == '__main__':
    unittest.main()
