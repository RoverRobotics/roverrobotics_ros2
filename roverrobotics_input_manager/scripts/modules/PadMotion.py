import fcntl
import glob
import os
import select
import struct
import threading
import time

# Reads the DualSense accelerometer for the dropped-pad stop. hid-playstation
# exposes it as a second input device, "... DualSense Wireless Controller Motion
# Sensors": calibrated accelerometer on ABS_X/Y/Z, the sensor's own clock on
# MSC_TIMESTAMP. The event node is preferred (resolution from the kernel, sensor
# timestamps); its default permissions are root:input 0660, so without that group
# the joystick node of the same device (jsN, normally world-readable) is used.
#
# Runs in its own thread; events are handed over through pop_events(), so
# nothing here can block a ROS callback or the pad-link-loss stop.

_EVENT = struct.Struct('llHHi')       # struct input_event: timeval, type, code, value
_EV_SYN, _EV_ABS, _EV_MSC = 0x00, 0x03, 0x04
_SYN_REPORT = 0
_MSC_TIMESTAMP = 0x05
_EVIOCGABS = 0x80184540               # _IOR('E', 0x40 + axis, struct input_absinfo)
_ABSINFO = struct.Struct('6i')        # value, minimum, maximum, fuzz, flat, resolution
_DS_ACC_RES_PER_G = 8192              # hid-playstation's accelerometer scale

_JS_EVENT = struct.Struct('IhBB')     # struct js_event: time ms, value, type, number
_JS_EVENT_AXIS = 0x02
_JS_FULL_SCALE_G = 4.0                # joydev maps the +-4 g range onto +-32767


class PadMotion:
    def __init__(self, logger, detector):
        self._log = logger
        self._det = detector
        self._lock = threading.Lock()
        self._events = []
        self._warned = False
        threading.Thread(target=self._run, daemon=True).start()

    def pop_events(self):
        with self._lock:
            events, self._events = self._events, []
        return events

    @staticmethod
    def _find():
        for inp in sorted(glob.glob('/sys/class/input/input*')):
            try:
                with open(inp + '/name') as f:
                    name = f.read().strip().lower()
            except OSError:
                continue
            if 'dualsense' not in name or 'motion sensors' not in name:
                continue
            nodes = [('/dev/input/' + os.path.basename(p), kind)
                     for pattern, kind in (('/event*', 'evdev'), ('/js*', 'js'))
                     for p in sorted(glob.glob(inp + pattern))]
            if nodes:
                return nodes
        return []

    def _run(self):
        # never ends: any failure is logged and the reader starts again, so the
        # drop stop does not disappear silently
        last_log = None
        while True:
            try:
                self._run_once()
            except Exception as e:   # noqa: BLE001 (keep the stop layer alive)
                now = time.monotonic()
                if last_log is None or now - last_log >= 30.0:
                    self._log.error(f'drop stop: motion reader failed ({type(e).__name__}: {e}); '
                                    'restarting it')
                    last_log = now
                try:
                    self._det.reset()
                except Exception:   # noqa: BLE001
                    pass
                time.sleep(1.0)

    def _run_once(self):
        while True:
            nodes = self._find()
            fd = None
            errors = []
            for path, kind in nodes:
                try:
                    fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK)
                    break
                except OSError as e:
                    errors.append(f'{path}: {e.strerror}')
            if fd is None:
                if errors and not self._warned:
                    self._log.warn('drop stop off: cannot read the pad motion sensors '
                                   f'({"; ".join(errors)})')
                    self._warned = True
                time.sleep(1.0)
                continue
            self._log.info(f'drop stop: reading pad motion sensors on {path} ({kind})')
            self._det.reset()          # a new or reconnected pad arms from scratch
            try:
                (self._read_evdev if kind == 'evdev' else self._read_js)(fd)
            except OSError:
                pass                   # pad gone: rediscover
            finally:
                os.close(fd)
                self._det.reset()
            time.sleep(0.5)

    def _deliver(self, event):
        if event:
            with self._lock:
                if len(self._events) < 8:
                    self._events.append(event)

    def _read_evdev(self, fd):
        scale, accel = [], []
        for axis in range(3):
            info = bytearray(_ABSINFO.size)
            try:
                fcntl.ioctl(fd, _EVIOCGABS + axis, info)
                value, _, _, _, _, res = _ABSINFO.unpack(info)
            except OSError:
                value, res = 0, 0
            scale.append(1.0 / (res if res > 0 else _DS_ACC_RES_PER_G))
            accel.append(value * scale[-1])
        sensor_ts, last_ts, clock = None, None, 0.0
        while True:
            r, _, _ = select.select([fd], [], [], 0.5)
            if not r:
                continue
            data = os.read(fd, _EVENT.size * 64)
            for off in range(0, len(data) - _EVENT.size + 1, _EVENT.size):
                sec, usec, typ, code, value = _EVENT.unpack_from(data, off)
                if typ == _EV_ABS and code < 3:
                    accel[code] = value * scale[code]
                elif typ == _EV_MSC and code == _MSC_TIMESTAMP:
                    sensor_ts = value & 0xffffffff
                elif typ == _EV_SYN and code == _SYN_REPORT:
                    if sensor_ts is not None:
                        # microseconds, 32-bit: accumulate deltas across the wrap
                        if last_ts is not None:
                            clock += ((sensor_ts - last_ts) & 0xffffffff) * 1e-6
                        last_ts = sensor_ts
                        t = clock
                    else:
                        t = sec + usec * 1e-6
                    self._deliver(self._det.feed(t, *accel))

    def _read_js(self, fd):
        accel = [0.0, 0.0, 0.0]
        k = _JS_FULL_SCALE_G / 32767.0
        last_ms, clock = None, 0.0
        while True:
            r, _, _ = select.select([fd], [], [], 0.5)
            if not r:
                continue
            data = os.read(fd, _JS_EVENT.size * 64)
            stamp = None
            for off in range(0, len(data) - _JS_EVENT.size + 1, _JS_EVENT.size):
                ms, value, typ, number = _JS_EVENT.unpack_from(data, off)
                if not typ & _JS_EVENT_AXIS or number > 2:
                    continue
                if stamp is not None and ms != stamp:
                    self._deliver(self._det.feed(clock, *accel))   # one report done
                if last_ms is not None and ms != last_ms:
                    clock += ((ms - last_ms) & 0xffffffff) * 1e-3
                last_ms, stamp = ms, ms
                accel[number] = value * k
            if stamp is not None:
                self._deliver(self._det.feed(clock, *accel))
