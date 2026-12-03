import ctypes as C
import os
from pathlib import Path
import re
import signal
import subprocess
import time

root = Path('/home/rm-071/Wangsuyu/sp_vision_25-main-3')
evidence = root / 'capture_chessboard_20260921'
assert subprocess.run(['pgrep', '-x', 'capture|camera_test|standard'], capture_output=True).returncode == 1, 'Camera busy'
desktop = subprocess.check_output(['ps', '-eo', 'args'], text=True)
auth = re.search(r'Xwayland :0 .*?-auth (\S+)', desktop).group(1)
os.environ.update(DISPLAY=':0', XAUTHORITY=auth, GDK_BACKEND='x11')

class Key(C.Structure):
    _fields_ = [('type', C.c_int), ('serial', C.c_ulong), ('send_event', C.c_int),
                ('display', C.c_void_p), ('window', C.c_ulong), ('root', C.c_ulong),
                ('subwindow', C.c_ulong), ('time', C.c_ulong), ('x', C.c_int),
                ('y', C.c_int), ('x_root', C.c_int), ('y_root', C.c_int),
                ('state', C.c_uint), ('keycode', C.c_uint), ('same_screen', C.c_int)]

class Event(C.Union):
    _fields_ = [('key', Key), ('pad', C.c_long * 24)]

x = C.CDLL('libX11.so.6')
x.XOpenDisplay.argtypes, x.XOpenDisplay.restype = [C.c_char_p], C.c_void_p
x.XDefaultRootWindow.argtypes, x.XDefaultRootWindow.restype = [C.c_void_p], C.c_ulong
x.XKeysymToKeycode.argtypes, x.XKeysymToKeycode.restype = [C.c_void_p, C.c_ulong], C.c_uint
x.XSendEvent.argtypes = [C.c_void_p, C.c_ulong, C.c_int, C.c_long, C.POINTER(Event)]
x.XFlush.argtypes = x.XCloseDisplay.argtypes = [C.c_void_p]
x.XSetInputFocus.argtypes = [C.c_void_p, C.c_ulong, C.c_int, C.c_ulong]
x.XGetInputFocus.argtypes = [C.c_void_p, C.POINTER(C.c_ulong), C.POINTER(C.c_int)]
xt = C.CDLL('libXtst.so.6')
xt.XTestFakeKeyEvent.argtypes = [C.c_void_p, C.c_uint, C.c_int, C.c_ulong]
display = x.XOpenDisplay(None)
assert display, 'Cannot open desktop'
previous_focus, revert = C.c_ulong(), C.c_int()
x.XGetInputFocus(display, C.byref(previous_focus), C.byref(revert))

with (evidence / 'camera.log').open('w') as log:
    process = subprocess.Popen(['./build/capture', 'configs/calibration.yaml',
        '--output-folder=' + str(evidence / 'photos')], cwd=root, stdout=log, stderr=subprocess.STDOUT)
    try:
        deadline = time.monotonic() + 20
        while time.monotonic() < deadline:
            assert process.poll() is None, 'Capture exited before window appeared'
            info = subprocess.run(['xwininfo', '-name', 'Chessboard capture'], capture_output=True, text=True)
            if info.returncode == 0:
                break
            time.sleep(0.2)
        assert info.returncode == 0 and 'IsViewable' in info.stdout, 'Window not visible'
        (evidence / 'window.txt').write_text(info.stdout)
        window = int(re.search(r'Window id: (0x[0-9a-f]+)', info.stdout).group(1), 16)

        def key(letter):
            x.XSetInputFocus(display, window, 2, 0)
            x.XFlush(display)
            time.sleep(0.2)
            focused = C.c_ulong()
            x.XGetInputFocus(display, C.byref(focused), C.byref(revert))
            assert focused.value == window, 'Capture does not have keyboard focus'
            code = x.XKeysymToKeycode(display, ord(letter))
            assert xt.XTestFakeKeyEvent(display, code, 1, 0)
            assert xt.XTestFakeKeyEvent(display, code, 0, 20)
            x.XFlush(display)

        for number in (1, 2):
            key('s')
            path = evidence / 'photos' / f'{number}.png'
            deadline = time.monotonic() + 10
            while not path.exists() and time.monotonic() < deadline:
                time.sleep(0.1)
            assert path.exists(), 'Save key did not produce photo'
            time.sleep(0.3)
        key('q')
        assert process.wait(timeout=10) == 0, 'Capture did not exit cleanly'
        for path in sorted((evidence / 'photos').glob('*.png')):
            data = path.read_bytes()
            assert data[:8] == b'\x89PNG\r\n\x1a\n'
            print(path.name, 'size', len(data), 'dimensions', int.from_bytes(data[16:20], 'big'), int.from_bytes(data[20:24], 'big'))
        print('PASS: visible camera window, two s saves, q exits with code 0')
    finally:
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=4)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
        x.XSetInputFocus(display, previous_focus.value, 2, 0)
        x.XFlush(display)
        x.XCloseDisplay(display)
