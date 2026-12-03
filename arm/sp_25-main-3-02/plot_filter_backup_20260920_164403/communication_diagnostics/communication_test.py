#!/usr/bin/env python3
"""Standalone, receive-only DM USB-CAN observer; no actuator/control imports.

No serial write or CAN transmit operation exists in this program. A confirmed
non-actuating MCU protocol is required before adding a hardware transmit test.
"""
import argparse
import fcntl
import json
import math
import os
from pathlib import Path
import select
import signal
import socket
import termios
import time


def feedback_from(frame):
    """Decode the confirmed MCU-to-vision 0x100/0x101 frames."""
    if frame['extended'] or frame['rtr']:
        return None
    data = bytes(frame['data'])
    if frame['can_id'] == 0x100 and frame['dlc'] == 8:
        x, y, z, w = (int.from_bytes(data[i:i+2], 'big', signed=True) / 1e4 for i in range(0, 8, 2))
        norm = x*x + y*y + z*z + w*w
        if abs(norm - 1) > 1e-2:
            return None
        yaw = math.atan2(2*(w*z + x*y), 1 - 2*(y*y + z*z))
        pitch = math.asin(max(-1, min(1, 2*(w*y - z*x))))
        return dict(yaw=yaw, pitch=pitch, quaternion=[x, y, z, w])
    if frame['can_id'] == 0x101 and frame['dlc'] == 6:
        return dict(bullet_speed=int.from_bytes(data[:2], 'big', signed=True) / 1e2,
                    mode=data[2], shoot_mode=data[3],
                    ft_angle=int.from_bytes(data[4:6], 'big', signed=True) / 1e4)
    return None


def frame_direction(frame):
    return ('mcu_to_vision', 1) if (not frame['extended'] and not frame['rtr'] and
                                     frame['can_id'] in (0x100, 0x101)) else ('unknown', 0)


class Parser:
    """Classic DM 16-byte reply envelope. No CRC exists in this envelope."""
    def __init__(self):
        self.pending = bytearray()
        self.serial_errors = self.can_errors = self.discarded = 0

    def feed(self, data):
        self.pending.extend(data)
        packets = []
        while self.pending:
            if self.pending[0] != 0xAA:
                del self.pending[0]
                self.discarded += 1
                continue
            if len(self.pending) < 16:
                break
            p = self.pending[:16]
            cmd, flags = p[1:3]
            if p[15] != 0x55 or cmd not in (0, 1, 2, 3, 0x11, 0x12, 0x13, 0xEE):
                self.serial_errors += 1
                self.discarded += 1
                del self.pending[0]
                continue
            can_id = int.from_bytes(p[3:7], 'little')
            dlc, extended, rtr = flags & 0x3F, bool(flags & 0x40), bool(flags & 0x80)
            if cmd == 0x11 and (dlc > 8 or can_id > (0x1FFFFFFF if extended else 0x7FF)):
                self.can_errors += 1
                self.discarded += 16
                del self.pending[:16]
                continue
            del self.pending[:16]
            packets.append({'command': cmd, 'can_id': can_id, 'extended': int(extended),
                            'rtr': int(rtr), 'dlc': dlc,
                            'data': list(p[7:7+dlc]) if cmd == 0x11 and not rtr else []})
        return packets

    def finish(self):
        if self.pending:
            self.serial_errors += 1
            self.discarded += len(self.pending)
            self.pending.clear()


class Observer:
    def __init__(self, clock=time.monotonic, replay=False):
        self.clock, self.replay = clock, replay
        self.parser = Parser()
        self.rx_bytes = self.rx_frames = self.adapter_errors = self.adapter_packets = 0
        self.adapter_tx_acks = self.adapter_bitrate_acks = self.heartbeats = 0
        self.serial_io_errors = self.udp_errors = 0
        self.connected = 0
        self.last_rx_time = None
        self.last_frame = None
        self.feedback = dict(yaw=None, pitch=None, mode=None, bullet_speed=None,
                             shoot_mode=None, ft_angle=None, last_seen=None)
        self.ids = {}
        self.start = self.previous_time = self.clock()
        self.previous_frames = 0
        self.previous_counts = {}

    def feed(self, raw, verbose=False):
        self.rx_bytes += len(raw)
        for packet in self.parser.feed(raw):
            self.adapter_packets += 1
            cmd = packet['command']
            if cmd == 0x11:
                self.rx_frames += 1
                self.last_rx_time = self.clock()
                self.last_frame = packet
                key = f"{'ext' if packet['extended'] else 'std'}:0x{packet['can_id']:X}:rtr{packet['rtr']}"
                self.ids.setdefault(key, {'count': 0})
                self.ids[key].update(packet)
                self.ids[key]['count'] += 1
                self.ids[key]['last_seen'] = self.last_rx_time
                decoded = feedback_from(packet)
                if decoded is not None:
                    self.feedback.update(decoded, last_seen=self.last_rx_time)
                if verbose:
                    print('RX', key, 'DLC', packet['dlc'], 'DATA', bytes(packet['data']).hex(' '), flush=True)
            elif cmd == 0x12:
                self.adapter_tx_acks += 1
            elif cmd == 0x13:
                self.adapter_bitrate_acks += 1
            elif cmd == 0:
                self.heartbeats += 1
            else:
                self.adapter_errors += 1

    def snapshot(self):
        now = self.clock()
        window = max(now-self.previous_time, 1e-9)
        elapsed = max(now-self.start, 1e-9)
        rx_hz = None if self.replay else (self.rx_frames-self.previous_frames)/window
        ids = {}
        for key, frame in sorted(self.ids.items(), key=lambda item: (item[1]['extended'], item[1]['can_id'], item[1]['rtr'])):
            name = f"{'ext' if frame['extended'] else 'std'}_0x{frame['can_id']:X}_rtr{frame['rtr']}"
            ids[name] = {k: frame[k] for k in ('can_id', 'extended', 'rtr', 'dlc', 'count')}
            direction, direction_known = frame_direction(frame)
            ids[name].update(rate_hz=None if self.replay else (frame['count']-self.previous_counts.get(key, 0))/window,
                             average_hz=None if self.replay else frame['count']/elapsed,
                             age_ms=None if self.replay else (now-frame['last_seen'])*1000,
                             direction=direction, direction_known=direction_known,
                             data_hex=bytes(frame['data']).hex(' '))
            ids[name].update({f'data{i}': frame['data'][i] if i<len(frame['data']) else None for i in range(8)})
            self.previous_counts[key] = frame['count']
        self.previous_time, self.previous_frames = now, self.rx_frames
        comm = dict(rx_rate_hz=rx_hz, tx_rate_hz=0, rx_frames=self.rx_frames, tx_frames=0,
                    rx_average_hz=None if self.replay else self.rx_frames/elapsed, tx_average_hz=0,
                    rx_bytes=self.rx_bytes, tx_bytes=0,
                    parse_errors=self.parser.serial_errors+self.parser.can_errors,
                    serial_parse_errors=self.parser.serial_errors, can_parse_errors=self.parser.can_errors,
                    discarded_bytes=self.parser.discarded, pending_bytes=len(self.parser.pending),
                    adapter_errors=self.adapter_errors, adapter_packets=self.adapter_packets,
                    adapter_tx_acks=self.adapter_tx_acks, adapter_bitrate_acks=self.adapter_bitrate_acks,
                    adapter_heartbeats=self.heartbeats, serial_io_errors=self.serial_io_errors,
                    connected=self.connected, rx_active=int(self.last_rx_time is not None and now-self.last_rx_time < 1),
                    adapter_verified=int(self.adapter_packets > 0), drop_count=None, drop_rate=None,
                    sequence_protocol_known=0, tx_enabled=0, udp_errors=self.udp_errors,
                    observed_can_ids=len(self.ids))
        tx = dict(can_id=None, dlc=None, rate_hz=0, frame_count=0, valid=0, extended=None)
        tx.update({f'data{i}': None for i in range(8)})
        feedback_age = None if self.feedback['last_seen'] is None else (now-self.feedback['last_seen'])*1000
        feedback = dict(**self.feedback, connected=self.connected,
                        valid=int(feedback_age is not None and feedback_age < 100),
                        protocol_verified=1, age_ms=feedback_age,
                        sequence=None, timestamp=None, status=None, heartbeat=None)
        rx = dict(valid=int(self.last_frame is not None))
        if self.last_frame:
            rx.update({k: self.last_frame[k] for k in ('can_id','extended','rtr','dlc')})
            rx.update({f'data{i}': self.last_frame['data'][i] if i<len(self.last_frame['data']) else None for i in range(8)})
        return dict(t=now-self.start, comm=comm, tx=tx, rx=rx, feedback=feedback, can=ids)


def influx(sample):
    """Only known numeric values become curves; null is deliberately omitted."""
    groups = {'diagnostic': {'elapsed_s': sample['t']},
              **{'diagnostic/'+k:v for k,v in sample.items() if isinstance(v,dict) and k != 'can'},
              **{'diagnostic/can/'+k:v for k,v in sample.get('can',{}).items()}}
    return '\n'.join(group+' '+','.join(f'{k}={v}' for k,v in fields.items()
                        if type(v) in (int,float)) for group,fields in groups.items()
                        if any(type(v) in (int,float) for v in fields.values())).encode()


def open_readonly_serial(port, baud):
    speed = getattr(termios, f'B{baud}', None)
    if speed is None:
        raise ValueError(f'Unsupported serial baud {baud}')
    fd = os.open(port, os.O_RDONLY | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        # Cooperating observers cannot accidentally consume each other's bytes.
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        fcntl.ioctl(fd, termios.TIOCEXCL)
        saved = termios.tcgetattr(fd)
        attrs = termios.tcgetattr(fd)
        attrs[0] = attrs[1] = attrs[3] = 0
        attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        attrs[4] = attrs[5] = speed
        attrs[6][termios.VMIN] = attrs[6][termios.VTIME] = 0
        termios.tcsetattr(fd, termios.TCSANOW, attrs)
        return fd, saved
    except BaseException:
        os.close(fd)
        raise


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--port', default='/dev/serial/by-id/usb-HDSC_CDC_Device_00000000050C-if00')
    ap.add_argument('--baud', type=int, default=921600)
    ap.add_argument('--duration', type=float, default=60)
    ap.add_argument('--output', type=Path, required=True, help='New results directory (must not exist)')
    ap.add_argument('--verbose', action='store_true')
    ap.add_argument('--udp-port', type=int, default=9870)
    ap.add_argument('--udp-format', choices=['influx','json'], default='influx')
    ap.add_argument('--replay', type=Path, help='Offline raw serial capture; opens no device')
    args = ap.parse_args()
    if not math.isfinite(args.duration) or args.duration <= 0 or not 1 <= args.udp_port <= 65535:
        ap.error('duration must be positive and UDP port must be 1..65535')
    args.output.mkdir(parents=True, exist_ok=False)
    observer = Observer(replay=bool(args.replay))
    stop = False
    def stopping(*_):
        nonlocal stop
        stop = True
    signal.signal(signal.SIGINT, stopping)
    signal.signal(signal.SIGTERM, stopping)
    metadata = dict(port=args.port, serial_baud=args.baud, serial_format='8N1',
                    can_bitrate=None, bitrate_changed=False, safe_test_can_id=None,
                    hardware_tx_supported=False, source='replay' if args.replay else 'hardware',
                    udp_format=args.udp_format, rate_valid=not bool(args.replay), protocol_verified=True,
                    started_utc=time.strftime('%Y-%m-%dT%H:%M:%SZ', time.gmtime()))
    (args.output/'metadata.json').write_text(json.dumps(metadata, indent=2))
    fd = saved = None
    error = None
    udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    with (args.output/'telemetry.jsonl').open('w') as log, (args.output/'serial_rx.bin').open('wb') as rawlog:
        def emit():
            sample = observer.snapshot()
            encoded = json.dumps(sample, allow_nan=False)
            log.write(encoded+'\n')
            log.flush()
            try:
                # One measurement/ID per datagram, including when many IDs appear.
                messages = influx(sample).splitlines() if args.udp_format=='influx' else [
                    json.dumps({'t': sample['t'], **{k:v for k,v in sample.items() if k not in ('t','can')}}).encode(),
                    *(json.dumps({'t':sample['t'], 'can':{key:value}}).encode() for key,value in sample['can'].items())]
                for message in messages:
                    udp.sendto(message, ('127.0.0.1', args.udp_port))
            except OSError:
                observer.udp_errors += 1
            c = sample['comm']
            rate = 'N/A (untimed replay)' if c['rx_rate_hz'] is None else f"{c['rx_rate_hz']:.1f} Hz"
            print(f"TX 0 frames | 0.0 Hz | RX {c['rx_frames']} frames | {rate} | "
                  f"serial RX/TX {c['rx_bytes']}/0 bytes | parse errors {c['parse_errors']} | "
                  f"discarded {c['discarded_bytes']} | adapter errors {c['adapter_errors']} | "
                  f"serial connected {c['connected']} | drop N/A", flush=True)
            if sample['can']:
                print('ID / TYPE / RTR       COUNT     WINDOW Hz   AVERAGE Hz    AGE ms  DLC  DATA', flush=True)
            for key, row in sample['can'].items():
                values = ['N/A' if row[k] is None else f"{row[k]:.1f}" for k in ('rate_hz','average_hz','age_ms')]
                print(f"{key:22} {row['count']:8} {values[0]:>12} {values[1]:>12} {values[2]:>9} {row['dlc']:4}  {row['data_hex']}", flush=True)
            if observer.last_frame:
                f = observer.last_frame
                print(f"LAST RX id=0x{f['can_id']:X} {'EXT' if f['extended'] else 'STD'} RTR={f['rtr']} "
                      f"DLC={f['dlc']} DATA={bytes(f['data']).hex(' ')}", flush=True)
            return sample
        try:
            if args.replay:
                with args.replay.open('rb') as f:
                    while raw := f.read(4096):
                        rawlog.write(raw)
                        observer.feed(raw, args.verbose)
            else:
                fd, saved = open_readonly_serial(args.port, args.baud)
                observer.connected = 1
                print('SERIAL OPEN: receive-only; adapter initialization and CAN bitrate unverified', flush=True)
                deadline = time.monotonic()+args.duration
                next_summary = time.monotonic()+1
                while not stop and time.monotonic() < deadline:
                    ready, _, _ = select.select([fd], [], [], min(0.1, max(0, deadline-time.monotonic())))
                    if ready:
                        try:
                            raw = os.read(fd, 4096)
                        except BlockingIOError:
                            continue
                        if not raw:
                            raise OSError('Serial endpoint closed/disconnected')
                        rawlog.write(raw)
                        observer.feed(raw, args.verbose)
                    if time.monotonic() >= next_summary:
                        emit()
                        next_summary = time.monotonic()+1
        except (OSError, termios.error, ValueError) as exc:
            observer.serial_io_errors += 1
            observer.connected = 0
            error = str(exc)
            print('ERROR:', error, flush=True)
        finally:
            observer.parser.finish()
            # Record final live sample before closing, then record closed state.
            live = emit()
            live.update(metadata=metadata, observed_ids=live['can'], error=error,
                        duration_seconds=time.monotonic()-observer.start)
            (args.output/'result.json').write_text(json.dumps(live, indent=2, allow_nan=False))
            if fd is not None:
                try:
                    if saved is not None: termios.tcsetattr(fd, termios.TCSANOW, saved)
                    fcntl.ioctl(fd, termios.TIOCNXCL)
                except (OSError, termios.error):
                    pass
                os.close(fd)
            observer.connected = 0
            emit()
            udp.close()
    return 1 if error else 0


if __name__ == '__main__':
    raise SystemExit(main())
