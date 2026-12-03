"""Offline checks: synthetic bytes/PTY only, never a hardware CAN transmit."""
import errno
import os
from pathlib import Path
import pty
import socket
import subprocess
import sys
import tempfile
import time
import json
from communication_test import Parser, Observer, influx


def packet(can_id=0x321, flags=3, data=b'\x01\x02\x03', cmd=0x11):
    return bytes([0xAA,cmd,flags])+can_id.to_bytes(4,'little')+data.ljust(8,b'\0')+b'\x55'


def main():
    now = [0.0]
    observer = Observer(clock=lambda: now[0])
    observer.feed(packet(0x201)*20 + packet(0x202)*10 + packet(0x201,0x43)*3 + packet(0x201,0x80))
    now[0] = 2.0
    sample = observer.snapshot()
    assert sample['can']['std_0x201_rtr0']['rate_hz'] == 10
    assert sample['can']['std_0x202_rtr0']['rate_hz'] == 5
    assert sample['can']['ext_0x201_rtr0']['count'] == 3
    assert sample['can']['std_0x201_rtr1']['data0'] is None
    now[0] = 3.0
    observer.feed(packet(0x202)*5)
    sample = observer.snapshot()
    assert sample['can']['std_0x201_rtr0']['rate_hz'] == 0
    assert sample['can']['std_0x201_rtr0']['age_ms'] == 3000
    assert sample['can']['std_0x202_rtr0']['average_hz'] == 5
    assert all(row['direction']=='unknown' for row in sample['can'].values())
    observer.feed(packet(0x100, 8, b'\0\0\0\0\0\0\x27\x10') + packet(0x101, 6, b'\0'*6))
    sample = observer.snapshot()
    assert sample['can']['std_0x100_rtr0']['direction'] == 'mcu_to_vision'
    assert sample['can']['std_0x101_rtr0']['direction_known'] == 1
    assert sample['feedback']['valid'] == 1 and sample['feedback']['yaw'] == 0 and sample['feedback']['mode'] == 0
    assert b'diagnostic/can/std_0x201_rtr0 ' in influx(sample)
    replay = Observer(replay=True)
    replay.feed(packet())
    sample = replay.snapshot()
    assert sample['comm']['rx_rate_hz'] is None
    assert sample['can']['std_0x321_rtr0']['average_hz'] is None
    frame = packet()
    wire = influx(Observer().snapshot()).decode()
    assert 'comm rx_rate_hz=' in wire and 'tx_enabled=0' in wire
    assert 'yaw=' not in wire and 'None' not in wire
    for split in range(17):
        p = Parser()
        out = p.feed(frame[:split])+p.feed(frame[split:])
        assert len(out)==1 and out[0]['can_id']==0x321 and out[0]['data']==[1,2,3]
    p = Parser()
    out = p.feed(frame+packet(0x1234567, 0x48, bytes(range(8))))
    assert len(out)==2 and out[1]['extended']==1 and out[1]['dlc']==8
    p = Parser()
    assert len(p.feed(b'noise'+frame[:-1]+b'\0'+frame))==1
    assert p.serial_errors==1 and p.discarded==21
    p = Parser()
    assert len(p.feed(packet(flags=9)+packet(can_id=0x800)+frame))==1
    assert p.can_errors==2 and p.discarded==32
    p = Parser()
    assert p.feed(packet(flags=0x80))[0]['data']==[]
    assert p.feed(packet(cmd=0x12))[0]['command']==0x12
    p.feed(b'\xaa\x11')
    p.finish()
    assert p.serial_errors==1 and p.discarded==2
    with tempfile.TemporaryDirectory() as tmp:
        master, slave = pty.openpty()
        receiver=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
        receiver.bind(('127.0.0.1',0))
        receiver.settimeout(0.1)
        output=Path(tmp)/'run'
        proc=subprocess.Popen([sys.executable,str(Path(__file__).with_name('communication_test.py')),
            '--port',os.ttyname(slave),'--duration','2','--output',str(output),
            '--udp-format','json','--udp-port',str(receiver.getsockname()[1])], stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True)
        # First status line proves the PTY was opened and raw mode configured.
        assert proc.stdout.readline().startswith('SERIAL OPEN')
        for _ in range(5):
            os.write(master,frame[:5]); os.write(master,frame[5:]); time.sleep(0.03)
        samples=[]
        while proc.poll() is None:
            try: samples.append(json.loads(receiver.recv(65535)))
            except socket.timeout: pass
        stdout,stderr=proc.communicate(timeout=2)
        assert proc.returncode==0,(stdout,stderr)
        result=json.loads((output/'result.json').read_text())
        assert result['comm']['rx_frames']==5 and result['comm']['rx_bytes']==80
        assert result['comm']['tx_bytes']==0 and result['comm']['tx_frames']==0
        assert result['comm']['parse_errors']==0 and result['comm']['drop_count'] is None
        assert any(s.get('comm',{}).get('rx_frames')==5 for s in samples)
        assert any(s.get('can',{}).get('std_0x321_rtr0',{}).get('count')==5 for s in samples)
        assert all(s['feedback']['yaw'] is None for s in samples if 'feedback' in s)
        os.set_blocking(master,False)
        try: unexpected=os.read(master,4096)
        except BlockingIOError: unexpected=b''
        assert unexpected==b'',f'Unexpected serial TX: {unexpected!r}'
        receiver.close(); os.close(master); os.close(slave)
        master,slave=pty.openpty()
        proc=subprocess.Popen([sys.executable,str(Path(__file__).with_name('communication_test.py')),
            '--port',os.ttyname(slave),'--duration','10','--output',str(Path(tmp)/'disconnect')],
            stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True)
        assert proc.stdout.readline().startswith('SERIAL OPEN')
        os.close(master)
        stdout,stderr=proc.communicate(timeout=2)
        assert proc.returncode==1,(stdout,stderr)
        assert 'Traceback' not in stderr,stderr
        result=json.loads((Path(tmp)/'disconnect/result.json').read_text())
        assert result['comm']['connected']==0 and result['comm']['serial_io_errors']==1
        os.close(slave)
        # A second observer must fail instead of stealing bytes from the first.
        from communication_test import open_readonly_serial
        master,slave=pty.openpty()
        fd,saved=open_readonly_serial(os.ttyname(slave),921600)
        try:
            try:
                other,_=open_readonly_serial(os.ttyname(slave),921600)
            except OSError:
                pass
            else:
                os.close(other)
                raise AssertionError('Exclusive serial open was not enforced')
        finally:
            os.close(fd); os.close(master); os.close(slave)
    print('PASS: split/merged/corrupt/invalid ID/DLC/extended/RTR/ACK/truncation; PTY + UDP; zero serial TX; clean disconnect; Influx encoding')


if __name__=='__main__': main()
