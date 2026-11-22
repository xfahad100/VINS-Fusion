"""Synthetic stationary stereo/IMU replay through the REAL VINS executable.

Not a camera recording or hardware validation. Run this harness and the executable
in the same process namespace (run the whole harness inside a build container).
"""
import argparse
import json
import os
from pathlib import Path
import shlex
import socket
import subprocess
import sys
import time

def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--command',required=True)
    ap.add_argument('--protocol-dir',required=True)
    ap.add_argument('--work',required=True)
    args=ap.parse_args();sys.path.insert(0,args.protocol_dir)
    import nav_protocol as wire
    work=Path(args.work).resolve();work.mkdir(parents=True,exist_ok=True)
    if (work/'result.json').exists():(work/'result.json').unlink()
    paths={key:str(work/(key+'.sock')) for key in ('imu','features','tracking','pose')}
    config=Path(__file__).resolve().parents[1]/'config/navigation.conf'
    text=config.read_text()
    for key,value in [('imu_socket',paths['imu']),('feature_socket',paths['features']),('tracking_socket',paths['tracking']),('pose_socket',paths['pose'])]:
        text='\n'.join(f'{key} = {value}' if line.startswith(key+' =') else line for line in text.splitlines())+'\n'
    (work/'navigation.conf').write_text(text)
    rx=socket.socket(socket.AF_UNIX,socket.SOCK_DGRAM)
    try:os.unlink(paths['pose'])
    except FileNotFoundError:pass
    rx.bind(paths['pose']);rx.setblocking(False)
    tx=socket.socket(socket.AF_UNIX,socket.SOCK_DGRAM)
    log=open(work/'vins.log','w')
    proc=subprocess.Popen(shlex.split(args.command)+[str(work/'navigation.conf')],stdout=log,stderr=subprocess.STDOUT)
    packets=[];session=876;seq={'imu':0,'features':0,'tracking':0};healthy_before=[];healthy_after=[]
    points=[]
    for ident in range(60):
        x=(ident%10-4.5)*.05;y=(ident//10-2.5)*.05;z=3+ident%3
        points.append((ident,(x,y,320+420*x,200+420*y,0,0),(x-.075/z,y,320+420*(x-.075/z),200+420*y,0,0),z))
    start=time.monotonic();next_imu=start;next_image=start;next_status=start
    try:
        while time.monotonic()-start<25:
            assert proc.poll() is None,'VINS process exited; see vins.log'
            now=time.monotonic();elapsed=now-start;host=time.monotonic_ns()-5_000_000;sensor=100_000_000_000+int(elapsed*1e9)
            loss=10<=elapsed<13
            if now>=next_imu:
                next_imu=now+.005;seq['imu']+=1
                try:tx.sendto(wire.imu(session=session,sequence=seq['imu'],capture_ns=host,sensor_ns=sensor,flags=6),paths['imu'])
                except (FileNotFoundError,ConnectionRefusedError):pass
            if now>=next_image:
                next_image=now+.05;seq['features']+=1
                try:tx.sendto(wire.features([] if loss else points,session=session,sequence=seq['features'],capture_ns=host,sensor_ns=sensor,flags=7),paths['features'])
                except (FileNotFoundError,ConnectionRefusedError):pass
            if now>=next_status:
                next_status=now+.1;seq['tracking']+=1
                try:tx.sendto(wire.status(session=session,sequence=seq['tracking'],flags=3),paths['tracking'])
                except (FileNotFoundError,ConnectionRefusedError):pass
            while True:
                try:packet=wire.decode_pose(rx.recv(16384))
                except BlockingIOError:break
                packets.append((elapsed,packet))
                if packet['flags']&8:
                    assert packet['state']==3 and packet['quality']>0
                    assert 0<=time.monotonic_ns()-packet['capture_ns']<250_000_000
                    if elapsed<10:healthy_before.append(packet)
                    if elapsed>15:healthy_after.append(packet)
            time.sleep(.001)
        assert healthy_before,'no healthy nonlinear output before feature loss'
        assert not [p for t,p in packets if 10.4<t<12.9 and p['flags']&8],'stale/feature-loss pose published healthy'
        assert healthy_after,'estimator did not recover after synthetic feature restoration'
        assert healthy_after[-1]['generation']>healthy_before[-1]['generation'],'reset generation did not advance'
        result={'fixture':'synthetic stationary stereo and IMU, not recorded sensors','healthy_before':len(healthy_before),'healthy_after':len(healthy_after),
                'generation_before':healthy_before[-1]['generation'],'generation_after':healthy_after[-1]['generation'],
                'states':sorted(set(p['state'] for _,p in packets)),
                'max_healthy_speed_mps':max(sum(v*v for v in p['v'])**.5 for _,p in packets if p['flags']&8)}
        (work/'result.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result))
    finally:
        proc.terminate()
        try:proc.wait(timeout=5)
        except subprocess.TimeoutExpired:proc.kill();proc.wait()
        log.close();rx.close();tx.close()
if __name__=='__main__':main()
