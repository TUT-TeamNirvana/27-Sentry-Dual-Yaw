"""Run one bounded experiment, then explicitly restore borrowed camera interfaces."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys

parser=argparse.ArgumentParser()
parser.add_argument('label')
parser.add_argument('backend',choices=['software','mpp'])
parser.add_argument('seconds',type=int)
parser.add_argument('--payload',type=int,default=512)
parser.add_argument('--fps',type=int,default=10)
parser.add_argument('--width',type=int,default=1600)
parser.add_argument('--height',type=int,default=1300)
parser.add_argument('--ports',type=int,nargs='+',default=[1,2,3,4])
parser.add_argument('--trace',action='store_true')
args=parser.parse_args()
root=Path(__file__).resolve().parent
repo=root.parent.parent
out=root/'runs'/args.label
if out.exists():raise SystemExit('Refusing to overwrite an existing experiment')
out.mkdir(parents=True)
config=vars(args)|{'capture_path':'experimental libuvc/libusb','timestamp_source':'libuvc CLOCK_MONOTONIC complete-frame time; excludes earlier exposure and USB transfer',
    'source_sha256':hashlib.sha256((root/'uvc_decode.cpp').read_bytes()).hexdigest(),
    'binary_sha256':hashlib.sha256((repo/'build/camera-linux-test/uvc_decode').read_bytes()).hexdigest(),
    'consumer':'synchronous BGR layout validation; no detector','pool_size':3,'input_capacity_bytes':8388608,'decode_timeout_ms':100,
    'exposure_and_quality':'unchanged','cpu_percent_definition':'100 percent equals one core; 800 percent equals eight-core machine'}
(out/'effective_config.json').write_text(json.dumps(config,indent=2))
(out/'effective_config.sha256').write_text(hashlib.sha256((out/'effective_config.json').read_bytes()).hexdigest()+'\n')
command=[str(repo/'build/camera-linux-test/uvc_decode'),args.backend,str(args.payload),str(args.seconds),str(args.fps),str(args.width),str(args.height),str(out)]+[str(p) for p in args.ports]
if args.trace:command=['strace','-f','-yy','-e','trace=openat,ioctl','-o',str(out/'hardware_calls.trace')]+command
command=['timeout',str(args.seconds+25)+'s']+command
capture_code=None
restoration=[]
try:
    capture_code=subprocess.run([sys.executable,str(root/'run_measured.py'),str(out),'--']+command,cwd=repo).returncode
finally:
    for port in args.ports:
        restore=[str(repo/'build/camera-linux-test/uvc_probe'),str(port),'--attach-driver']
        with (out/f'restore_port{port}.log').open('w') as log:
            result=subprocess.run(restore,stdout=log,stderr=subprocess.STDOUT,cwd=repo)
        restoration.append({'port':port,'command':restore,'exit_code':result.returncode})
    settle=subprocess.run(['udevadm','settle']).returncode
    overall=0 if capture_code==0 and all(x['exit_code']==0 for x in restoration) and settle==0 else 1
    (out/'case_result.json').write_text(json.dumps({'capture_exit':capture_code,'restoration':restoration,'udevadm_settle_exit':settle,'overall_exit':overall},indent=2))
    if os.geteuid()==0 and 'SUDO_UID' in os.environ:
        uid,gid=int(os.environ['SUDO_UID']),int(os.environ['SUDO_GID'])
        for path in sorted(out.rglob('*'),reverse=True):os.chown(path,uid,gid)
        os.chown(out,uid,gid)
raise SystemExit(overall)
