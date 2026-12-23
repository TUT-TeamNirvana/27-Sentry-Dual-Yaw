from pathlib import Path
import subprocess,json,time,hashlib,os
root=Path(__file__).resolve().parent
out=root/'default_after_replacement';out.mkdir(exist_ok=False)
cmd=['build/mindvision-replacement/mindvision_default_check',str(root/'camera.yaml'),str(out),'130']
(out/'command.json').write_text(json.dumps({'command':cmd,'cwd':os.getcwd(),'warmup_seconds':10,'formal_seconds':120,'clock':'steady_clock','cpu_scale':'100%=one core'},indent=2)+'\n')
for label,cmdinfo in [('usb',['lsusb','-t']),('permissions',['getfacl','/dev/mindvision_camera']),('udev',['udevadm','info','--query=property','--name=/dev/mindvision_camera']),('kernel_before',['dmesg'])]:
 with (out/(label+'.log')).open('w') as f:subprocess.run(cmdinfo,stdout=f,stderr=subprocess.STDOUT)
reason=None;start=time.monotonic();samples=[];last_sample=0
with (out/'run.log').open('w') as f:
 proc=subprocess.Popen(cmd,stdout=f,stderr=subprocess.STDOUT,env={**os.environ,"SDK_TRACE":str(out/"sdk_calls.csv")})
 while proc.poll() is None:
  elapsed=time.monotonic()-start;log=(out/'run.log').read_text(errors='replace')
  if any(k in log for k in ['Camera dropped!','Failed to init camera!','Not found camera!','Reset usb','Unable to reset usb!']):reason='official camera fault/reconnect observed';break
  if elapsed>145:reason='overall timeout (possible blocked read or shutdown)';break
  if elapsed-last_sample>=1:
   try:
    fields=Path(f'/proc/{proc.pid}/stat').read_text().rsplit(')',1)[1].split()
    status=Path(f'/proc/{proc.pid}/status').read_text()
    temps={p.name:int((p/'temp').read_text()) for p in Path('/sys/class/thermal').glob('thermal_zone*') if (p/'temp').exists()}
    samples.append({'elapsed_s':elapsed,'cpu_ticks':int(fields[11])+int(fields[12]),'rss_kib':next(int(l.split()[1]) for l in status.splitlines() if l.startswith('VmRSS:')),'temperature_millic':temps})
    if not (out/'process_maps.txt').exists():(out/'process_maps.txt').write_text(Path(f'/proc/{proc.pid}/maps').read_text())
    last_sample=elapsed
   except (FileNotFoundError,ProcessLookupError,StopIteration):pass
  time.sleep(.02)
 if reason:
  proc.terminate()
  try:proc.wait(timeout=3)
  except subprocess.TimeoutExpired:proc.kill();proc.wait()
 code=proc.wait()
(out/'monitor.json').write_text(json.dumps({'clock_ticks_per_second':os.sysconf('SC_CLK_TCK'),'samples':samples},indent=2)+'\n')
with (out/'kernel_after.log').open('w') as f:subprocess.run(['dmesg'],stdout=f,stderr=subprocess.STDOUT)
result={'exit_code':code,'failure_reason':reason,'wall_seconds':time.monotonic()-start,'success':code==0 and reason is None}
(out/'exit.json').write_text(json.dumps(result,indent=2)+'\n')
print(json.dumps(result));print((out/'run.log').read_text()[-5000:])
raise SystemExit(0 if result['success'] else 1)
