from pathlib import Path
import subprocess,json,time,os,tempfile,hashlib,stat
root=Path(__file__).resolve().parent
if (root/'summary.json').exists():raise RuntimeError('Refuse overwrite')
info=subprocess.check_output(['udevadm','info','--query=property','--name=/dev/sda'],text=True)
assert 'ID_SERIAL_SHORT=0498763175851895' in info,info
assert stat.S_ISBLK(os.stat('/dev/sda').st_mode)
(root/'udev.txt').write_text(info)
for label,cmd in [('kernel_before',['dmesg']),('usb_tree',['lsusb','-t']),('lsblk',['lsblk','-o','NAME,TRAN,RM,SIZE,FSTYPE,MOUNTPOINTS,MODEL,SERIAL','/dev/sda'])]:
 with (root/(label+'.log')).open('w') as f:subprocess.run(cmd,stdout=f,stderr=subprocess.STDOUT,check=True)
size=int(subprocess.check_output(['blockdev','--getsize64','/dev/sda'],text=True));block=4*1024*1024;count=128
result={'device':'/dev/sda','serial':'0498763175851895','capacity_bytes':size,'negotiated_mbps':int(Path('/sys/bus/usb/devices/6-1/speed').read_text()),'method':'dd O_DIRECT read-only, 4MiB blocks, 512MiB at start/middle/end; no page-cache drop or device writes','reads':[]}
for label,skip in [('start',0),('middle',(size//block-count)//2),('end',size//block-count)]:
 cmd=['dd','if=/dev/sda','of=/dev/null','bs=4M',f'count={count}',f'skip={skip}','iflag=direct','status=progress'];start=time.monotonic();code=None
 with (root/(label+'.log')).open('w') as f:
  try:code=subprocess.run(cmd,stdout=f,stderr=subprocess.STDOUT,timeout=60).returncode
  except subprocess.TimeoutExpired:code=124
 elapsed=time.monotonic()-start
 row={'region':label,'command':cmd,'offset_bytes':skip*block,'expected_bytes':count*block,'exit_code':code,'elapsed_seconds':elapsed}
 if code==0:row.update(MB_per_second=count*block/elapsed/1e6,MiB_per_second=count*block/elapsed/1024**2)
 result['reads'].append(row);print(json.dumps(row),flush=True)
 (root/'partial.json').write_text(json.dumps(result,indent=2)+'\n')
 if code:break
mounted=False;mountdir=Path(tempfile.mkdtemp(prefix='usb-read-check-',dir='/tmp'))
try:
 cmd=['mount','-o','ro,nosuid,nodev,noexec','/dev/sda1',str(mountdir)]
 p=subprocess.run(cmd,capture_output=True,text=True,timeout=20)
 result['read_only_mount']={'command':cmd,'exit_code':p.returncode,'output':p.stdout+p.stderr}
 if p.returncode==0:
  mounted=True
  opts=subprocess.check_output(['findmnt','-n','-o','OPTIONS','--target',str(mountdir)],text=True).strip();assert 'ro' in opts.split(',')
  result['read_only_mount']['effective_options']=opts
  top=list(mountdir.iterdir());result['root_entry_count']=len(top)
  selected=None;visited=0
  for directory,dirs,files in os.walk(mountdir):
   dirs[:]=[d for d in dirs if not d.startswith('.')]
   if len(Path(directory).relative_to(mountdir).parts)>=3:dirs[:]=[]
   for name in files:
    visited+=1;p=Path(directory)/name
    if p.is_file() and p.stat().st_size>0:selected=p;break
   if selected or visited>=2000:break
  if selected:
   with selected.open('rb') as f:b=f.read(8*1024*1024)
   result['file_read']={'relative_path':str(selected.relative_to(mountdir)),'file_size':selected.stat().st_size,'sample_bytes':len(b),'sample_sha256':hashlib.sha256(b).hexdigest(),'scope':'Up to first8MiB read; no reference hash, not a corruption verification'}
  else:result['file_read']={'status':'No nonempty regular file found in bounded scan'}
finally:
 if mounted:
  p=subprocess.run(['umount',str(mountdir)],capture_output=True,text=True,timeout=20);result['unmount']={'exit_code':p.returncode,'output':p.stdout+p.stderr}
 if not mounted or result['unmount']['exit_code']==0:mountdir.rmdir()
with (root/'kernel_after.log').open('w') as f:subprocess.run(['dmesg'],stdout=f,stderr=subprocess.STDOUT)
result['new_kernel_messages']=(root/'kernel_after.log').read_text().removeprefix((root/'kernel_before.log').read_text())
(root/'summary.json').write_text(json.dumps(result,indent=2)+'\n')
print('Read-only mount exit',result['read_only_mount']['exit_code'],'file_sample_bytes',result.get('file_read',{}).get('sample_bytes'),flush=True)
if 'SUDO_UID' in os.environ:
 for p in root.rglob('*'):os.chown(p,int(os.environ['SUDO_UID']),int(os.environ['SUDO_GID']))
