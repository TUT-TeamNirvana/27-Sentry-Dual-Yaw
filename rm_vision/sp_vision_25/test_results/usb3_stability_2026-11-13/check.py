from pathlib import Path
import argparse,subprocess,time,json,os,re,csv,stat
parser=argparse.ArgumentParser();parser.add_argument('--duration',type=float,required=True);args=parser.parse_args()
root=Path(__file__).resolve().parent
if (root/'reads.csv').exists():raise RuntimeError('Refuse overwrite')
device='/dev/sda';serial='0498763175851895';usb=Path('/sys/bus/usb/devices/6-1')
info=subprocess.check_output(['udevadm','info','--query=property','--name='+device],text=True)
assert 'ID_SERIAL_SHORT='+serial in info and stat.S_ISBLK(os.stat(device).st_mode)
assert not subprocess.run(['findmnt','-rn','-S','/dev/sda1'],capture_output=True).stdout, 'Udisk must remain unmounted'
assert (usb/'speed').read_text().strip()=='5000'
size=int(subprocess.check_output(['blockdev','--getsize64',device],text=True));block=4*1024*1024;count=64;bytes_per_read=block*count
regions=[('start',0),('middle',(size//block-count)//2),('end',size//block-count)]
config={'device':device,'serial':serial,'USB_path':'6-1','negotiated_mbps':5000,'duration_seconds':args.duration,'capacity_bytes':size,'block_bytes':block,'read_bytes':bytes_per_read,'region_block_offsets':regions,'mode':'read-only O_DIRECT -> sha256sum, unmounted; measured throughput includes SHA256 and pipe overhead'}
(root/'config.json').write_text(json.dumps(config,indent=2)+'\n');(root/'udev.log').write_text(info)
before=subprocess.check_output(['dmesg'],text=True);(root/'kernel_before.log').write_text(before)
(root/'usb_before.log').write_text(subprocess.check_output(['lsusb','-t'],text=True))
start=time.monotonic();last_progress=start;baseline={};rows=[];failure=None;iteration=0
pattern=re.compile(r'(usb 6-1:.*(?:reset|disconnect|error|timeout)|(?:sda|xhci).*?(?:I/O error|timed out|host.*dead|error))',re.I)
with (root/'reads.csv').open('w') as csvfile:
 fields=['iteration','region','offset_bytes','bytes','elapsed_s','read_plus_hash_MB_s','sha256','comparison','link_mbps','dd_exit','sha_exit'];writer=csv.DictWriter(csvfile,fieldnames=fields);writer.writeheader();csvfile.flush()
 while time.monotonic()-start<args.duration and failure is None:
  label,skip=regions[iteration%3];iteration+=1
  cmd=['dd','if='+device,'bs=4M',f'count={count}',f'skip={skip}','iflag=direct'];t=time.monotonic()
  with (root/f'read_{iteration:04d}.log').open('w') as log:
   dd=subprocess.Popen(cmd,stdout=subprocess.PIPE,stderr=log,env={**os.environ,'LC_ALL':'C'})
   sha=subprocess.Popen(['sha256sum'],stdin=dd.stdout,stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True);dd.stdout.close()
   try:
    out,err=sha.communicate(timeout=60);ddcode=dd.wait(timeout=5);shacode=sha.returncode
   except subprocess.TimeoutExpired:
    dd.kill();sha.kill();dd.wait();sha.wait();failure='read/hash timed out';break
  elapsed=time.monotonic()-t;digest=out.split()[0] if out.split() else ''
  if ddcode or shacode or f'{bytes_per_read} bytes' not in (root/f'read_{iteration:04d}.log').read_text():failure='incomplete/error read or checksum process';break
  comparison='baseline' if label not in baseline else ('match' if digest==baseline[label] else 'MISMATCH')
  if comparison=='MISMATCH':failure='checksum mismatch in '+label
  baseline.setdefault(label,digest)
  try:link=int((usb/'speed').read_text())
  except OSError:link=0
  if link!=5000:failure='USB link missing or no longer 5000 Mbps'
  row={'iteration':iteration,'region':label,'offset_bytes':skip*block,'bytes':bytes_per_read,'elapsed_s':elapsed,'read_plus_hash_MB_s':bytes_per_read/elapsed/1e6,'sha256':digest,'comparison':comparison,'link_mbps':link,'dd_exit':ddcode,'sha_exit':shacode}
  writer.writerow(row);csvfile.flush();rows.append(row)
  kernel=subprocess.check_output(['dmesg'],text=True);new=kernel.removeprefix(before)
  if pattern.search(new):failure='new kernel USB/storage error/reset/disconnect message'
  if time.monotonic()-last_progress>=55 or failure:
   print(json.dumps({'elapsed_s':time.monotonic()-start,'completed_reads':len(rows),'GiB_read':sum(r['bytes'] for r in rows)/1024**3,'failure':failure}),flush=True);last_progress=time.monotonic()
end=time.monotonic();after=subprocess.check_output(['dmesg'],text=True);(root/'kernel_after.log').write_text(after)
(root/'usb_after.log').write_text(subprocess.check_output(['lsusb','-t'],text=True))
summary={'success':failure is None and end-start>=args.duration and len(baseline)==3,'failure':failure,'elapsed_seconds':end-start,'completed_reads':len(rows),'bytes_read':sum(r['bytes'] for r in rows),'baseline_SHA256':baseline,'checksum_comparisons':sum(r['comparison']=='match' for r in rows),'checksum_mismatches':sum(r['comparison']=='MISMATCH' for r in rows),'new_kernel_messages':after.removeprefix(before),'region_read_plus_hash_MB_s':{label:{'min':min(r['read_plus_hash_MB_s'] for r in rows if r['region']==label),'max':max(r['read_plus_hash_MB_s'] for r in rows if r['region']==label)} for label in baseline},'limitations':'Three fixed256MiB regions, not full-media validation; USB mass-storage path only; not camera U3V or electrical/signal integrity proof.'}
(root/'summary.json').write_text(json.dumps(summary,indent=2)+'\n');print(json.dumps(summary),flush=True)
if 'SUDO_UID' in os.environ:
 for p in root.rglob('*'):os.chown(p,int(os.environ['SUDO_UID']),int(os.environ['SUDO_GID']))
raise SystemExit(0 if summary['success'] else 1)
