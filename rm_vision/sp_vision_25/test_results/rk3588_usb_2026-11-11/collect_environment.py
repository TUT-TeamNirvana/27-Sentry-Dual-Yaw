import hashlib
import json
from pathlib import Path
import subprocess

root=Path(__file__).resolve().parent
out=root/'environment'
commands={
 'identity':['id'], 'model':['sh','-c',"tr '\\0' '\\n' < /sys/firmware/devicetree/base/model; tr '\\0' '\\n' < /sys/firmware/devicetree/base/compatible"],
 'usb_tree_resume':['lsusb','-t'], 'video_devices_resume':['v4l2-ctl','--list-devices'],
 'device_links':['sh','-c','ls -l /dev/v4l/by-id /dev/v4l/by-path /dev/mpp_service /dev/rga /dev/dma_heap /dev/dri'],
 'packages':['sh','-c',"dpkg-query -W '*mpp*' '*rga*' '*opencv*' 2>&1"],
 'ldconfig':['ldconfig','-p'], 'kernel_resume':['dmesg'],
 'usb_debug_resume':['sudo','-n','cat','/sys/kernel/debug/usb/devices'],
 'usbmon_available':['sudo','-n','ls','-l','/sys/kernel/debug/usb/usbmon'],
 'drivers':['sh','-c',"lsmod; ls -l /sys/bus/platform/drivers/*mpp* /sys/bus/platform/drivers/*rga* 2>&1; cat /sys/module/uvcvideo/parameters/quirks"],
 'kernel_config':['sh','-c',"zcat /proc/config.gz | grep -E 'USB_MON|VIDEO_ROCKCHIP|ROCKCHIP_MPP|ROCKCHIP_RGA'"],
 'cpu_policies':['sh','-c','for p in /sys/devices/system/cpu/cpufreq/policy*; do cat "$p/related_cpus" "$p/scaling_governor" "$p/cpuinfo_max_freq" "$p/scaling_max_freq"; done'],
 'process_load':['ps','-eo','pid,comm,pcpu,pmem'], 'disk':['df','-h','.'],
}
for n in [40,42,44,46]:
 commands[f'video{n}_udev']=['udevadm','info','--query=property',f'--name=/dev/video{n}']
 commands[f'video{n}_controls_resume']=['v4l2-ctl','-d',f'/dev/video{n}','--list-ctrls-menus']
 commands[f'video{n}_jpeg_controls']=['v4l2-ctl','-d',f'/dev/video{n}','--get-jpeg-comp']
records=[]
for name,cmd in commands.items():
 p=subprocess.run(cmd,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True)
 (out/(name+'.log')).write_text(p.stdout)
 records.append({'name':name,'command':cmd,'exit_code':p.returncode})
(out/'commands.json').write_text(json.dumps(records,indent=2))
usb=[]
for i,n in enumerate([40,42,44,46],1):
 p=Path(f'/sys/bus/usb/devices/1-1.2.{i}')
 fields={'capture_node':f'/dev/video{n}','usb_path':str(p.resolve()),'interface_path':str(Path(f'/sys/class/video4linux/video{n}/device').resolve()),'role':'unverified'}
 for key in ['idVendor','idProduct','serial','manufacturer','product','speed','busnum','devnum','bDeviceClass']:
  fields[key]=(p/key).read_text().strip() if (p/key).exists() else None
 usb.append(fields)
(out/'camera_topology.json').write_text(json.dumps(usb,indent=2))
libs=[]
for name in ['librockchip_mpp.so.1','librga.so.2']:
 p=Path('/lib/aarch64-linux-gnu')/name
 libs.append({'soname':name,'loaded_candidate_path':str(p.resolve()),'sha256':hashlib.sha256(p.read_bytes()).hexdigest()})
(out/'library_hashes.json').write_text(json.dumps(libs,indent=2))
(root/'original_config.yaml').write_bytes((root.parent.parent/'configs/usb_rk3588.yaml').read_bytes())
(root/'provenance.json').write_text(json.dumps({'branch':'feat/rk3588-usb-decode','commit':'27eef6e32760eb40e1ab42b1c3c6d74b8b4567ea','client_resume_date':'2026-11-13','original_config_sha256':hashlib.sha256((root/'original_config.yaml').read_bytes()).hexdigest()},indent=2))
print(json.dumps({'commands':len(records),'failed':[x['name'] for x in records if x['exit_code']]}))
