from pathlib import Path
import csv,json,hashlib,statistics
root=Path(__file__).resolve().parent;p=root/'default_after_replacement'
rows=list(csv.DictReader((p/'frames.csv').open()));formal=[r for r in rows if 10<=float(r['received_s'])<130]
calls=list(csv.DictReader((p/'sdk_calls.csv').open()));e=json.loads((p/'exit.json').read_text())
assert e['success'] and all(int(r['status'])==0 for r in calls)
assert all((int(r['width']),int(r['height']))==(1280,1024) for r in rows)
assert 'CameraUnInit status=0' in (p/'run.log').read_text()
assert (root/'camera.yaml').read_bytes()==Path('configs/camera.yaml').read_bytes()
paths=sorted(set(l.split()[-1] for l in (p/'process_maps.txt').read_text().splitlines() if 'libMVSDK.so' in l))
assert paths==[str(Path('io/mindvision/lib/arm64/libMVSDK.so').resolve())],paths
sdk=Path('build/mindvision-official-sdk')
for arch,original in [('arm64','arm64'),('amd64','x64')]:assert Path(f'io/mindvision/lib/{arch}/libMVSDK.so').read_bytes()==(sdk/'lib'/original/'libMVSDK.so').read_bytes()
for f in Path('io/mindvision/include').glob('*.h'):assert f.read_bytes()==(sdk/'include'/f.name).read_bytes()
ages=sorted(float(r['host_buffer_to_consumer_ms']) for r in formal)
k=(len(ages)-1)*.95;i=int(k);p95=ages[i]+(ages[min(i+1,len(ages)-1)]-ages[i])*(k-i)
summary={'exit':e,'total_frames':len(rows),'formal_frames':len(formal),'formal_seconds':120,'BGR_FPS':len(formal)/120,'dimensions':[1280,1024],'host_dequeue_to_consumer_ms':{'mean':statistics.mean(ages),'p95':p95,'max':max(ages)},'SDK_call_counts':{name:sum(r['call']==name for r in calls) for name in ['get','process','release']},'SDK_errors':0,'actual_sdk_paths':paths,'bundled_libraries_and_headers_match_official_package':True,'default_config_matches':True,'new_kernel_messages':(p/'kernel_after.log').read_text().removeprefix((p/'kernel_before.log').read_text()),'not_verified':['USB3.0 with replacement','30-minute stability','complete ROS/inference build','x86_64 hardware','IMU compilation: pre-existing missing usleep declaration']}
(root/'verification.json').write_text(json.dumps(summary,indent=2)+'\n')
print(json.dumps(summary,indent=2))
