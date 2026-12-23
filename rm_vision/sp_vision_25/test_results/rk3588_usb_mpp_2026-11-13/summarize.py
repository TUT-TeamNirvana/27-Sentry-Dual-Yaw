import csv
import json
from pathlib import Path
from statistics import mean

root=Path(__file__).resolve().parent


def rows(path):
    with path.open() as f:return list(csv.DictReader(f))


def dist(values):
    values=sorted(values)
    if not values:return None
    def percentile(p):
        i=(len(values)-1)*p;k=int(i);a=i-k
        return values[k]*(1-a)+values[min(k+1,len(values)-1)]*a
    return {'count':len(values),'mean':mean(values),'p50':percentile(.5),'p95':percentile(.95),'max':values[-1]}


results=[]
for run in sorted((root/'runs').iterdir()):
    if not (run/'case_result.json').exists():continue
    config=json.loads((run/'effective_config.json').read_text())
    start=int((run/'timing.txt').read_text().split('=')[1].strip())
    warmup=10 if config['seconds']>=130 else 0
    begin=start+int(warmup*1e9);end=start+int(config['seconds']*1e9);seconds=config['seconds']-warmup
    captures={str(p):[x for x in rows(run/f'port{p}_frames.csv') if begin<=int(x['host_callback_ns'])<end] for p in config['ports']}
    by_port={}
    events=[]
    for port,records in captures.items():
        sizes=[int(x['jpeg_frame_bytes']) for x in records]
        intervals=[int(b['sequence'])-int(a['sequence']) for a,b in zip(records,records[1:])]
        by_port[port]={'frames':len(records),'BGR_fps':sum(x['valid']=='1' for x in records)/seconds,
            'jpeg_MB_s':sum(sizes)/seconds/1e6,'jpeg_Mbit_s':8*sum(sizes)/seconds/1e6,
            'mean_JPEG_bytes':mean(sizes) if sizes else None,'max_JPEG_bytes':max(sizes,default=0),
            'sequence_gap_events':sum(x>1 for x in intervals),'missing_sequence_indices':sum(max(0,x-1) for x in intervals),
            'decode_us':dist([int(x['decode_total_us']) for x in records]),
            'mpp_us':dist([int(x['mpp_us']) for x in records]),'rga_us':dist([int(x['rga_us']) for x in records]),
            'consumer_age_us':dist([int(x['consumer_age_us']) for x in records]),
            'callback_to_consume_us':dist([int(x['callback_to_consume_us']) for x in records]),
            'callback_thread_tids':sorted(set(int(x['thread_tid']) for x in records)),
            'BGR_strides':sorted(set(int(x['bgr_stride']) for x in records)),
            'dimensions':sorted(set((int(x['decoded_width']),int(x['decoded_height'])) for x in records)),
            'mpp_and_rga_positive_frames':sum(int(x['mpp_us'])>0 and int(x['rga_us'])>0 for x in records)}
        events.extend((int(x['decode_start_ns']),1) for x in records)
        events.extend((int(x['decode_end_ns']),-1) for x in records)
    overlap=maximum=0
    for _,delta in sorted(events):overlap+=delta;maximum=max(maximum,overlap)
    monitor=[x for x in (json.loads(s) for s in (run/'monitor.jsonl').read_text().splitlines())
             if begin/1e9<=x['monotonic_s']<end/1e9 and x.get('tracked_comm')=='uvc_decode']
    total=sum(x['jpeg_MB_s'] for x in by_port.values())
    for item in by_port.values():item['jpeg_byte_share']=item['jpeg_MB_s']/total if total else None
    for window in [1,10]:
        output=[]
        for n in range(seconds//window):
            lo=begin+int(n*window*1e9);hi=lo+int(window*1e9)
            groups={p:[x for x in records if lo<=int(x['host_callback_ns'])<hi] for p,records in captures.items()}
            amount=sum(sum(int(x['jpeg_frame_bytes']) for x in records) for records in groups.values())
            for p,records in groups.items():
                sizes=[int(x['jpeg_frame_bytes']) for x in records];size=sum(sizes)
                output.append({'port':p,'formal_start_s':n*window,'seconds':window,'frames':len(records),'JPEG_bytes':size,
                    'mean_JPEG_bytes':mean(sizes) if sizes else 0,'max_JPEG_bytes':max(sizes,default=0),
                    'MB_s':size/window/1e6,'Mbit_s':8*size/window/1e6,'total_MB_s':amount/window/1e6,'byte_share':size/amount if amount else 0})
        if output:
            with (run/f'windows_{window}s.csv').open('w') as f:
                w=csv.DictWriter(f,fieldnames=output[0].keys());w.writeheader();w.writerows(output)
    report={'run':run.name,'backend':config['backend'],'warmup_s_excluded':warmup,'formal_duration_s':seconds,
        'config':config,'case_result':json.loads((run/'case_result.json').read_text()),'ports':by_port,
        'total_JPEG_MB_s':total,'counters_including_warmup':rows(run/'counters.csv'),
        'maximum_overlapping_decode_calls':maximum,'resource_samples':len(monitor),
        'process_cpu_percent':dist([x['process_cpu_percent'] for x in monitor]),
        'RSS_KiB':dist([x['rss_kib'] for x in monitor]),
        'RSS_first_KiB':monitor[0]['rss_kib'] if monitor else None,'RSS_last_KiB':monitor[-1]['rss_kib'] if monitor else None,
        'temperature_max_millic':max((v for x in monitor for v in x['temperature_millic'].values()),default=None),
        'observed_alternates':{str(p):sorted(set(x['usb_alternate_settings'].get('1-1.2.'+str(p)) for x in monitor)) for p in config['ports']},
        'per_core_load_percent':{cpu:dist([x['cpu_load_percent'][cpu] for x in monitor]) for cpu in (monitor[0]['cpu_load_percent'] if monitor else [])},
        'frequency_khz':{p:dist([x['frequency_khz'][p] for x in monitor]) for p in (monitor[0]['frequency_khz'] if monitor else [])}}
    (run/'summary.json').write_text(json.dumps(report,indent=2));results.append(report)
(root/'summaries.json').write_text(json.dumps(results,indent=2))
print(json.dumps([{'run':x['run'],'exit':x['case_result']['overall_exit'],'formal_s':x['formal_duration_s'],
    'FPS':[v['BGR_fps'] for v in x['ports'].values()],'CPU':x['process_cpu_percent'],'overlapping_calls':x['maximum_overlapping_decode_calls']} for x in results]))
