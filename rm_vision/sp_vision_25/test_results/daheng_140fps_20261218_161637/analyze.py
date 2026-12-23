from pathlib import Path
import re, math, datetime, sys
root = Path(__file__).parent
cases = {'rk3588_sentry':(65536,200,8),'base':(65536,200,8),'block':(131072,200,8),
         'urb':(65536,256,8),'buffer':(65536,200,12),'repeat':(65536,200,8)}
print('case,block,urb,buffers,frames,seconds,app_fps,p50_ms,p95_ms,p99_ms,max_ms,over_100ms,delivered,lost,incomplete,timeouts')
for name in sys.argv[1:] or cases:
    s=(root/(name+'.log')).read_text()
    assert 'GXCloseDevice status=0' in s and 'GXStreamOff status=' not in s, name
    size,urbs,buffers=cases[name]
    assert f'daheng_transfer_size={size} ' in s and f'daheng_urb_count={urbs} ' in s
    assert f'max_fps=140.0 allowed_fps=140.0 buffer_count={buffers} buffer_mode=NewestOnly timeout_ms=500' in s
    assert 'throughput_limit_mode=0' in s and 'resolution=1920x1200 pixel_format=17301513 exposure_us=2000.0 gain=10.00' in s
    def stats(event):
        return [int(v) for v in re.search(fr'Daheng {event} delivered=(\d+) lost=(\d+) incomplete=(\d+)',s).groups()]
    counters=[b-a for a,b in zip(stats('start'),stats('stop'))]
    assert min(counters)>=0 and counters[0]>0
    rows=re.findall(r'^\[(.*?)\] \[info\] (\S+) fps$',s,re.M)
    stamps=[datetime.datetime.fromisoformat(t) for t,_ in rows]
    seconds=(stamps[-1]-stamps[0]).total_seconds()
    # The first value is measured from construction, not between two camera frames.
    dt=sorted(1000/float(v) for _,v in rows[1:])
    assert len(dt)>100 and all(math.isfinite(x) and x>0 for x in dt)
    print(name,size,urbs,buffers,len(rows),round(seconds,3),round((len(rows)-1)/seconds,3),
          *(round(dt[math.ceil(q*len(dt))-1],3) for q in [.5,.95,.99,1]),sum(x>100 for x in dt),
          *counters,s.count('GXDQBuf timeout_ms'),sep=',')
