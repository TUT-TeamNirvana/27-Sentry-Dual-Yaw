#!/usr/bin/env python3
"""Read a bag without publishing ROS data; report raw Livox/IMU semantics."""
import argparse
import bisect
import collections
import json
import math
import statistics

def inspect(path):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('', ''))
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}
    imu, scans, norms, tags = [], [], [], collections.Counter()
    sizes, spans, offsets, counts = [], [], [], collections.Counter()
    mismatches = 0
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic not in ('/livox/lidar', '/livox/imu'):
            continue
        m = deserialize_message(data, types[topic])
        stamp = m.header.stamp.sec * 10**9 + m.header.stamp.nanosec
        counts[topic] += 1
        if topic == '/livox/imu':
            imu.append(stamp)
            a = m.linear_acceleration
            norms.append(math.sqrt(a.x*a.x+a.y*a.y+a.z*a.z))
        else:
            ts = [p.offset_time for p in m.points]
            mismatches += int(m.point_num != len(m.points))
            sizes.append(len(m.points))
            spans.append((max(ts)-min(ts)) if ts else 0)
            offsets.append(stamp-int(m.timebase))
            scans.append((int(m.timebase)+min(ts),int(m.timebase)+max(ts)) if ts else (stamp,stamp))
            tags.update(p.tag for p in m.points)
    def stats(values):
        return {'min':min(values),'median':statistics.median(values),'max':max(values)} if values else None
    imu_gaps = [b-a for a,b in zip(imu,imu[1:])]
    scan_gaps = [b[0]-a[0] for a,b in zip(scans,scans[1:])]
    coverage = sum(bool(imu) and imu[0]<=a and imu[-1]>=b for a,b in scans)
    coverage_gaps=[]
    for start,end in scans:
        lo=max(0,bisect.bisect_right(imu,start)-1)
        hi=min(len(imu)-1,bisect.bisect_left(imu,end))
        if hi>lo:coverage_gaps.append(max(imu_gaps[lo:hi]))
    return {'bag':str(path),'counts':dict(counts),'point_count':stats(sizes),
            'point_num_mismatch':mismatches,'tag_counts':dict(tags),'scan_span_ns':stats(spans),
            'header_minus_timebase_ns':stats(offsets),'imu_acceleration_norm_raw':stats(norms),
            'imu_interval_ns':stats(imu_gaps),'scan_interval_ns':stats(scan_gaps),
            'imu_nonincreasing':sum(x<=0 for x in imu_gaps),
            'scan_nonincreasing':sum(x<=0 for x in scan_gaps),
            'scans_with_imu_boundary_coverage':coverage,'scan_count':len(scans),
            'max_imu_gap_inside_scans_ns':max(coverage_gaps) if coverage_gaps else None,
            'scope':'offline decode only; no ROS publication, static-IMU assumption or motion validation'}

if __name__ == '__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag');parser.add_argument('--output');args=parser.parse_args()
    report=json.dumps(inspect(args.bag),indent=2,allow_nan=False)
    if args.output:
        from pathlib import Path
        Path(args.output).write_text(report+'\n',encoding='utf-8')
    else:print(report)
