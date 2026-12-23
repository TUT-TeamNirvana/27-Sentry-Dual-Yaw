#!/usr/bin/env python3
"""Audit deployment evidence and binary map files; never start ROS or send commands."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import yaml

NV1_CONTRACTS = {
    'NV1': 'host_unix_ns',
    'NV1_RX_TTL': 'mcu_rx_mono_us',
}

class UniqueLoader(yaml.SafeLoader):
    pass

def _mapping(loader,node,deep=False):
    result={}
    for key_node,value_node in node.value:
        key=loader.construct_object(key_node,deep=deep)
        if key in result:raise ValueError(f'duplicate YAML key: {key}')
        result[key]=loader.construct_object(value_node,deep=deep)
    return result
UniqueLoader.add_constructor(yaml.resolver.BaseResolver.DEFAULT_MAPPING_TAG,_mapping)

def read_yaml(path):
    data=yaml.load(Path(path).read_text(encoding='utf-8'),Loader=UniqueLoader)
    if not isinstance(data,dict):raise ValueError('configuration must be a mapping')
    return data

def finite(x):
    return isinstance(x,(float,int)) and not isinstance(x,bool) and math.isfinite(x)

def load_map(metadata_file):
    import cv2
    path=Path(metadata_file).resolve();meta=read_yaml(path)
    res=meta.get('resolution');origin=meta.get('origin')
    if not finite(res) or res<=0:raise ValueError('map resolution must be finite and positive')
    if not isinstance(origin,list) or len(origin)!=3 or not all(map(finite,origin)) or origin[2]!=0:
        raise ValueError('map origin must be finite [x,y,0]; rotated map images are unsupported')
    if meta.get('already_inflated') is not False:raise ValueError('require explicitly uninflated obstacle map')
    if not isinstance(meta.get('image'),str) or not meta['image']:raise ValueError('map image path missing')
    image=(path.parent/meta['image']).resolve()
    digest=hashlib.sha256(image.read_bytes()).hexdigest()
    if meta.get('image_sha256')!=digest:raise ValueError('map image SHA256 mismatch/missing')
    pixels=cv2.imread(str(image),cv2.IMREAD_UNCHANGED)
    if pixels is None or pixels.ndim!=2 or str(pixels.dtype)!='uint8' or pixels.size==0 or pixels.size>1000000:
        raise ValueError('require single-channel uint8 map of 1..1000000 cells')
    if not bool(((pixels==0)|(pixels==255)).all()):raise ValueError('binary image must contain only 0 and 255')
    return {'width':int(pixels.shape[1]),'height':int(pixels.shape[0]),'resolution_m':res,
            'origin_map':origin[:2],'cells':pixels[::-1,:].reshape(-1).tolist(),'image_sha256':digest}

def audit_site(data,root):
    issues=[]
    def get(path):
        value=data
        for key in path.split('.'):
            if not isinstance(value,dict):return None
            value=value.get(key)
        return value
    def require(path,predicate):
        if not predicate(get(path)):issues.append(path)
    require('schema_version',lambda x:x==1)
    for name in ('map','odom','imu','rigid_reference'):
        require('frames.'+name,lambda x:isinstance(x,str) and bool(x))
    for name in ('rpy_gimbal_from_imu_deg','imu_to_axis_imu_m','axis_to_base_chassis_m'):
        require('calibration.'+name,lambda x:isinstance(x,list) and len(x)==3 and all(map(finite,x)))
    for name in ('swept_radius_m','braking_lower_bound_mps2','obstacle_max_height_m'):
        require('calibration.'+name,lambda x:finite(x) and x>0)
    for name in ('uncertainty_margin_m','self_filter_radius_m'):
        require('calibration.'+name,lambda x:finite(x) and x>=0)
    for name in ('ground_z_map_m','obstacle_min_height_m'):
        require('calibration.'+name,finite)
    low=get('calibration.obstacle_min_height_m');high=get('calibration.obstacle_max_height_m')
    if finite(low) and finite(high) and high<=low:issues.append('calibration.obstacle_height_order')
    require('startup.axis_position_map_m',lambda x:isinstance(x,list) and len(x)==3 and all(map(finite,x)))
    require('startup.gimbal_yaw_map_deg',finite)
    require('startup.initial_gimbal_angle_source',lambda x:isinstance(x,str) and bool(x))
    require('timing.host_lidar_time_verified',lambda x:x is True)
    contract=get('bridge.firmware_navigation_contract')
    expected_clock=NV1_CONTRACTS.get(contract)
    require('timing.mcu_clock_mapping',lambda x:expected_clock is not None and x==expected_clock)
    for name in ('localization','startup_anchor','external_measurement'):
        require('error_budget_m.'+name,lambda x:finite(x) and x>=0)
    require('bridge.protocol_approved',lambda x:x is True)
    require('bridge.firmware_navigation_contract',lambda x:x in NV1_CONTRACTS)
    for name in ('baseline_report','accepted_limits'):
        require('vision_budget.'+name,lambda x:isinstance(x,str) and bool(x))
    mapfile=get('map.metadata_file')
    if not isinstance(mapfile,str) or not mapfile:issues.append('map.metadata_file')
    else:
        try:load_map(Path(root)/mapfile)
        except (OSError,ValueError,KeyError,yaml.YAMLError) as e:issues.append('map.metadata_file: '+str(e))
    anchors=get('map.anchors')
    if not isinstance(anchors,list) or len(anchors)<3:
        issues.append('map.anchors')
    else:
        try:
            points=[a['map_xy_m'] for a in anchors]
            if any(len(p)!=2 or not all(map(finite,p)) for p in points):raise ValueError('invalid anchor coordinates')
            if not any(abs((b[0]-points[0][0])*(c[1]-points[0][1])-(b[1]-points[0][1])*(c[0]-points[0][0]))>1e-6
                       for b in points[1:] for c in points[2:]):raise ValueError('anchors are collinear')
            if any(not isinstance(a.get('field_mark'),str) or not a['field_mark'] for a in anchors):raise ValueError('missing field mark')
        except (TypeError,KeyError,ValueError) as e:issues.append('map.anchors: '+str(e))
    prior=get('prior_map.directory')
    if prior is not None:
        if not isinstance(prior,str) or not prior:issues.append('prior_map.directory')
        else:
            p=Path(root)/prior
            if not all((p/f).is_file() for f in ('keyframes.txt','sc_descriptors.bin')) or not (p/'clouds').is_dir():
                issues.append('prior_map.directory: invalid T-DT map bundle')
    return issues

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('site');args=parser.parse_args()
    path=Path(args.site);issues=audit_site(read_yaml(path),path.resolve().parent)
    print(json.dumps({'ready_for_integration_review':not issues,'unresolved':issues,
                      'scope':'configuration audit only; no hardware/firmware approval'},indent=2))
    raise SystemExit(2 if issues else 0)
