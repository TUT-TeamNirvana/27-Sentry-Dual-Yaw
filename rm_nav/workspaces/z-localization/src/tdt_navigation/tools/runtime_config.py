#!/usr/bin/env python3
"""Resolve and validate navigation inputs before launching any process."""
from pathlib import Path
import importlib.util
import math
import sys
sys.path.insert(0,str(Path(__file__).resolve().parent))
from site_config import read_yaml,load_map,audit_site,finite,NV1_CONTRACTS

def select_mode(directory):
    if directory is None:return 'mapping'
    p=Path(directory)
    if not p.is_dir() or not (p/'clouds').is_dir() or not any((p/'clouds').glob('*.pcd')) or any(
            not (p/f).is_file() or (p/f).stat().st_size==0 for f in ('keyframes.txt','sc_descriptors.bin')):
        raise ValueError('invalid/empty T-DT prior-map bundle')
    return 'localization'

def prepare(runtime_file,site_override=None):
    runtime_file=Path(runtime_file).resolve();cfg=read_yaml(runtime_file)
    site_path=Path(site_override).resolve() if site_override else (runtime_file.parent/cfg['site_file']).resolve()
    site=read_yaml(site_path);profile=site.get('profile')
    if profile not in ('offline','deployment'):raise ValueError('explicit offline/deployment profile required')
    if cfg.get('output') not in ('preview','nv1'):raise ValueError('invalid output')
    if cfg['output']=='nv1':
        if profile!='deployment':raise ValueError('NV1 requires deployment')
        contract=site.get('bridge',{}).get('firmware_navigation_contract')
        if contract not in NV1_CONTRACTS:
            raise ValueError('NV1 requires confirmed NV1 or NV1_RX_TTL firmware')
        expected_clock=NV1_CONTRACTS[contract]
        if site.get('timing',{}).get('mcu_clock_mapping')!=expected_clock:
            raise ValueError(f'{contract} requires {expected_clock}')
        if not isinstance(cfg.get('navigation_socket'),str) or not cfg['navigation_socket']:
            raise ValueError('NV1 requires navigation_socket')
    if profile=='deployment':
        issues=audit_site(site,site_path.parent)
        if issues:raise ValueError('unresolved deployment inputs: '+', '.join(issues))
    for section,keys in [('alignment',('translation_m','rpy_deg')),
                         ('calibration',('rpy_gimbal_from_imu_deg','imu_to_axis_imu_m','axis_to_base_chassis_m'))]:
        for key in keys:
            v=site.get(section,{}).get(key)
            if not isinstance(v,list) or len(v)!=3 or not all(map(finite,v)):raise ValueError(f'unresolved {section}.{key}')
    if any(site['calibration']['axis_to_base_chassis_m']):
        raise ValueError('non-coaxial installation requires measured joint feedback; unsupported by this runtime')
    for key in ('swept_radius_m','braking_lower_bound_mps2','uncertainty_margin_m','ground_z_map_m',
                'obstacle_min_height_m','obstacle_max_height_m','self_filter_radius_m'):
        if not finite(site['calibration'].get(key)):raise ValueError('unresolved calibration.'+key)
    mapfile=(site_path.parent/site['map']['metadata_file']).resolve();grid=load_map(mapfile)
    if read_yaml(mapfile).get('frame')!='map':raise ValueError('planning map frame must be map')
    prior=site.get('prior_map',{}).get('directory')
    if prior is not None:prior=str((site_path.parent/prior).resolve())
    return {**cfg,'profile':profile,'site':site,'site_file':str(site_path),'map_file':str(mapfile),'map':grid,
            'tuning_file':str((runtime_file.parent/cfg['tuning_file']).resolve()),'mode':select_mode(prior),'prior_map':prior}

def backend_parameters(default_config,cfg):
    # Reuse the upstream inheritance parser rather than invent a second merger.
    from ament_index_python.packages import get_package_share_directory
    path=Path(get_package_share_directory('backend'))/'launch/backend.launch.py'
    spec=importlib.util.spec_from_file_location('upstream_backend_launch',path)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    p=module.load_params(default_config)
    p['uwb']['enabled']=False;p['uwb']['estimate_zero_pose_online']=False
    p['prior_map']['enabled']=cfg['mode']=='localization'
    if cfg['prior_map']:p['prior_map']['directory']=cfg['prior_map']
    p['loop']['enabled']=cfg['mode']=='localization'
    p['startup_hint']['force_until_matched']=False
    # Navigation consumes raw IMU/map→odom, with its measured alignment applied separately.
    p['common']['body']={'rotation':{'roll_deg':0.0,'pitch_deg':0.0,'yaw_deg':0.0},
                         'offset':{'x':0.0,'y':0.0,'z':0.0},'frame':cfg['site']['frames']['imu']}
    p['visualization']['enabled']=False
    return p
