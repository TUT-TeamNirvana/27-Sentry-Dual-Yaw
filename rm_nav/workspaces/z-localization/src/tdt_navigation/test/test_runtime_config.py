import importlib.util
from pathlib import Path
import pytest
spec=importlib.util.spec_from_file_location('runtime_config',Path(__file__).parents[1]/'tools/runtime_config.py')
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
ROOT=Path(__file__).parents[1]
def test_offline_and_deployment_gates():
    with pytest.raises(ValueError,match='unresolved'):
        m.prepare(ROOT/'config/runtime.yaml')
    cfg=m.prepare(ROOT/'config/runtime.yaml',ROOT/'config/offline_site.yaml')
    assert cfg['profile']=='offline'
    assert cfg['output']=='preview'
    assert cfg['map']['width']==512
    assert cfg['site']['calibration']['swept_radius_m']==.35

def test_mode_select_checks_prior_bundle(tmp_path):
    assert m.select_mode(None)=='mapping'
    with pytest.raises(ValueError):m.select_mode(tmp_path/'missing')
    (tmp_path/'clouds').mkdir();(tmp_path/'keyframes.txt').write_text('')
    with pytest.raises(ValueError):m.select_mode(tmp_path)

def test_effective_backend_config_uses_upstream_parser():
    from ament_index_python.packages import get_package_share_directory
    cfg=m.prepare(ROOT/'config/runtime.yaml',ROOT/'config/offline_site.yaml')
    p=m.backend_parameters(Path(get_package_share_directory('backend'))/'config/backend.yaml',cfg)
    assert p['uwb']['enabled'] is False
    assert p['prior_map']['enabled'] is False
    assert p['loop']['enabled'] is False
    assert p['startup_hint']['force_until_matched'] is False
    assert p['common']['body']['frame']=='imu'
    assert p['common']['body']['rotation']==dict(roll_deg=0.,pitch_deg=0.,yaw_deg=0.)

def test_nv1_rejects_offline_and_unapproved_deployment(tmp_path):
    import yaml
    runtime=yaml.safe_load((ROOT/'config/runtime.yaml').read_text())
    runtime.update(output='nv1',navigation_socket='nv1-test')
    path=tmp_path/'runtime.yaml'
    path.write_text(yaml.safe_dump(runtime))
    with pytest.raises(ValueError,match='requires deployment'):
        m.prepare(path,ROOT/'config/offline_site.yaml')
    site=yaml.safe_load((ROOT/'config/site.yaml').read_text())
    site['bridge']['firmware_navigation_contract']='NV1'
    site['bridge']['protocol_approved']=False
    site['timing']['mcu_clock_mapping']='host_unix_ns'
    cfg=tmp_path/'site.yaml'
    cfg.write_text(yaml.safe_dump(site))
    with pytest.raises(ValueError,match='protocol_approved'):
        m.prepare(path,cfg)

@pytest.mark.parametrize('contract',['A6_GIMBAL','A6','A6_GROUND',None])
def test_nv1_requires_gimbal_contract(tmp_path,contract):
    import yaml
    path=tmp_path/'runtime.yaml'
    path.write_text(yaml.safe_dump(dict(output='nv1',site_file='site.yaml',navigation_socket='test')))
    site=dict(profile='deployment',bridge=dict(protocol_approved=True,firmware_navigation_contract=contract))
    (tmp_path/'site.yaml').write_text(yaml.safe_dump(site))
    with pytest.raises(ValueError,match='NV1'):
        m.prepare(path)

@pytest.mark.parametrize('mapping',[None,'','receive_time','mcu_rx_mono_us'])
def test_nv1_rejects_unconfirmed_clock(tmp_path,mapping):
    import yaml
    path=tmp_path/'runtime.yaml'
    path.write_text(yaml.safe_dump(dict(output='nv1',site_file='site.yaml',navigation_socket='test')))
    site=dict(profile='deployment',bridge=dict(protocol_approved=True,firmware_navigation_contract='NV1'),
              timing=dict(mcu_clock_mapping=mapping))
    (tmp_path/'site.yaml').write_text(yaml.safe_dump(site))
    with pytest.raises(ValueError,match='host_unix_ns'):
        m.prepare(path)

@pytest.mark.parametrize('mapping',[None,'','receive_time','host_unix_ns'])
def test_nv1_rx_ttl_rejects_mismatched_clock(tmp_path,mapping):
    import yaml
    path=tmp_path/'runtime.yaml'
    path.write_text(yaml.safe_dump(dict(output='nv1',site_file='site.yaml',navigation_socket='test')))
    site=dict(profile='deployment',bridge=dict(protocol_approved=True,firmware_navigation_contract='NV1_RX_TTL'),
              timing=dict(mcu_clock_mapping=mapping))
    (tmp_path/'site.yaml').write_text(yaml.safe_dump(site))
    with pytest.raises(ValueError,match='mcu_rx_mono_us'):
        m.prepare(path)

def test_nv1_rx_ttl_accepts_matching_clock_pair(tmp_path):
    import yaml
    path=tmp_path/'runtime.yaml'
    path.write_text(yaml.safe_dump(dict(output='nv1',site_file='site.yaml',navigation_socket='test')))
    site=dict(profile='deployment',bridge=dict(protocol_approved=True,firmware_navigation_contract='NV1_RX_TTL'),
              timing=dict(mcu_clock_mapping='mcu_rx_mono_us'))
    (tmp_path/'site.yaml').write_text(yaml.safe_dump(site))
    with pytest.raises(ValueError,match='unresolved deployment inputs') as exc:
        m.prepare(path)
    assert 'timing.mcu_clock_mapping' not in str(exc.value)
    assert 'bridge.firmware_navigation_contract' not in str(exc.value)
