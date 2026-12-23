"""Use the real launch setup to verify startup gates before creating processes."""
import importlib.util
from pathlib import Path
import pytest
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument,OpaqueFunction
ROOT=Path(__file__).parents[1]
spec=importlib.util.spec_from_file_location('navigation_launch',ROOT/'launch/navigation.launch.py')
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)

def actions(**overrides):
    context=LaunchContext()
    context.launch_configurations.update({'config_file':str(ROOT/'config/runtime.yaml'),**overrides})
    description=m.generate_launch_description()
    for action in description.entities:
        if isinstance(action,DeclareLaunchArgument):action.execute(context)
    return next(a for a in description.entities if isinstance(a,OpaqueFunction)).execute(context)

def test_deployment_missing_inputs_fails_before_startup():
    with pytest.raises(ValueError,match='unresolved'):actions()

def test_offline_only_starts_preview_node():
    from launch_ros.actions import Node
    result=actions(site_file=str(ROOT/'config/offline_site.yaml'))
    assert len(result)==1
    assert isinstance(result[0],Node)

@pytest.mark.parametrize('override',[{'driver':'true'},{'localization':'true'},{'driver':'true','use_sim_time':'true'}])
def test_offline_fixture_cannot_start_real_sensor_chain(override):
    with pytest.raises(ValueError):actions(site_file=str(ROOT/'config/offline_site.yaml'),**override)
