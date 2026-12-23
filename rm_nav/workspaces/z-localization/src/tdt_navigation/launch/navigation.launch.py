"""Navigation with optional upstream localization. SP25 owns the serial device."""
from pathlib import Path
import sys
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,OpaqueFunction,IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    share=Path(get_package_share_directory('tdt_navigation'))
    sys.path.insert(0,str(Path(get_package_share_directory('tdt_navigation')).parents[1]/'lib/tdt_navigation'))
    from runtime_config import prepare,backend_parameters
    def setup(context):
        arg=lambda name:LaunchConfiguration(name).perform(context)
        def boolean(name):
            value=arg(name).lower()
            if value not in ('true','false'):raise ValueError(name+' must be true/false')
            return value=='true'
        cfg=prepare(arg('config_file'),arg('site_file') or None)
        sim=boolean('use_sim_time');localization=boolean('localization');driver=boolean('driver')
        if sim and cfg['output']=='nv1':raise ValueError('NV1 disallows simulated clock')
        if driver and sim:raise ValueError('live driver and simulation clock cannot be combined')
        if cfg['profile']=='offline' and (driver or localization):
            raise ValueError('offline fixture cannot launch real localization/driver; use a separate replay flow')
        actions=[]
        if localization:
            front=Path(get_package_share_directory('frontend'));back=Path(get_package_share_directory('backend'))
            actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(str(front/'launch/lio.launch.py')),
                launch_arguments={'config':arg('frontend_config') or str(front/'config/lio.yaml'),
                                  'use_sim_time':str(sim).lower(),'coordinated_reset':'true'}.items()))
            params=backend_parameters(back/'config/backend.yaml',cfg)
            actions.append(Node(package='backend',executable='backend_node',name='backend_node',output='screen',
                                parameters=[params,{'use_sim_time':sim}]))
        if driver:
            config=Path(arg('driver_config'))
            if not config.is_file():raise ValueError('driver_config is required for live driver')
            livox=Path(get_package_share_directory('livox_ros_driver2'))
            actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(str(livox/'launch_ROS2/msg_MID360_launch.py')),
                            launch_arguments={'user_config_path':str(config)}.items()))
        actions.append(Node(package='tdt_navigation',executable='navigation_node',name='navigation_node',output='screen',
                            parameters=[{'config_file':str(Path(arg('config_file')).resolve()),'site_file':cfg['site_file'],'use_sim_time':sim}]))
        return actions
    defaults={'config_file':str(share/'config/runtime.yaml'),'site_file':'','localization':'false',
              'driver':'false','driver_config':'','frontend_config':'','use_sim_time':'false'}
    return LaunchDescription([*(DeclareLaunchArgument(k,default_value=v) for k,v in defaults.items()),OpaqueFunction(function=setup)])
