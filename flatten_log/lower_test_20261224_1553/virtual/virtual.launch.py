"""가상 로봇(에뮬레이터)만 이 PC 안에서 켠다. bringup.launch.py 에서 화면(RViz)과 가상 그리퍼를 뺀 것. 실제 로봇 주소는 쓰지 않는다."""
import os
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, FindExecutable
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    x = os.path.join(share('m0609_rg2_bringup'), 'xacro', 'my_m0609_rg2.urdf.xacro')
    urdf = Command([FindExecutable(name='xacro'), ' ', x, ' name:=dsr01 host:=127.0.0.1 rt_host:="" port:=12345 mode:=virtual model:=m0609 update_rate:=100'])
    kw = dict(namespace='dsr01', output='screen')
    emu = Node(package='dsr_bringup2', executable='run_emulator', parameters=[{'name': 'dsr01', 'host': '127.0.0.1', 'port': 12345, 'mode': 'virtual', 'model': 'm0609', 'gripper': 'none', 'mobile': 'none'}], **kw)
    ctl = Node(package='controller_manager', executable='ros2_control_node', parameters=[{'robot_description': ParameterValue(urdf, value_type=str)}, {'update_rate': 100},
               os.path.join(share('dsr_controller2'), 'config', 'dsr_controller2.yaml')], **kw)
    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher', parameters=[{'robot_description': ParameterValue(urdf, value_type=str)}], **kw)
    a = Node(package='controller_manager', executable='spawner', arguments=['joint_state_broadcaster', '-c', 'controller_manager'], **kw)
    b = Node(package='controller_manager', executable='spawner', arguments=['dsr_controller2', '-c', 'controller_manager'], **kw)
    return LaunchDescription([emu, ctl, rsp, a, RegisterEventHandler(OnProcessExit(target_action=a, on_exit=[b]))])
