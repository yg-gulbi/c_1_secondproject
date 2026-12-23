"""HMI + 작업 노드 한 번에 (12-23 chan, 사용자 "창 닫을 때 노드 전부 안 죽임?").

따로 `ros2 run` 으로 띄우면 HMI 창을 닫아도 작업 노드는 계속 살아서 지난 알람·상태를 발행하고,
다음에 HMI 를 켜면 그 알람이 바로 팝업으로 뜬다. 이 launch 로 띄우면 HMI 창을 닫을 때 같이 띄운 노드가 모두 꺼진다.

  ros2 launch paving_hmi paving.launch.py                  # 모의 (로봇 없이)
  ros2 launch paving_hmi paving.launch.py real_robot:=true # 실제 로봇
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    real = LaunchConfiguration("real_robot")
    task = Node(package="paving_task", executable="paving_task", name="paving_task", output="screen",
                parameters=[{"real_robot": ParameterValue(real, value_type=bool)}])   # 글자 "false" 가 True 가 되지 않게
    hmi = Node(package="paving_hmi", executable="paving_hmi", name="paving_hmi", output="screen")
    db = Node(package="paving_hmi", executable="paving_db_logger", name="paving_db_logger", output="screen")  # DB 기록 (HMI [DB 열람])
    return LaunchDescription([
        DeclareLaunchArgument("real_robot", default_value="false", description="true = 실제 로봇"),
        task,
        hmi,
        db,
        RegisterEventHandler(OnProcessExit(target_action=hmi,                  # HMI 창 닫힘 → 전부 종료
                                           on_exit=[EmitEvent(event=Shutdown(reason="HMI 종료"))])),
    ])
