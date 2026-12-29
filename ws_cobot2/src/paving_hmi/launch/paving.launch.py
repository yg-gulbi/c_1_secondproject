"""HMI + 작업 노드 한 번에 (12-23 chan, 사용자 "창 닫을 때 노드 전부 안 죽임?").

따로 `ros2 run` 으로 띄우면 HMI 창을 닫아도 작업 노드는 계속 살아서 지난 알람·상태를 발행하고,
다음에 HMI 를 켜면 그 알람이 바로 팝업으로 뜬다. 이 launch 로 띄우면 HMI 창을 닫을 때 같이 띄운 노드가 모두 꺼진다.

  ros2 launch paving_hmi paving.launch.py                  # 모의 (paving_task 의 모의 로봇. 실제 로봇에 명령 안 보냄)
  ros2 launch paving_hmi paving.launch.py real_robot:=true # 실제 로봇 (block_place_stock). bringup 을 camera:=true 로 먼저 켤 것
  ... real_robot:=true stack:=slots                        # 적재대를 옛 네 칸 방식으로 쌓았을 때 (기본은 3장씩 나란히)

실제 로봇이면 07 부분 보수 요청 노드(paving_inspect repair_serve)도 같이 켬 (12-28 chan, 사용자 "실제로 돌릴거야"):
  HMI [부분 보수 (로봇)] → repair 실행. 창을 닫으면 보수 중이던 repair 에도 Ctrl+C 가 가서 로봇을 세움.
실제 로봇이면 ② 바닥 평탄화 노드(paving_flatten flatten_serve, 영광 v2)도 같이 켬 (12-29 jhk): 켜질 때는 안 움직이고
  HMI [② 바닥 평탄화만] 요청이 오면 움직인다. 평탄화 중 정지해 스크래퍼를 쥔 채 멈췄으면 스크래퍼를 치우고 이 launch 를 다시 켠다.
block_place_stock 에는 모의 모드가 없어서 모의일 때만 paving_task 를 씀 (12-24 jhk). 둘은 같은 HMI 명령을 받으므로 하나만 켠다.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    real = LaunchConfiguration("real_robot")
    # name 을 주지 않음: 이 노드는 한 프로세스에 노드가 여러 개(두산·HMI·카메라)라 name 을 주면 모두 같은 이름이 됨
    place = Node(package="paving_task", executable="block_place_stock", output="screen", condition=IfCondition(real),
                 parameters=[{"stack": LaunchConfiguration("stack"), "flat": True}])
    mock = Node(package="paving_task", executable="paving_task", name="paving_task", output="screen",
                parameters=[{"real_robot": False}], condition=UnlessCondition(real))
    repair = Node(package="paving_inspect", executable="repair_serve", name="paving_repair_serve", output="screen",
                  condition=IfCondition(real))                     # 12-28 chan: 07 부분 보수 (실제 로봇만)
    # 12-29 jhk: ② 바닥 평탄화 (실제 로봇만). 한 프로세스에 노드가 여러 개라 name 을 주지 않음. 값은 12-29 오전 실제 실행에 쓴 것:
    #   find False = 카메라로 찾지 않고 정해진 받침 자리 pick 에서 바로 집음 (사용자: 위치가 정해져 있음. 위쪽 인도를 찍는 자리에서는 받침이 화면 밖)
    #   pick 스크래퍼 받침 (paving_task level.PICK 과 같은 자리), blade_side 쥔 날끝의 치우침. 받침이나 카메라를 옮기면 다시 잴 것 (docs/branches/v2-통합용.md)
    flat = Node(package="paving_flatten", executable="flatten_serve", output="screen", condition=IfCondition(real),
                parameters=[{"go": True, "each": False, "find": False,
                             "handeye": os.path.join(get_package_share_directory("paving_vision"), "config", "T_gripper2camera.npy"),
                             "pick": [573.4, -222.3, 54.92, 170.6, 179.02, 82.32], "blade_side": [-0.3, -2.5],
                             "out": "~/c1_logs/flatten"}])
    hmi = Node(package="paving_hmi", executable="paving_hmi", name="paving_hmi", output="screen")
    db = Node(package="paving_hmi", executable="paving_db_logger", name="paving_db_logger", output="screen")  # DB 기록 (HMI [DB 열람])
    return LaunchDescription([
        DeclareLaunchArgument("real_robot", default_value="false", description="true = 실제 로봇 (block_place_stock), false = 모의 (paving_task)"),
        DeclareLaunchArgument("stack", default_value="triple",
                              description="적재대: triple = 3장씩 나란히, 자리 자유 (12-28), slots = 옛 네 칸에 한 줄씩"),
        place,
        mock,
        repair,
        flat,
        hmi,
        db,
        RegisterEventHandler(OnProcessExit(target_action=hmi,                  # HMI 창 닫힘 → 전부 종료
                                           on_exit=[EmitEvent(event=Shutdown(reason="HMI 종료"))])),
    ])
