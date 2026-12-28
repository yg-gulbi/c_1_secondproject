from setuptools import find_packages, setup

package_name = 'paving_hmi'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/paving.launch.py']),   # 12-23 chan: HMI 닫으면 작업 노드도 종료
        # 12-15: 파트1 CAD (origin/main hardware/cad) 스크래퍼 V5·받침 V1 STL → HMI 3D·RViz 그림
        # 12-16: 다짐판 06_tamper.stl (origin/main hardware/cad/rg2_roller_v6_d64/FDM, 판 70 x 76 x 8 + RG2 손잡이) → rg2_tamper_06
        ('share/' + package_name + '/cad', ['resource/cad/rg2_scraper_v5.stl', 'resource/cad/rg2_scraper_stand_v1.stl',
                                            'resource/cad/rg2_tamper_06.stl',
                                            # 12-16: 롤러 v6 D64 (origin/main hardware/cad/rg2_roller_v6_d64/cad fork+pin+clip, roller63, stand, 1 mm 로 줄임)
                                            'resource/cad/rg2_roller_fork_v6.stl', 'resource/cad/rg2_roller_wheel_v6.stl',
                                            'resource/cad/rg2_roller_stand_v6.stl']),
        # 12-28 chan: CCTV 사람 감지 모델 (YOLOv8n COCO 공식, github ultralytics/assets v8.3.0, 6.5 MB)
        ('share/' + package_name + '/models', ['models/yolov8n_coco.pt']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='rokey',
    maintainer_email='user@example.com',
    description='M0609 paving block HMI',
    license='MIT',
    entry_points={
        'console_scripts': [
            'paving_hmi = paving_hmi.hmi_main:main',
            'paving_task_sim = paving_hmi.task_sim:main',
            'paving_db_logger = paving_hmi.db_logger:main',
        ],
    },
)
