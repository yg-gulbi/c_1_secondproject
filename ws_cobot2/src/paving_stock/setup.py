from setuptools import find_packages, setup

package_name = 'paving_stock'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/T_gripper2camera.npy']),   # 12-23 chan: 손목 D435 hand-eye (cobot2 교육 값)
        ('share/' + package_name + '/models', ['models/block_defect_yolo11n.pt', 'models/block_obb_yolo11n.pt', 'models/block_obb_v4.pt']),  # 12-24 chan: OBB 4차  # 12-24: OBB 1차  # 12-23 chan: 블록 불량 YOLO (Colab 학습)
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='C-1',
    maintainer_email='team@example.com',
    description='C-1 2차 자재 수량 확인 (D435 깊이만, 규칙 기반)',
    license='MIT',
    entry_points={
        'console_scripts': [
            'stock_depth_calib = paving_stock.stock_depth:calib_main',   # 칸 위치를 아는 경우: 기준 찍기
            'stack_count = paving_stock.stack_count:main',               # 맵 없이 깊이 사진 한 장에서 기둥 세기
            'handeye_refine = paving_stock.handeye:main',               # 12-23 chan: 작업 시작 때 카메라 보정 다시
            'defect_check = paving_stock.defect:main',                 # 12-23 chan: 사진 파일로 불량 판정 (RGB/YOLO)
        ],
    },
)
