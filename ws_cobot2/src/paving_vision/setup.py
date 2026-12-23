from setuptools import find_packages, setup

package_name = 'paving_vision'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/T_gripper2camera.npy']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='C-1',
    maintainer_email='team@example.com',
    description='RealSense 영상으로 블록의 BASE 좌표와 각도를 구한다',
    license='MIT',
    entry_points={'console_scripts': ['block_locator = paving_vision.block_locator:main']},
)
