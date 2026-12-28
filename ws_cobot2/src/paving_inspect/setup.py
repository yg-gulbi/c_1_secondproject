from glob import glob

from setuptools import find_packages, setup

package_name = 'paving_inspect'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='C-1',
    maintainer_email='todo@example.com',
    description='C-1 단차 검사',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'inspect_node = paving_inspect.inspect_node:main',
            'tamp_flat = paving_inspect.tamp_flat:main',
            'roller_test = paving_inspect.roller_test:main',
            'depth_step = paving_inspect.depth_step_node:main',
            'repair_lift = paving_inspect.repair_lift_node:main',
            'repair_scrap = paving_inspect.repair_scrap_node:main',
            'repair_tamp = paving_inspect.repair_tamp_node:main',
            'repair = paving_inspect.repair_node:main',
            'repair_serve = paving_inspect.repair_serve:main',   # 12-28 chan: HMI 부분 보수 요청
        ],
    },
)
