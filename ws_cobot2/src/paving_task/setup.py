from setuptools import find_packages, setup

package_name = 'paving_task'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[('share/ament_index/resource_index/packages', ['resource/' + package_name]),
                ('share/' + package_name, ['package.xml'])],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='C-1',
    maintainer_email='team@example.com',
    description='HMI의 [블록 설치] 명령을 받아 비전으로 블록을 놓는 작업 노드',
    license='MIT',
    entry_points={'console_scripts': ['paving_task = paving_task.node:main',
                                      'block_place_stock = paving_task.block_place_stock:main',
                                      'take_three = paving_task.take_three:main']},
)
