from setuptools import find_packages, setup

package_name = 'paving_flatten'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/site.json']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='C-1',
    maintainer_email='team@example.com',
    description='포인트클라우드로 인도 바닥의 높이 지도를 만든다',
    license='MIT',
    entry_points={'console_scripts': ['height_map = paving_flatten.height_map_node:main']},
)
