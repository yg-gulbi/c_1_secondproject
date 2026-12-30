from setuptools import find_packages, setup

package_name = 'paving_flatten'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/site.json', 'config/bed_lower.json', 'config/robot.json', 'config/areas.json']),
        ('share/' + package_name + '/models', ['models/ppo_sweep.pt']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='C-1',
    maintainer_email='team@example.com',
    description='포인트클라우드로 인도 바닥의 높이 지도를 만들고 스크래퍼로 고른다',
    license='MIT',
    entry_points={'console_scripts': ['height_map = paving_flatten.height_map_node:main',
                                      'one_stroke = paving_flatten.stroke_node:main',
                                      'flatten_region = paving_flatten.region_node:main',
                                      'flatten_serve = paving_flatten.serve_node:main',
                                      'measure_gap = paving_flatten.gap_node:main',
                                      'lower_test = paving_flatten.lower_node:main',
                                      'find_scraper = paving_flatten.pick_node:look',
                                      'pick_test = paving_flatten.pick_node:main']},
)
