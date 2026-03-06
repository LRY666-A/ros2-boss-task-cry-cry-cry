from setuptools import setup
import os
from glob import glob

package_name = 'fishbot_patrol'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # 安装配置文件
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='lr',
    maintainer_email='lr@example.com',
    description='Fishbot patrol task',
    license='TODO',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'patrol = fishbot_patrol.patrol_node:main',
        ],
    },
)
