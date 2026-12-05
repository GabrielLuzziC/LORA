from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'lora_robot'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Gabriel Luzzi',
    maintainer_email='gabriel@todo.todo',
    description='Pacote de bringup, leitura direta de sensores e controle do robo LORA',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'filtro_node = lora_robot.filtro_node:main',
            'bridge_node = lora_robot.bridge_node:main',
            'teleop_node = lora_robot.teleop_node:main',
        ],
    },
)
