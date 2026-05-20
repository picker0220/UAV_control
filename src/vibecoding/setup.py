#!/usr/bin/env python3
from setuptools import setup, find_packages

setup(
    name='vibecoding',
    version='1.0.0',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + 'vibecoding']),
        ('share/vibecoding/launch', ['launch/vibecoding_launch.py']),
    ],
    install_requires=['setuptools'],
    author='VibeCoding Team',
    description='无人机智能控制系统',
    license='MIT',
    entry_points={
        'console_scripts': [
            'health_check_node = vibecoding.src.health_check.health_check_node:main',
            'sensor_sync_node = vibecoding.src.sensor_fusion.sensor_sync_node:main',
            'flight_control_node = vibecoding.src.flight_control.flight_control_node:main',
            'gimbal_controller_node = vibecoding.src.gimbal_control.gimbal_controller_node:main',
            'lights_control_node = vibecoding.src.lights_control.lights_control_node:main',
            'semi_autonomous_patrol_node = vibecoding.src.semi_autonomous.semi_autonomous_patrol_node:main',
        ],
    },
)