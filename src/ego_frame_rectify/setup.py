from setuptools import find_packages, setup

package_name = 'ego_frame_rectify'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/livox_input.launch.py']),
        ('share/' + package_name + '/launch', ['launch/rectify.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='orinnx',
    maintainer_email='orinnx@todo.todo',
    description='Rectify FAST_LIO2 output frame for EGO planner',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'rectify_frame_node = ego_frame_rectify.rectify_frame_node:main',
            'livox_input_rectify_node = ego_frame_rectify.livox_input_rectify_node:main',
        ],
    },
)
