from setuptools import find_packages, setup

package_name = 'robot_control_app'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', [f'resource/{package_name}']),
        (f'share/{package_name}', ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='abhirami',
    maintainer_email='abhiramimrd@gmail.com',
    description='Deterministic keyboard control for a robot arm using direct joint trajectory commands',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'keyboard_control = robot_control_app.keyboard_control_node:main',
            'keyboard_control_node = robot_control_app.keyboard_control_node:main',
        ],
    },
)