from setuptools import setup

package_name = 'robot_description'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='abhirami',
    maintainer_email='abhiramimrd@gmail.com',
    description='Robot description package',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [],
    },
)