from glob import glob

from setuptools import setup

package_name = 'mobile_robot_fleet'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name, package_name + '.gui'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*')),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/resources', glob('resources/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Yalçın OLGAÇ',
    maintainer_email='yalcinolgac95@gmail.com',
    description='Filo yönetimi ve operatör arayüzü',
    license='Proprietary',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'fleet_manager = mobile_robot_fleet.fleet_manager:main',
            'robot_agent = mobile_robot_fleet.robot_agent:main',
            'sim_cargo = mobile_robot_fleet.sim_cargo:main',
            'load_generator = mobile_robot_fleet.load_generator:main',
            'sim_people = mobile_robot_fleet.sim_people:main',
            'fleet_gui = mobile_robot_fleet.gui.app:main',
        ],
    },
)
