from glob import glob

from setuptools import find_packages, setup

package_name = 'fpv_course'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/config/experiments', glob('config/experiments/*.yaml')),
        ('share/' + package_name + '/config/cartographer', glob('config/cartographer/*.lua')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Kostiantyn Pshoniak',
    maintainer_email='vboxuser@todo.todo',
    description='Course project, variant 43',
    license='Apache-2.0',
    extras_require={'test': ['pytest', 'pytest-cov']},
    entry_points={'console_scripts': [
        'mission = fpv_course.mission.main:main',
        'safety_monitor = fpv_course.safety.safety_monitor_node:main',
    ]},
)
