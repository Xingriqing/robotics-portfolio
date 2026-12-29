from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'car_driver'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='orangepi',
    maintainer_email='orangepi@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'driver = car_driver.driver:main',
            'apriltag_detect = car_driver.apriltag_detect:main',
            'global_localizer = car_driver.global_localizer:main',
            'rviz_markers = car_driver.rviz_markers:main',
            'tag_task_manager = car_driver.tag_task_manager:main',
            'start_button_gui = car_driver.start_button_gui:main',
        ],
    },
)
