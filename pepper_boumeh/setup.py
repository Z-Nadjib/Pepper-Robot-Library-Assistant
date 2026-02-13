from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'pepper_boumeh'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.xml')),
        (os.path.join('share', package_name, 'resource'), glob('resource/*.top')),

    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='nadjib',
    maintainer_email='nadjib@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'teleop = pepper_boumeh.teleop:main',
            'autonomous = pepper_boumeh.autonomous:main',
            'tts = pepper_boumeh.tts:main',
            'dialogue = pepper_boumeh.dialogue:main',
            'vision = pepper_boumeh.vision:main'
        ],
    },
)
