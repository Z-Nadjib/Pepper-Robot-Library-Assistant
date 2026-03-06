from setuptools import setup, find_packages
import os
from glob import glob

package_name = 'pepper_vision'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(),

    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),

        ('share/' + package_name, ['package.xml']),

        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.xml')),

        # fichiers ML
        (os.path.join('share', package_name, 'book_recognition', 'experiments', 'exp_001'),
            glob('book_recognition/experiments/exp_001/*')),
    ],

    install_requires=['setuptools'],
    zip_safe=True,

    maintainer='ghiles',
    maintainer_email='ghiles@todo.todo',
    description='Pepper vision package (camera + inference)',
    license='TODO',

    entry_points={
        'console_scripts': [
            'vision = book_recognition.vision:main',
            'web_cam = book_recognition.web_cam:main',
        ],
    },
)