import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'pepper_biblo'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'resource'), [
            'resource/books_dataset.json',
            'resource/library_qa.top',
            'resource/library_welcome.top',
            'resource/library_confirm.top'
        ]),
        (os.path.join('share', package_name, 'resource', 'book_covers'), glob('resource/book_covers/*')),
        (os.path.join('share', package_name, 'resource', 'sift_descriptors'), glob('resource/sift_descriptors/*')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='jay',
    maintainer_email='jay@todo.todo',
    description='Pepper Library Assistant package for ROS 2',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'pepper_biblio_master = pepper_biblo.pepper_biblio_master:main',
            'pepper_vision = pepper_biblo.pepper_vision:main',
            'pepper_teleop = pepper_biblo.teleop:main'
        ],
    },
)
