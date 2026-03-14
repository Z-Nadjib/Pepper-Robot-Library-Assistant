import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'pepper_slam_navigation'

def get_data_files():
    data_files = [
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ]
    
    # Fichiers de configuration (RViz)
    data_files.append((os.path.join('share', package_name, 'config'), glob('config/*')))
    
    # Fichiers de lancement (Launchers)
    data_files.append((os.path.join('share', package_name, 'launcher'), glob('launcher/*')))
    
    # Fichiers Rosbag dynamiques dans resource/
    for root, dirs, files in os.walk('resource'):
        if files:
            dst = os.path.join('share', package_name, root)
            src_files = [os.path.join(root, f) for f in files]
            data_files.append((dst, src_files))
            
    return data_files

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=get_data_files(),
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='nadjib',
    maintainer_email='boualem-nadjib.zahaf1@etu.univ-lorraine.fr',
    description='SLAM from scratch using RGB-D and Odometry without fiducial markers for Pepper',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'yolo_preprocessing_node = pepper_slam_navigation.processing.yolo_preprocessing:main',
            'tf_to_odom_node = pepper_slam_navigation.processing.tf_to_odom_node:main',
            # vslam_boumeh
            'landmarks_vslam_node = pepper_slam_navigation.vslam_boumeh.landmarks_vslam_node:main',
            'scale_estimator_node = pepper_slam_navigation.vslam_boumeh.scale_estimator_node:main',
            'semantic_cloud_node = pepper_slam_navigation.vslam_boumeh.semantic_cloud_node:main',
            'occupancy_map_node = pepper_slam_navigation.vslam_boumeh.occupancy_map_node:main',
            'visual_occupancy_map_node = pepper_slam_navigation.vslam_boumeh.visual_occupancy_map_node:main',
            # navigation
            'navigation_node = pepper_slam_navigation.navigation.navigation_node:main',
            'robot_simulator_node = pepper_slam_navigation.navigation.robot_simulator_node:main',
        ],
    },
)
