from setuptools import find_packages, setup


package_name = 'mid360'


setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/mid360.launch.py']),
        ('share/' + package_name + '/launch', ['launch/mid360_with_rviz.launch.py']),
        ('share/' + package_name + '/launch', ['launch/d435i_mid360.launch.py']),
        ('share/' + package_name + '/launch', ['launch/relocalization.launch.py']),
        ('share/' + package_name + '/launch', ['launch/mid360_fastlio.launch.py']),
        ('share/' + package_name + '/launch', ['launch/mid360_global_localization.launch.py']),
        ('share/' + package_name + '/config', ['config/mid360.json']),
        ('share/' + package_name + '/config', ['config/fastlio_mid360.yaml']),
        ('share/' + package_name, ['README.md']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='user',
    maintainer_email='user@example.com',
    description='ROS 2 bringup package for the Livox MID-360.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'mid360_relocalization = mid360.relocalization_node:main',
            'mid360_global_pose_cli = mid360.global_pose_cli:main',
        ],
    },
)
