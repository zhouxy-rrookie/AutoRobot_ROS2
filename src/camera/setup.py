from setuptools import find_packages, setup


package_name = 'camera'


setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/d435i.launch.py']),
        ('share/' + package_name + '/launch', ['launch/d435i_with_rviz.launch.py']),
        ('share/' + package_name + '/config', ['config/d435i.yaml']),
        ('share/' + package_name + '/rviz', ['rviz/d435i.rviz']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='user',
    maintainer_email='user@example.com',
    description='ROS 2 bringup package for Intel RealSense D435i.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [],
    },
)
