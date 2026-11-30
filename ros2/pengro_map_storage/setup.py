from setuptools import find_packages, setup

package_name = 'pengro_map_storage'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools', 'PyYAML'],
    zip_safe=True,
    maintainer='thanusree',
    maintainer_email='thanusree@todo.todo',
    description='ROS 2 storage for real OccupancyGrid maps.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'map_storage = pengro_map_storage.map_storage:main',
        ],
    },
)
