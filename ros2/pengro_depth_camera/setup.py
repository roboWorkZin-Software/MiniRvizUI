from setuptools import find_packages, setup


package_name = 'pengro_depth_camera'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Pengro maintainers',
    maintainer_email='thanusree@todo.todo',
    description='Real RGB-D visualization and point depth measurements for Gemini 2.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'depth_camera_node = pengro_depth_camera.depth_camera:main',
        ],
    },
)
