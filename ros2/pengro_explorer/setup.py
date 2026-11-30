from setuptools import find_packages, setup

setup(
    name='pengro_explorer',
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/pengro_explorer']),
        ('share/pengro_explorer', ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Pengro Robotics',
    maintainer_email='robotics@example.com',
    description='OccupancyGrid frontier exploration for Pengro.',
    license='Apache-2.0',
    entry_points={'console_scripts': ['explorer = pengro_explorer.explorer:main']},
)
