from setuptools import find_packages, setup


package_name = 'pengro_perception'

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
    description='RGB-D person detection for Pengro.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'camera_person_detector = '
            'pengro_perception.person_detector:main',
        ],
    },
)
