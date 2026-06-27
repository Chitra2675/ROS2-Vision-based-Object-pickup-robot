from setuptools import find_packages, setup

package_name = 'object_pickup'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='shyam',
    maintainer_email='shyamrithin44@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
        'yellow_detector = object_pickup.yellow_detector:main',
        'object_follower = object_pickup.object_follower:main',
        'dashboard = object_pickup.dashboard:main',
        'yolo_detector = object_pickup.yolo_detector:main',
        
        ],
    },
)
