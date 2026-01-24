from setuptools import find_packages, setup

package_name = 'fleet_common'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/fleet_common/resource', ['resource/locations.yaml']),
        ('share/fleet_common/', ['resource/robots.yaml']),
        ('share/fleet_common/maps', ['maps/my_map.yaml','maps/my_map.pgm']),
        ('share/fleet_common/params', ['params/nav2.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='root',
    maintainer_email='elderhu373@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            "location_registry=fleet_common.location_registry:main"
        ],
    },
)
