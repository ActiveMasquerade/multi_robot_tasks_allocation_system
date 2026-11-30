from setuptools import find_packages, setup

package_name = 'fleet_management'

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
            "task_manager=fleet_management.task_manager:main",
            "task_executor=fleet_management.task_executor:main",
            "send_tasks=fleet_management.send_tasks:main"
        ],
    },
)
