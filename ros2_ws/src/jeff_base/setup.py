from setuptools import setup

package_name = 'jeff_base'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Jannes Stiefel',
    description='Arduino serial bridge, odometry and safety filter for Jeff',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'arduino_bridge = jeff_base.bridge_node:main',
            'safety = jeff_base.safety_node:main',
        ],
    },
)
