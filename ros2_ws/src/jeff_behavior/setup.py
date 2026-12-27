from setuptools import setup

package_name = 'jeff_behavior'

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
    description='Command parser and behaviors (drive, turn, scan, explore, go to, follow) for Jeff',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'behavior = jeff_behavior.behavior_node:main',
            'command_parser = jeff_behavior.parser_node:main',
            'text_input = jeff_behavior.text_input:main',
        ],
    },
)
