from glob import glob
from setuptools import setup

package_name = 'mpc_controller'

setup(
    name=package_name,
    version='2.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/data', glob('data/*.mat')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='a-bratosin',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'mpc_node = mpc_controller.mpc_node:main',
            'obstacle_node = mpc_controller.obstacle_node:main',
        ],
    },
)
