from setuptools import setup

package_name = 'robot_core'

setup(
    name=package_name,
    version='2.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools', 'pyserial'],
    zip_safe=True,
    maintainer='a-bratosin',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'esp32_bridge = robot_core.esp32_bridge:main',
        ],
    },
)
