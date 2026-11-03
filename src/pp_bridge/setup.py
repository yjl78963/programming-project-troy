from setuptools import setup

package_name = 'pp_bridge'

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
    maintainer='Kim Jaewon',
    maintainer_email='kkjjww62@gmail.com',
    description='CARLA 0.9.15 bridge: sensors, ego state, LocalPlanner control, scenarios',
    license='TBD',
    entry_points={
        'console_scripts': [
            'carla_bridge = pp_bridge.bridge_node:main',
            'stub_supervisor = pp_bridge.stub_supervisor:main',
        ],
    },
)
