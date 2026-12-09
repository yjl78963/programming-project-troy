from setuptools import setup, Extension
from pathlib import Path
import hashlib

package_name = 'pp_planning'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    package_data={package_name: ['_lidar_projection.c']},
    ext_modules=[Extension('pp_planning._lidar_projection', ['pp_planning/_lidar_projection.c'],
        define_macros=[('TROY_LIDAR_SOURCE_SHA256', '"'+hashlib.sha256(Path('pp_planning/_lidar_projection.c').read_bytes()).hexdigest()+'"')],
        extra_compile_args=['-O3','-ffp-contract=off','-fno-fast-math'])],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Project Troy',
    maintainer_email='maintainer@example.com',
    description='Planning and supervisor components',
    license='TBD',
    entry_points={'console_scripts': ['supervisor = pp_planning.supervisor_node:main',
                     'zone_manager = pp_planning.zone_info_node:main',
                     'risk_evaluator = pp_planning.risk_node:main']},
)
