from setuptools import setup

package_name = 'pp_planning'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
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
