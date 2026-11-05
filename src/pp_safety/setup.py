from setuptools import setup

package_name = 'pp_safety'

setup(
    name=package_name, version='0.0.0', packages=[package_name],
    data_files=[('share/ament_index/resource_index/packages', ['resource/' + package_name]),
                ('share/' + package_name, ['package.xml'])],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='Project Troy', maintainer_email='maintainer@example.com',
    description='Health monitoring and safety components', license='TBD',
    entry_points={'console_scripts': ['health_monitor = pp_safety.health_node:main',
                     'aeb_baseline = pp_safety.aeb_node:main']},
)
