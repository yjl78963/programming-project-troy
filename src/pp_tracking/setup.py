from setuptools import find_packages, setup
setup(name='pp_tracking', version='0.0.0', packages=find_packages(exclude=['test']),
    data_files=[('share/ament_index/resource_index/packages', ['resource/pp_tracking']),
                ('share/pp_tracking', ['package.xml'])], install_requires=['setuptools'],
    zip_safe=True, maintainer='Project Troy', maintainer_email='maintainer@example.com',
    description='Sensor fusion and tracking', license='TBD',
    entry_points={'console_scripts': ['fusion_tracker = pp_tracking.fusion_node:main']})
