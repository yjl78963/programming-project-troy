from setuptools import setup

package_name = 'pp_detection'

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
    description='YOLO pedestrian detection',
    license='AGPL-3.0',
    entry_points={'console_scripts': ['yolo_detector = pp_detection.yolo_detector:main']},
)
