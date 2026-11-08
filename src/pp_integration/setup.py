from setuptools import setup

package_name = 'pp_integration'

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
    description='Integration runners with agreed context providers',
    license='TBD',
    entry_points={'console_scripts': [
        'fusion_tracker_ctx = pp_integration.fusion_ctx:main',
        'risk_evaluator_ctx = pp_integration.risk_ctx:main',
        'risk_evaluator_ctx_p0 = pp_integration.risk_ctx_p0:main',
        'integ_watch = pp_integration.integ_watch:main',
    ]},
)
