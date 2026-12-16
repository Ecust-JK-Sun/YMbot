from setuptools import setup
from pathlib import Path

package_name = 'remote_operate_pkg'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[  
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch',
         [str(path) for path in Path('launch').glob('*.launch.py') if path.is_file()]),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Your Name',
    maintainer_email='your@email.com',
    description='Integrated remote operation package',
    license='Apache License 2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'neck_control = remote_operate_pkg.neck_control:main',
            'joint_control = remote_operate_pkg.joint_control:main',
            'hand_control = remote_operate_pkg.hand_control:main',
            'body_control = remote_operate_pkg.body_control:main',
        ],
    },
)
