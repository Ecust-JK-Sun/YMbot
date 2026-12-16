from glob import glob
from setuptools import find_packages, setup


package_name = 'kl6e_force_sensor'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md', 'README_PIPELINE.md', 'README.STRAT.md']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/scripts', glob('scripts/*.sh')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ymzz',
    maintainer_email='ymzz@example.com',
    description='KL6E-C50 force sensor SDO data logger for an existing IgH master.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'kl6e_force_logger = kl6e_force_sensor.kl6e_force_logger:main',
            'kl6e_force_publisher = kl6e_force_sensor.kl6e_force_publisher:main',
            'kl6e_force_monitor = kl6e_force_sensor.kl6e_force_monitor:main',
            'force_pipeline = kl6e_force_sensor.force_pipeline:main',
        ],
    },
)
