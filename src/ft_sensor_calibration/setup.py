from setuptools import find_packages, setup

setup(
    name='ft_sensor_calibration',
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/ft_sensor_calibration']),
        ('share/ft_sensor_calibration', ['package.xml', 'README.md']),
        ('share/ft_sensor_calibration/config', ['config/collector.yaml']),
    ],
    install_requires=['setuptools', 'numpy', 'scipy', 'PyYAML'],
    zip_safe=True,
    maintainer='ymzz',
    maintainer_email='ymzz@example.com',
    description='Static wrench collection for gravity calibration.',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'collect_static_samples = ft_sensor_calibration.collect_static_samples:main',
        'demo_static_collection = ft_sensor_calibration.demo_static_collection:main',
        'fit_gravity_compensation = ft_sensor_calibration.fit_gravity_compensation:main',
        'gravity_compensator = ft_sensor_calibration.gravity_compensator:main',
        'wrench_software_zero = ft_sensor_calibration.wrench_software_zero:main',
    ]},
)
