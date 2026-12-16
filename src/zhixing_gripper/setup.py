from setuptools import find_packages, setup

package_name = 'zhixing_gripper'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools', 'minimalmodbus', 'pyserial'],
    zip_safe=True,
    maintainer='ymzz',
    maintainer_email='ymzz@todo.todo',
    description='ROS 2 Modbus RTU driver for ChangingTek CTAG2F90-D grippers',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'gripper = gripper.dual_gripper_controller:main',
            'gripper_info = gripper.read_gripper_info:main',
        ],
    },
)
