from setuptools import find_packages, setup


package_name = "moveto_nav"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="ymzz",
    maintainer_email="ymzz@localhost",
    description="Python interface for the PNC ROS 2 base navigation stack.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "moveto = moveto_nav.moveto:main",
        ],
    },
)
