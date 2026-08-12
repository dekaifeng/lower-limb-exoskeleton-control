from setuptools import find_packages, setup

package_name = "exo_control_ros"

setup(
    name=package_name,
    version="0.1.0",
    # ``exo_control`` is a relative source symlink to the repository's sole
    # core implementation, allowing ament --symlink-install without a copy.
    packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (f"share/{package_name}/launch", ["launch/simulation.launch.py"]),
        (f"share/{package_name}/config", ["config/default.yaml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Project maintainers",
    maintainer_email="maintainers@example.com",
    description="ROS 2 Humble nodes for a synthetic knee-assistance simulation",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "gait_reference_node = exo_control_ros.gait_reference_node:main",
            "controller_node = exo_control_ros.controller_node:main",
            "plant_simulator_node = exo_control_ros.plant_simulator_node:main",
            "data_logger_node = exo_control_ros.data_logger_node:main",
        ]
    },
)
