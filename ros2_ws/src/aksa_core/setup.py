from setuptools import find_packages, setup

package_name = "aksa_core"

setup(
    name=package_name,
    version="0.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Ubeyda A.",
    maintainer_email="ubeyda.alnaccar@std.yildiz.edu.tr",
    description="AKSA: Arama Kurtarma için Sabit Kanatlı Otonom Sistem",
    license="AGPL-3.0-only",
    extras_require={
        "test": [
            "pytest",
        ],
    },
    entry_points={
        "console_scripts": [
            "vehicle_telemetry = aksa_core.vehicle_telemetry_node:main",
            "offboard_controller = aksa_core.fixed_wing_offboard_controller:main",
            "coverage_planner = aksa_core.coverage_planner_node:main",
            "mission_manager = aksa_core.mission_manager_node:main",
            "mission_command = aksa_core.mission_command:main",
        ],
    },
)
