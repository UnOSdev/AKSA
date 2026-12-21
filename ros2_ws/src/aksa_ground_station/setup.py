import os

from setuptools import find_packages, setup

package_name = "aksa_ground_station"


def tile_files():
    """map_tiles/<z>/<x>/<y>.png and the credit file, installed to share/<package>/map_tiles/..."""
    out = []
    for folder, _, files in os.walk("map_tiles"):
        if files:
            out.append((os.path.join("share", package_name, folder), [os.path.join(folder, f) for f in files]))
    return out


setup(
    name=package_name,
    version="0.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ] + tile_files(),
    install_requires=["setuptools"],
    package_data={package_name: ["sites.json"]},
    zip_safe=True,
    maintainer="Ubeyda A.",
    maintainer_email="ubeyda.alnaccar@std.yildiz.edu.tr",
    description="AKSA operator ground station (PyQt5)",
    license="AGPL-3.0-only",
    extras_require={"test": ["pytest"]},
    entry_points={"console_scripts": ["ground_station = aksa_ground_station.app:main",
                                      "fetch_tiles = aksa_ground_station.fetch_tiles:main"]},
)
