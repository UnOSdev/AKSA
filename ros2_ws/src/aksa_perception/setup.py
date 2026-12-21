from glob import glob

from setuptools import find_packages, setup

package_name = 'aksa_perception'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/models', glob('models/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ubeyda',
    maintainer_email='ubeyda.alnaccar@std.yildiz.edu.tr',
    description='Finds people and animals in the thermal and RGB cameras of the AKSA UAV',
    license="AGPL-3.0-only",
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'perception_node = aksa_perception.perception_node:main',
        ],
    },
)
