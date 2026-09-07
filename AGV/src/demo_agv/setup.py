import os
from glob import glob

from setuptools import find_packages, setup
package_name = 'demo_agv'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
        data_files=[
            (
                'share/ament_index/resource_index/packages',
                ['resource/' + package_name],
            ),
            (
                'share/' + package_name,
                ['package.xml'],
            ),
            (
                os.path.join('share', package_name, 'models'),
                glob('models/*.xml'),
            ),
        ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='x',
    maintainer_email='x@todo.todo',
    description='TODO: Package description',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'sim_node = demo_agv.sim_node:main',
            'keyboard_control = demo_agv.keyboard_control:main',
        ],
    },
)
