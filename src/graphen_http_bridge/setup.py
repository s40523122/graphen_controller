from glob import glob
import os

from setuptools import setup

package_name = 'graphen_http_bridge'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'web'), glob('web/*.html')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='jin',
    maintainer_email='riverji@graphen.ai',
    description='HTTP API that forwards motion requests (index) to the behavior tree.',
    license='TODO: License declaration',
    entry_points={
        'console_scripts': [
            'http_bridge = graphen_http_bridge.http_bridge:main',
        ],
    },
)
