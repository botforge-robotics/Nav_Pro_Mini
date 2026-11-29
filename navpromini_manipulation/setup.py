from setuptools import setup
import os
from glob import glob

package_name = 'navpromini_manipulation'

setup(
    name=package_name,
    version='2.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('lib', package_name), [
            'scripts/object_manipulation_node',
            'scripts/manipulation_client',
            'scripts/mission',
        ]),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='author',
    maintainer_email='todo@todo.com',
    description='Object manipulation controller and pick-and-place pipeline for NavProMini mobile manipulator',
    license='Apache-2.0',
    tests_require=['pytest'],
)
