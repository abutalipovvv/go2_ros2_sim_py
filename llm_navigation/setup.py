from setuptools import setup
from glob import glob

package_name = 'llm_navigation'
setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Project maintainer',
    maintainer_email='maintainer@example.com',
    description='Unitree simulation startup and future waypoint navigation interface.',
    license='TODO',
    entry_points={'console_scripts': [
        'startup_check = llm_navigation.startup_check:main',
    ]},
)
