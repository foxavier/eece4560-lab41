from glob import glob

from setuptools import setup

package_name = 'lab41_ball'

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
    maintainer='Lab 4.1 group',
    maintainer_email='replace@example.com',
    description='Ball detecter and PID follower',
    license='UNLICENSED',
    entry_points={'console_scripts': [
        'ball_detector = lab41_ball.detector:main',
        'ball_follower = lab41_ball.follower:main',
    ]},
)
