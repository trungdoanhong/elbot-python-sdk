from glob import glob
from setuptools import setup

setup(
    name='elbot_driver', version='0.1.0', packages=['elbot_driver'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/elbot_driver']),
        ('share/elbot_driver', ['package.xml']),
        ('share/elbot_driver/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools', 'elbot-robotics==0.2.0'],
    tests_require=['pytest'],
    maintainer='DeltaX Robotics', maintainer_email='support@elbot.vn',
    description='ROS 2 interface to the ELBOT Python SDK', license='Proprietary',
    entry_points={'console_scripts': [
        'driver = elbot_driver.node:main',
        'demo = elbot_driver.demo:main',
    ]},
)
