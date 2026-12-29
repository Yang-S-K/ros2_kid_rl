from glob import glob

from setuptools import find_packages, setup

package_name = 'rl_control'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=False,
    maintainer='iclab',
    maintainer_email='iclab@todo.todo',
    description='RL walking policies: state machine, command layer, safety and policy loader',
    license='TODO: License declaration',
    entry_points={'console_scripts': [
        'policy_node = rl_control.policy_node:main',
        'joy_node = rl_control.joy_node:main',
        'check_policy = rl_control.tools.check_policy:main',
    ]},
)
