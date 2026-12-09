from glob import glob

from setuptools import find_packages, setup

package_name = 'seed_rh8d_policy'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Lennart',
    description='Runs Isaac Lab-trained RH8D policies on real or simulated arms and hands.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={'console_scripts': ['policy_runner = seed_rh8d_policy.policy_runner:main']},
)
