from setuptools import setup, find_packages
import os

package_name = 'robokudo'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(where='src'),
    package_dir={'': 'src'},
    data_files=[
        ('share/' + package_name, ['package.xml']),
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name + '/scripts', ['scripts/logging_levels.yaml']),  # ✅ Correct path
    ],
    install_requires=[
        'setuptools',
        'PyYAML',
        'numpy',
        'transformers',
        'rclpy',
    ],
    zip_safe=True,
    maintainer='Your Name',
    maintainer_email='your.email@example.com',
    description='Robokudo ROS2 package',
    license='Apache License 2.0',
    extras_require={
        'test': ['pytest'],
    },
    entry_points={
        'console_scripts': [
            'main = robokudo.scripts.main:main',
        ],
    },
)

