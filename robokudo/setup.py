from setuptools import setup, find_packages

package_name = 'robokudo'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(where='src'),
    package_dir={'': 'src'},
    data_files=[
        ('share/' + package_name, ['package.xml']),
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['resource/logging/logging_levels.yaml']),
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
            'main = scripts.main:main',
            'rk_create_package = scripts.rk_create_package:main',
            'query_test_client = scripts.query_test_client:main',
        ],
    },
)
