from setuptools import setup, find_packages

package_name = 'robokudo'


setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(where='src'),
    #package_dir={'': 'src'},
    scripts=['scripts/main.py'],
    
    data_files=[
        ('share/' + package_name, ['package.xml']),
        ('share/ament_index/resource_index/packages', ['resource/' + package_name])
        #('scripts', ['scripts/logging_levels.yaml']),
    ],
 
    install_requires=['setuptools'],
    
    zip_safe=True,
    maintainer='Your Name',
    maintainer_email='your.email@example.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    
    entry_points={
        'console_scripts': [
            'main = main:main',
        ],
    },
)

