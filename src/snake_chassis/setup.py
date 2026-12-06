from setuptools import find_packages, setup

package_name = 'snake_chassis'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='cameron',
    maintainer_email='enderman9523@gmail.com',
    description='Virtual chassis frame for the snake robot',
    license='TODO: License declaration',
    entry_points={
        'console_scripts': [
            'virt_chassis = snake_chassis.virt_chassis:main',
        ],
    },
)
