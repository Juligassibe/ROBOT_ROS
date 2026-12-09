from setuptools import find_packages, setup

package_name = 'py_ihm'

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
    maintainer='kerhoas',
    maintainer_email='kerhoas@todo.todo',
    description='IHM PyQt5 du robot mobile (ROS2 Humble)',
    license='Projet pédagogique ENIB (S7)',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'ihm_ros2 = py_ihm.py_ihm:main',
        ],
    },
)
