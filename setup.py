from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'f1tenth_final_project_saopaulo'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'maps'), glob('maps/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Prantor Imtiar Rashid',
    maintainer_email='rashidimtiar73@gmail.com',
    description='F1Tenth Final Project - Reactive Follow-the-Gap Competition (Sao Paulo, Group 5)',
    license='MIT',
    entry_points={
        'console_scripts': [
            'static_ftg_node = f1tenth_final_project_saopaulo.static_ftg_node:main',
            'multi_agent_ftg_node = f1tenth_final_project_saopaulo.multi_agent_ftg_node:main',
        ],
    },
)
