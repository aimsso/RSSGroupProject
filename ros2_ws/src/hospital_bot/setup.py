from setuptools import setup
from glob import glob
import os

package_name = 'hospital_bot'


def recursive_data_files(directory):
    data_files = []

    for root, _, files in os.walk(directory):
        if not files:
            continue

        sources = [
            os.path.join(root, filename)
            for filename in files
        ]

        destination = os.path.join(
            'share',
            package_name,
            root
        )

        data_files.append(
            (destination, sources)
        )

    return data_files

setup(
    name=package_name,
    version='0.0.0',

    packages=[package_name],

    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name]
        ),

        (
            'share/' + package_name,
            ['package.xml']
        ),

        (
            os.path.join(
                'share',
                package_name,
                'launch'
            ),
            glob('launch/*.launch.py')
        ),

        (
            os.path.join(
                'share',
                package_name,
                'maps'
            ),
            glob('maps/*')
        ),

        (
            os.path.join(
                'share',
                package_name,
                'config'
            ),
            glob('config/*')
        ),


        (
            os.path.join(
              'share',
              package_name,
              'worlds'
        ),
        glob('worlds/*')
),

        
    ] + recursive_data_files('models'),

    install_requires=['setuptools'],

    zip_safe=True,

    maintainer='B31YS',
    maintainer_email='student@example.com',

    description='B31YS Path Planning Assignment',

    license='Apache-2.0',

    entry_points={
        'console_scripts': [
            'path_follower = hospital_bot.path_follower:main',
            'prm_planner = hospital_bot.prm_planner:main',
        ],
    },
)