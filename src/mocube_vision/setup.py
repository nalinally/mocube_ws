from glob import glob

from setuptools import find_packages, setup

package_name = 'mocube_vision'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    package_data={package_name: ['face.png']},
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/scenes', glob('scenes/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='obamanarito',
    maintainer_email='obama1632@gmail.com',
    description='Measures how far mocube modules have moved from camera images',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'archive = mocube_vision.archive:main',
            'camera = mocube_vision.camera:main',
            'screen_recorder = mocube_vision.screen_recorder:main',
            'undistort = mocube_vision.undistort:main',
            'video_player = mocube_vision.video_player:main',
            'reestimate = mocube_vision.reestimate:main',
            'track_video = mocube_vision.track_video:main',
            'compare_bag = mocube_vision.compare_bag:main',
        ],
    },
)
