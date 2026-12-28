from glob import glob

from setuptools import find_packages, setup

package_name = 'mocube_sim'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/rviz', glob('rviz/*.rviz')),
        ('share/' + package_name + '/plotjuggler', glob('plotjuggler/*.xml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='obamanarito',
    maintainer_email='obama1632@gmail.com',
    description='Simulator of mocube modules that replaces device_manager and the real modules',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'module_sim = mocube_sim.module_sim:main',
            'estimate_viz = mocube_sim.estimate_viz:main',
            'bag_recorder = mocube_sim.bag_recorder:main',
            'plotjuggler_live = mocube_sim.plotjuggler_live:main',
            'rviz_window = mocube_sim.rviz_window:main',
            'log_overlay = mocube_sim.log_overlay:main',
            'sim_offline = mocube_sim.offline_run:main',
        ],
    },
)
