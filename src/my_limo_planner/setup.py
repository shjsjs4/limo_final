from setuptools import find_packages, setup

package_name = 'my_limo_planner'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch',
            ['launch/slam_real.launch.py', 'launch/bringup_real.launch.py',
             'launch/localization_real.launch.py', 'launch/drive.launch.py']),
        ('share/' + package_name + '/rviz', ['rviz/exam.rviz']),
        ('share/' + package_name + '/config',
            ['config/slam_real.yaml', 'config/ekf_real.yaml', 'config/amcl_real.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='root',
    maintainer_email='root@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
		'global_planner = my_limo_planner.global_planner:main',
                'local_planner = my_limo_planner.local_planner:main',
                'pure_pursuit = my_limo_planner.pure_pursuit:main',
                'pure_pursuit_global = my_limo_planner.pure_pursuit_global:main',
                'global_path_publisher = my_limo_planner.global_path_publisher:main',
                'obstacle_dwa = my_limo_planner.obstacle_dwa:main',
                'scan_fixer = my_limo_planner.scan_fixer:main',
        ],
    },
)
