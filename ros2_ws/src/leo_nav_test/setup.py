from glob import glob

from setuptools import find_packages, setup

package_name = 'leo_nav_test'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/behavior_trees', glob('behavior_trees/*.xml')),
        ('share/' + package_name + '/rviz', glob('rviz/*.rviz')),
        ('share/' + package_name + '/urdf', glob('urdf/*.xacro')),
        ('lib/' + package_name, glob('scripts/*')),   # so `ros2 run leo_nav_test <script>` works
        ('share/' + package_name + '/docs', glob('docs/*.md')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='student',
    maintainer_email='student@example.com',
    description='Leo Rover preliminary navigation tests (go-to-pose, SLAM, SLAM + Nav2)',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'scan_footprint_filter = leo_nav_test.scan_footprint_filter:main',
            'wheel_odom_tf = leo_nav_test.wheel_odom_tf:main',
            'nav_test_logger = leo_nav_test.nav_test_logger:main',
            'plot_results = leo_nav_test.plot_results:main',
            'estop_gate = leo_nav_test.estop_gate:main',
        ],
    },
)
