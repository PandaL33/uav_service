from setuptools import setup

package_name = 'robot_app_service'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/robot_app_service.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='robot_app',
    maintainer_email='dev@robot.app',
    description='RK3588 机载任务服务（建图/巡航/RTL/悬停/降落），对接遥控器 App',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'robot_app_service_node = robot_app_service.robot_app_service_node:main',
        ],
    },
)