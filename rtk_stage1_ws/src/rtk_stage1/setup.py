from setuptools import setup

package_name = 'rtk_stage1'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='lite3',
    maintainer_email='lite3-dev@example.com',
    description='Lite3 RTK stage-1 georeferencing and auto initial pose (outdoor mapping only)',
    license='Proprietary',
    entry_points={
        'console_scripts': [
            'gnss_bridge = rtk_stage1.gnss_bridge_node:main',
            'rtk_pose_initializer = rtk_stage1.rtk_pose_initializer_node:main',
            'rtk_sync_recorder = rtk_stage1.sync_recorder_node:main',
            'rtk_self_test = rtk_stage1.self_test:main',
        ],
    },
)
