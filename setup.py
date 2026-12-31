from glob import glob
from setuptools import setup

pkg = 'amr_bringup'
setup(
    name=pkg,
    version='0.1.0',
    packages=[pkg],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + pkg]),
        ('share/' + pkg, ['package.xml']),
        ('share/' + pkg + '/launch', glob('launch/*.py')),
        ('share/' + pkg + '/config', glob('config/*.yaml')),
        ('share/' + pkg + '/urdf', glob('urdf/*')),
        ('share/' + pkg + '/rviz', glob('rviz/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={'console_scripts': [
        'odom_tf = amr_bringup.odom_tf:main',
        'shelf_navigator = amr_bringup.shelf_navigator:main',
    ]},
)
