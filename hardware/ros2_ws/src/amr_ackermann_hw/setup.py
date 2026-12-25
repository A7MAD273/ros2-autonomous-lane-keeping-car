from glob import glob

from setuptools import setup

PKG = 'amr_ackermann_hw'

setup(
    name=PKG,
    version='1.0.0',
    packages=[PKG],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + PKG]),
        ('share/' + PKG, ['package.xml']),
        ('share/' + PKG + '/launch', glob('launch/*.py')),
        ('share/' + PKG + '/config', glob('config/*.yaml')),
        ('share/' + PKG + '/web', glob('web/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='MCT443s team',
    description='Real car of the MCT443s AMR (ESP32 bridge, camera, web GUI)',
    license='MIT',
    entry_points={
        'console_scripts': [
            'esp32_bridge = amr_ackermann_hw.esp32_bridge:main',
            'web_gui = amr_ackermann_hw.web_gui:main',
            'calibrate_camera = amr_ackermann_hw.calibrate_camera:main',
        ],
    },
)
