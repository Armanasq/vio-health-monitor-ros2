from glob import glob
from setuptools import setup

setup(
    name='estimator_health',
    version='0.1.0',
    packages=['estimator_health'],
    data_files=[('share/ament_index/resource_index/packages', ['resource/estimator_health']),
                ('share/estimator_health', ['package.xml']),
                ('share/estimator_health/launch', glob('launch/*.py')),
                ('share/estimator_health/config', glob('config/*'))],
    install_requires=['setuptools'],
    entry_points={'console_scripts': [
        'estimator_health_monitor = estimator_health.monitor:main',
        'image_fault_injector = estimator_health.injector:main',
    ]},
)
