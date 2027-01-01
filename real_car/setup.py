from glob import glob
from setuptools import setup

setup(
    name='real_car',
    version='0.1.0',
    packages=['real_car'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/real_car']),
        ('share/real_car', ['package.xml']),
        ('share/real_car/launch', glob('launch/*')),
        ('share/real_car/config', glob('config/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={'console_scripts': [
        'car_check = real_car.car_check:main',
        'measure = real_car.measure:main',
        'pure_pursuit = real_car.pure_pursuit:main',
        'autotune = real_car.autotune:main',
        'car_model = real_car.car_model:main',
        'fit_car = real_car.fit_car:main',
        'ftg_view = real_car.ftg_view:main',
        'faulty_controller = real_car.faulty_controller:main',
        'failure_test = real_car.failure_test:main',
        'health_monitor = real_car.health_monitor:main',
        'record = real_car.record:main',
        'report = real_car.report:main',
        'scenario = real_car.scenario:main',
        'race_test = real_car.race_test:main',
        'quick_race = real_car.quick_race:main',
        'speed = real_car.speed:main',
        'raceline = real_car.raceline:main',
        'plot_study = real_car.plot_study:main',
    ]},
)
