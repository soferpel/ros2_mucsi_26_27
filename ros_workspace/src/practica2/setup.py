import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'practica2'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('practica2/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Sofia Fernandez',
    maintainer_email='so.fernandez@opendeusto.es',
    description='Ingesta, calibracion y procesado de imagenes con usb_cam y OpenCV',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'nodo_ingesta = practica2.nodo_ingesta:main',
            'nodo_correccion_distorsion = practica2.nodo_correccion_distorsion:main',
        ],
    },
)