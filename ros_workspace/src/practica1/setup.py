from pathlib import Path

from setuptools import find_packages, setup

package_name = 'practica1'
package_dir = Path(__file__).resolve().parent
ejemplos_dir = Path(__file__).resolve().parents[3] / 'ejemplos'
packages = find_packages(where=str(package_dir), exclude=['test'])
packages.append('ejemplos')

setup(
    name=package_name,
    version='0.0.0',
    packages=packages,
    package_dir={
        'practica1': str(package_dir / 'practica1'),
        'ejemplos': str(ejemplos_dir),
    },
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='laboratorio',
    maintainer_email='so.fernandez@opendeusto.es',
    description='TODO: Package description',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'nodoPractica1 = practica1.nodoPractica1:main',
            'nodoSuscriptor = practica1.nodoSuscriptor:main',
            'trayectoria = practica1.trayectoria:main',
            'volver_posicion_inicial = practica1.volver_posicion_inicial:main',
        ],
    },
)
