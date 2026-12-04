from setuptools import setup, find_packages

package_name = 'behav3d_py'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(include=[package_name, f'{package_name}.*']),
    install_requires=['setuptools'],
    extras_require={
        'targets': [
            'numpy>=1.26', 'scipy>=1.10', 'open3d==0.19.0',
            'potpourri3d>=1.4,<2', 'trimesh>=4',
            'python-fcl==0.7.0.11', 'pycollada==0.9.3',
        ],
    },
    zip_safe=True,
    maintainer='Özgüç Bertuğ Çapunaman',
    maintainer_email='ozca@iti.sdu.dk',
    description='Scalar-field utilities and print diagnostics for BEHAV3D',
    license='Apache-2.0',
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    entry_points={
        'console_scripts': [
            'modbus_test = behav3d_py.modbus_test:main',
            'print_test = behav3d_py.print_test:main',
        ],
    },
)
