from glob import glob

from setuptools import find_packages, setup

package_name = 'isocare_app'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/static', glob('static/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='isocare',
    maintainer_email='isocare@example.com',
    description='IsoCare nurse app: web page, approvals, alerts and the visit log.',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'app_bridge = isocare_app.app_bridge:main',
        ],
    },
)
