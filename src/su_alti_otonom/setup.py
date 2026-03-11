from setuptools import setup
import os
from glob import glob

package_name = 'su_alti_otonom'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'worlds'),
            glob('worlds/*.world')),
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='teknofest',
    maintainer_email='teknofest@example.com',
    description='TEKNOFEST Sualtı Otonom Araç',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'goruntu_isleme   = su_alti_otonom.goruntu_isleme:main',
            'derinlik_kontrol = su_alti_otonom.derinlik_kontrol:main',
            'otonom_surus     = su_alti_otonom.otonom_surus:main',
            'gorev_kontrol    = su_alti_otonom.gorev_kontrol:main',
            'dalga_sim        = su_alti_otonom.dalga_sim:main',
        ],
    },
)
