from setuptools import setup

package_name = 'labirinto'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='jm',
    maintainer_email='seu-email@exemplo.com',
    description='Navegacao e mapeamento do labirinto do Culling Games',
    license='MIT',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'parte1 = labirinto.parte1_navegacao:main',
            'parte2 = labirinto.parte2_mapeamento:main',
        ],
    },
)
