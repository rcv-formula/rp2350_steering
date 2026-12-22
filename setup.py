from setuptools import setup

package_name = 'rp2350_steering'

setup(
    name=package_name,
    version='0.1.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', [f'resource/{package_name}']),
        (f'share/{package_name}', ['package.xml']),
        (f'share/{package_name}/config', ['config/steering.yaml']),
        (f'share/{package_name}/launch', ['launch/steering.launch.py']),
    ],
    install_requires=['setuptools', 'pyserial'],
    maintainer='JaeSeo Shin',
    maintainer_email='tlswotj4636@naver.com',
    description='USB steering bridge from the DAMVI VESC servo topic to an RP2350-Zero.',
    license='Apache-2.0',
    entry_points={'console_scripts': ['steering_node = rp2350_steering.node:main']},
)
