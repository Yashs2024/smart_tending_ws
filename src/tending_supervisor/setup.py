from setuptools import find_packages, setup

setup(
    name='tending_supervisor',
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/tending_supervisor']),
        ('share/tending_supervisor', ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Yash Surve',
    maintainer_email='yashsurve@example.com',
    description='Smart Machine-Tending Supervisor',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'supervisor_node = tending_supervisor.supervisor_node:main',
        ],
    },
)
