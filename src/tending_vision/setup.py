from setuptools import find_packages, setup

setup(
    name='tending_vision',
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/tending_vision']),
        ('share/tending_vision', ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Yash Surve',
    maintainer_email='yashsurve@example.com',
    description='Dual-camera vision node',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'dual_vision_node = tending_vision.dual_vision_node:main',
        ],
    },
)
