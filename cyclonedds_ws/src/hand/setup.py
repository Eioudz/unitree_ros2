from setuptools import find_packages, setup

package_name = 'hand'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/hand.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='soyo',
    maintainer_email='soyo@todo.todo',
    description='MediaPipe 手势识别控制 Go2：伸一根手指坐下、张手起立',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'hand_node = hand.hand_node:main',
        ],
    },
)
