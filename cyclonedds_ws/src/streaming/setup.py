from setuptools import find_packages, setup

package_name = 'streaming'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/streaming.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='soyo',
    maintainer_email='soyo@todo.todo',
    description='Go2 前置相机实时预览：CompressedImage 话题 + 浏览器 MJPEG',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'streaming_node = streaming.streaming_node:main',
        ],
    },
)
