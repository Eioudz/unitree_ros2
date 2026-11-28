from setuptools import find_packages, setup

package_name = 'camera'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='soyo',
    maintainer_email='soyo@todo.todo',
    description='Go2 front camera over DDS video service (api_id=1001)',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'camera_node = camera.camera_node:main',
        ],
    },
)
