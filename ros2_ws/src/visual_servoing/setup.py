from setuptools import find_packages, setup

package_name = 'visual_servoing'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/ibvs_params.yaml']),
        ('share/' + package_name + '/examples', ['examples/sim_test.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='developer',
    maintainer_email='developer@todo.todo',
    description='Image-based visual servoing for a planar two-link arm',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'ibvs_node = visual_servoing.ibvs_node:main',
        ],
    },
)
