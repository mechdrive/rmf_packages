from setuptools import setup, find_packages

package_name = 'pallet_marker'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='vinay',
    maintainer_email='vinay@todo.todo',
    description='Multi pallet visualization',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'tf_simulator = pallet_marker.tf_simulator:main',
            'test_dispenser_subscription = pallet_marker.test_dispenser_subscription:main',
            'multi_pallet_marker_node_rgv = pallet_marker.multi_pallet_marker_node_rgv:main',
        ],
    },
)

