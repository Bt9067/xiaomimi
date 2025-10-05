from setuptools import setup

package_name = 'diffdrive_xiaomimi'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    py_modules=[],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools', 'flask', 'opencv-python', 'pyserial'],
    zip_safe=True,
    maintainer='Your Name',
    maintainer_email='you@example.com',
    description='DiffDrive robot teleop with ESP32 and webcam',
    license='BSD',
    entry_points={
        'console_scripts': [
            'teleop_node = diffdrive_xiaomimi.teleop_twist_keyboard:main',
            'diffdrive_node = diffdrive_xiaomimi.diffdrive_serial:main',
        ],
    },
)
