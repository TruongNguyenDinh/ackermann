from setuptools import setup

setup(
    name='saver',
    version='0.0.0',
    packages=['saver'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/saver']),
        ('share/saver', ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={'console_scripts': ['save_map = saver.save_map:main']},
)
