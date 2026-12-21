from pathlib import Path
from setuptools import setup, find_packages, find_namespace_packages

setup(
    name='RobotRaconteurCompanion',
    version='0.5.0',
    description='Robot Raconteur Python Companion Library',
    long_description=(Path(__file__).parent / 'README.md').read_text(encoding='utf-8'),
    long_description_content_type='text/markdown',
    author='John Wason',
    author_email='wason@wasontech.com',
    url='https://github.com/robotraconteur/robotraconteur_companion_python',
    package_dir={'': 'src'},
    packages=find_namespace_packages(where='src'),
    include_package_data=True,
    zip_safe=False,
    package_data={'RobotRaconteurCompanion.StdRobDef': [
        '*.robdef'
    ]},
    install_requires=[
        'RobotRaconteur>=1.1.1',
        'numpy',
        'PyYAML',
        'setuptools',
        'importlib_resources',
        'general_robotics_toolbox>=0.7.1'
    ],
    tests_require=['pytest'],
    extras_require={
        'test': ['pytest', 'opencv-python-headless']
    }
)
