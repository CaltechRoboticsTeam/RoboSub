from glob import glob
<<<<<<< HEAD
import os
=======
>>>>>>> origin/main
from pathlib import Path

from setuptools import setup

package_name = "robosub_sim"

bb_data_files = []
asset_directories = sorted(
    {
        path.parent
        for path in Path("worlds/bb_worlds").rglob("*")
        if path.is_file()
    }
)
for directory in asset_directories:
    bb_data_files.append(
        (
            str(Path("share") / package_name / directory),
            [
                str(path)
                for path in sorted(directory.iterdir())
                if path.is_file()
            ],
        )
    )

def package_files(directory, dest_dir):
    paths = []
    if os.path.exists(directory):
        for path, directories, filenames in os.walk(directory):
            for filename in filenames:
                file_path = os.path.join(path, filename)
                rel_path = os.path.relpath(file_path, directory)
                target_dir = os.path.join(dest_dir, os.path.dirname(rel_path))
                paths.append((target_dir, [file_path]))
    
    d = {}
    for dest, files in paths:
        d.setdefault(dest, []).extend(files)
    return list(d.items())

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
<<<<<<< HEAD
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/worlds', glob('worlds/*.sdf')),
        ('share/' + package_name + '/config', glob('config/*.yaml') + glob('config/*.json')),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        *package_files('models', 'share/' + package_name + '/models'),
        *package_files('meshes', 'share/' + package_name + '/meshes'),
        *package_files('media', 'share/' + package_name + '/media'),
    ],
    install_requires=['setuptools', 'numpy'],
=======
        (
            "share/ament_index/resource_index/packages",
            ["resource/" + package_name],
        ),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/worlds", glob("worlds/*.sdf")),
        ("share/" + package_name + "/meshes", glob("meshes/*.stl")),
        (
            "share/" + package_name + "/config",
            glob("config/*.yaml") + glob("config/*.json"),
        ),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
        *bb_data_files,
    ],
    install_requires=["setuptools", "numpy"],
>>>>>>> origin/main
    zip_safe=True,
    maintainer="Caltech Robotics Team",
    maintainer_email="crt@caltech.edu",
    description="Minimal RoboSub AUV simulation.",
    license="MIT",
    entry_points={
        "console_scripts": [
            "depth_sensor = robosub_sim.depth_sensor:main",
            "dvl_sensor = robosub_sim.dvl_sensor:main",
            "dashboard = robosub_sim.dashboard:main",
            "motion_test = robosub_sim.motion_test:main",
        ],
    },
)