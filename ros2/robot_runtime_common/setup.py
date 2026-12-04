from glob import glob

from setuptools import find_packages, setup

setup(
    name="robot_runtime_common",
    version="0.1.0",
    packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/robot_runtime_common"]),
        ("share/robot_runtime_common", ["package.xml", "README.md"]),
        ("share/robot_runtime_common/launch", glob("launch/*.launch.py")),
        ("share/robot_runtime_common/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools", "PyYAML>=6"],
    python_requires=">=3.10",
    zip_safe=False,
    maintainer="Robot Application Toolkit contributors",
    maintainer_email="yizhongzhang1989@users.noreply.github.com",
    description="Reusable node configuration and local state infrastructure",
    license="Apache-2.0",
    entry_points={"console_scripts": ["robot-config = robot_runtime_common.cli:main"]},
)
