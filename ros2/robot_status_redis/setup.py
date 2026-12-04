from glob import glob

from setuptools import find_packages, setup

setup(
    name="robot_status_redis",
    version="0.1.0",
    packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/robot_status_redis"]),
        ("share/robot_status_redis", ["package.xml", "README.md"]),
        ("share/robot_status_redis/launch", glob("launch/*.launch.py")),
        ("share/robot_status_redis/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools", "redis>=4.5,<6", "robot-runtime-common>=0.1.0"],
    python_requires=">=3.10",
    zip_safe=False,
    maintainer="Robot Application Toolkit contributors",
    maintainer_email="yizhongzhang1989@users.noreply.github.com",
    description="Reusable node configuration and local state infrastructure",
    license="Apache-2.0",
    entry_points={"console_scripts": ["robot_status_redis = robot_status_redis.node:main"]},
)
