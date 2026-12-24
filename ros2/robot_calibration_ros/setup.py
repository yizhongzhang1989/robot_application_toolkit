from glob import glob

from setuptools import find_packages, setup

setup(
    name="robot_calibration_ros",
    version="0.1.0",
    packages=find_packages(),
    package_data={
        "robot_calibration_ros.tcp_verification": ["*.html", "*.css", "*.js"],
        "robot_calibration_ros": ["profiles/*/*.js", "profiles/*/*.css", "profiles/*/*.html"],
        "robot_calibration_ros.tcp_calibration": ["web/*.html", "web/*.css", "web/*.js"],
    },
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/robot_calibration_ros"]),
        ("share/robot_calibration_ros", ["package.xml"]),
        ("share/robot_calibration_ros/launch", glob("launch/*.launch.py")),
    ],
    install_requires=[
        "setuptools",
        "robot-runtime-common>=0.1.0",
        "robot-calibration>=0.1.0",
        "industry-cv-ros>=0.3.0",
        "robot-application-toolkit[calibration]>=0.1.0",
    ],
    extras_require={"m1pro-verification": ["dobot-control>=0.1.0"]},
    python_requires=">=3.10",
    zip_safe=False,
    maintainer="Robot Application Toolkit contributors",
    maintainer_email="yizhongzhang1989@users.noreply.github.com",
    description="Robot teaching, synchronized acquisition and calibration consoles",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "tcp_verification_node = robot_calibration_ros.tcp_verification.node:main",
            "tcp_calibration_node = robot_calibration_ros.tcp_calibration.node:main",
            "plane_calibration_node = robot_calibration_ros.plane_calibration.node:main",
            "camera_calibration_node = robot_calibration_ros.calibration.node:main",
            "gaussian_reconstruction_node = robot_calibration_ros.reconstruction.node:main",
        ]
    },
)
