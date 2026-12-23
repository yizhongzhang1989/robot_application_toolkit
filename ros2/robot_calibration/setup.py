from setuptools import find_packages, setup

setup(
    name="robot_calibration",
    version="0.1.0",
    packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/robot_calibration"]),
        ("share/robot_calibration", ["package.xml"]),
    ],
    install_requires=["setuptools", "industry-cv>=0.4.0", "scipy>=1.10", "PyYAML>=6"],
    extras_require={
        "experiments": ["robot-application-toolkit[calibration]>=0.1.0", "industry-cv-ros>=0.3.0"]
    },
    entry_points={"console_scripts": ["robot-calibration = robot_calibration.cli:main"]},
    python_requires=">=3.10",
    zip_safe=False,
    maintainer="Robot Application Toolkit contributors",
    maintainer_email="yizhongzhang1989@users.noreply.github.com",
    description="Offline camera, hand-eye, work plane and tool calibration workflows",
    license="Apache-2.0",
)
