import os

from setuptools import find_packages, setup

package_name = "bench_viz"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["tests"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch",
         ["launch/bench_viz.launch.py", "launch/bench_all.launch.py"]),
        (os.path.join("lib", package_name), ["scripts/bench_viz_gui"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="bench_viz",
    maintainer_email="bench@example.com",
    description="Local PySide6 BEV bench visualization with ground-truth comparison.",
    license="TODO",
    tests_require=[],
    entry_points={
        "console_scripts": [
            "bench_viz_gui = bench_viz.main:main",
        ],
    },
)
