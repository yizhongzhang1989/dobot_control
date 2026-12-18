from glob import glob

from setuptools import Extension, setup

try:
    from pybind11 import get_include
except ImportError:
    # colcon runs setup.py directly with Ubuntu's pybind11-dev headers.
    include_dirs = []
else:
    include_dirs = [get_include()]

mesh_dir = "dobot_control/assets/model/meshes"
mesh_files = sorted(glob(f"{mesh_dir}/*.STL") + glob(f"{mesh_dir}/*.txt"))

setup(
    name="dobot_control",
    version="0.2.0",
    description="Dobot M1 Pro four-axis controller and diagnostics",
    maintainer="dobot_control contributors",
    maintainer_email="yizhongzhang1989@users.noreply.github.com",
    license="Proprietary",
    packages=["dobot_control"],
    ext_modules=[
        Extension(
            "dobot_control._native",
            include_dirs=include_dirs,
            sources=["dobot_control/native/module.cpp"],
            depends=[
                f"dobot_control/native/{name}.hpp" for name in ("feedback", "receiver", "speeds")
            ],
            language="c++",
            extra_compile_args=["-std=c++17", "-O2", "-fvisibility=hidden", "-pthread"],
            extra_link_args=["-pthread"],
        )
    ],
    package_data={
        "dobot_control": [
            "dashboard.html",
            "web_assets/*.js",
            "web_assets/*.css",
            "web_assets/*.txt",
            "assets/model/*.urdf",
            "assets/model/meshes/*.STL",
            "assets/model/meshes/*.txt",
        ]
    },
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/dobot_control"]),
        ("share/dobot_control", ["package.xml", "README.md"]),
        ("share/dobot_control/meshes", mesh_files),
        ("share/dobot_control/urdf", ["dobot_control/assets/model/m1pro.urdf"]),
        ("share/dobot_control/config", ["config/controllers.yaml", "config/ros2_controllers.yaml"]),
        ("share/dobot_control/launch", ["launch/control.launch.py", "launch/dashboard.launch.py"]),
    ],
    install_requires=[
        "setuptools",
        "robot-application-toolkit>=0.1.0",
        "aiohttp>=3.8,<4",
        "numpy>=1.21",
        "scipy>=1.8",
        "PyYAML>=5.3",
    ],
    extras_require={"dev": ["pytest"], "browser": ["playwright>=1.45,<2"]},
    python_requires=">=3.10",
    entry_points={
        "console_scripts": [
            "robot_interface = dobot_control.entrypoints:runtime",
            "dobot_check = dobot_control.cli:main",
            "dobot_trial = dobot_control.entrypoints:trial",
            "dobot_dashboard = dobot_control.entrypoints:dashboard",
        ]
    },
)
