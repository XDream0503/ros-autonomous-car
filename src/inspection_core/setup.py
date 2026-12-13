from setuptools import setup

package_name = "inspection_core"

setup(
    name=package_name,
    version="1.0.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Hezhan Ling",
    maintainer_email="hezhanling0503@gmail.com",
    description="巡检任务状态机、速度安全层与底盘桥",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "mission_node = inspection_core.mission_node:main",
            "guard_node = inspection_core.guard_node:main",
            "base_node = inspection_core.base_node:main",
        ],
    },
)
