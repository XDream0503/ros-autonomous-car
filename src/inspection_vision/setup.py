from setuptools import setup

package_name = "inspection_vision"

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
    description="基于 OpenCV 的缺陷检测节点",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "vision_node = inspection_vision.vision_node:main",
        ],
    },
)
