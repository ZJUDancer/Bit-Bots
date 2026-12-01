import glob

from setuptools import find_packages, setup

package_name = "bitbots_macao_vision"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "README.md", "README.piplus-integration.md"]),
        ("share/" + package_name + "/config", glob.glob("config/*.yaml")),
        ("share/" + package_name + "/launch", glob.glob("launch/*.launch")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="ZJUDancer",
    maintainer_email="local@example.invalid",
    description="Client-side Macau symbolic vision adapter for Bit-Bots.",
    license="MIT",
    tests_require=["pytest"],
    entry_points={"console_scripts": ["vision_adapter = bitbots_macao_vision.node:main"]},
)
