from glob import glob

from setuptools import find_packages, setup

setup(
    name="bitbots_macao_match",
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/bitbots_macao_match"]),
        ("share/bitbots_macao_match", ["package.xml", "README.md"]),
        ("share/bitbots_macao_match/launch", glob("launch/*.launch.py")),
        ("share/bitbots_macao_match/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    extras_require={"test": ["pytest"]},
    zip_safe=True,
    maintainer="ZJUDancer",
    maintainer_email="local@example.invalid",
    description="Shared-client Macau match state adaptation.",
    license="MIT",
    entry_points={"console_scripts": [
        "game_state_adapter = bitbots_macao_match.node:main",
        "check_domain = bitbots_macao_match.check_domain:main",
        "run_team = bitbots_macao_match.team:main",
        "run_local_match = bitbots_macao_match.local_match:main",
    ]},
)
