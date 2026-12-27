from setuptools import find_packages, setup

package_name = "five_bars_robot"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    extras_require={"test": ["pytest"]},
    zip_safe=True,
    maintainer="Samuel PERROT",
    maintainer_email="128137141+SamPrrt@users.noreply.github.com",
    description="Pilotage des servomoteurs AX-12A du système 5 barres réel",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "ax12_node = five_bars_robot.ax12_node:main",
        ],
    },
)
