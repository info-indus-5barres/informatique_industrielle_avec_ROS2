from setuptools import find_packages, setup

package_name = "five_bars_drawing"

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
    maintainer="Thomas ROUX",
    maintainer_email="thomas.roux@insa-strasbourg.fr",
    description="Nœud de dessin du système 5 barres",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "drawing_node = five_bars_drawing.drawing_node:main",
        ],
    },
)
