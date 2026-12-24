from setuptools import find_packages, setup

package_name = "adas_perception"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Parjanya Yaragani",
    maintainer_email="yaraganiparjanya@gmail.com",
    description="Real-time Camera + RADAR CIPV fusion and TTC estimator.",
    license="MIT",
    entry_points={
        "console_scripts": [
            "perception_node = adas_perception.perception_node:main",
        ],
    },
)
