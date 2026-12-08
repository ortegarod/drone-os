from setuptools import setup

package_name = "flight_spooler"

setup(
    name=package_name,
    version="0.1.0",
    py_modules=["flight_spooler", "px4_companion_probe"],
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="DroneOS Maintainers",
    maintainer_email="maintainers@droneos.dev",
    description="Onboard arm-to-disarm flight telemetry spooler and PX4 ULog SHA-256 resolver.",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "flight_spooler = flight_spooler:main",
        ],
    },
)
