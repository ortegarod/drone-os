from setuptools import setup

package_name = "traffic_bridge"

setup(
    name=package_name,
    version="0.1.0",
    py_modules=["traffic_bridge", "daa_geometry"],
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="DroneOS Maintainers",
    maintainer_email="maintainers@droneos.dev",
    description="Onboard ADS-B traffic bridge: cloud traffic feed -> PX4 ADSB_VEHICLE, onboard receiver -> ROS, DAA conflict flag.",
    license="MIT",
    tests_require=["pytest"],
    entry_points={"console_scripts": ["traffic_bridge = traffic_bridge:main"]},
)
