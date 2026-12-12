from setuptools import setup

package_name = "geofence_loader"

setup(
    name=package_name,
    version="0.1.0",
    py_modules=["geofence_loader", "mavlink_hub", "home_publisher"],
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="DroneOS Maintainers",
    maintainer_email="maintainers@droneos.dev",
    description="Onboard PX4 MAVLink geofence loader, PX4 Home publisher and local MAVLink UDP multiplexer.",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "geofence_loader = geofence_loader:main",
            "mavlink_hub = mavlink_hub:main",
            "home_publisher = home_publisher:main",
        ],
    },
)
