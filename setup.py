from setuptools import setup

setup(
    name="course26",
    version="1.0.0",
    packages=["course26"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/course26"]),
        ("share/course26", ["package.xml"]),
    ],
    install_requires=["setuptools", "numpy", "scipy", "matplotlib"],
    entry_points={"console_scripts": ["mission=course26.flight:main"]},
    maintainer="Kseniia Shtohryn",
    description="R12 simulation coursework",
)
