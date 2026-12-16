from setuptools import setup

setup(
    name="snake_math",
    version="0.0.0",
    packages=["snake_math"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/snake_math"]),
        ("share/snake_math", ["package.xml"]),
    ],
    install_requires=["setuptools", "numpy"],
    maintainer="root",
    maintainer_email="root@todo.todo",
    description="Shared snake robot geometry and rotation utilities",
    license="TODO: License declaration",
)
