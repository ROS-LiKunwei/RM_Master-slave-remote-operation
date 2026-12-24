from setuptools import setup

name = "rm_contact_force_control"
setup(
    name=name,
    version="0.1.0",
    packages=[name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + name]),
        ("share/" + name, ["package.xml", "README.md"]),
        ("share/" + name + "/config", ["config/contact_force.yaml"]),
        ("share/" + name + "/launch", [
            "launch/rml63_unloaded_contact.launch.py", "launch/rml63_link6_contact.launch.py",
            "launch/rml63_static_payload.launch.py",
        ]),
    ],
    install_requires=["setuptools"],
    entry_points={"console_scripts": ["contact_force_node = rm_contact_force_control.node:main"]},
)
