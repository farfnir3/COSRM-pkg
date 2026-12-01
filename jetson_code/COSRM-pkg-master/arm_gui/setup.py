from setuptools import setup
from glob import glob
setup(name="arm_gui", version="0.1.0", packages=["arm_gui"],
      data_files=[("share/ament_index/resource_index/packages", ["resource/arm_gui"]),
                  ("share/arm_gui", ["package.xml"]),
                  ("share/arm_gui/launch", glob("launch/*.launch.py"))],
      install_requires=["setuptools"], zip_safe=True,
      maintainer="HJT", maintainer_email="hjt@todo.todo", description="Configurable motor arm operator GUI", license="Apache-2.0",
      entry_points={"console_scripts": ["arm_gui = arm_gui.app:main"]})
