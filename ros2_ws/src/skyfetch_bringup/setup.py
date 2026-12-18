from glob import glob

from setuptools import setup

setup(name="skyfetch_bringup", version="0.1.0", packages=[],
      data_files=[("share/ament_index/resource_index/packages", ["resource/skyfetch_bringup"]),
                  ("share/skyfetch_bringup", ["package.xml"]),
                  ("share/skyfetch_bringup/launch", glob("launch/*.py")),
                  ("share/skyfetch_bringup/config", glob("config/*.yaml"))],
      install_requires=["setuptools"], zip_safe=True)
