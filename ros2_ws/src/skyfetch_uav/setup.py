from setuptools import setup

setup(name="skyfetch_uav", version="0.1.0", packages=["skyfetch_uav"],
      data_files=[("share/ament_index/resource_index/packages", ["resource/skyfetch_uav"]),
                  ("share/skyfetch_uav", ["package.xml"])],
      install_requires=["setuptools"], zip_safe=True)
