from setuptools import setup

setup(name="skyfetch_uav", version="0.1.0", packages=["skyfetch_uav"],
      data_files=[("share/ament_index/resource_index/packages", ["resource/skyfetch_uav"]),
                  ("share/skyfetch_uav", ["package.xml"])],
      install_requires=["setuptools"], zip_safe=True,
      entry_points={"console_scripts": ["ev_bridge = skyfetch_uav.ev_bridge:main",
                                        "mission_node = skyfetch_uav.mission_node:main",
                                        "people_gt = skyfetch_uav.people_gt:main",
                                        "film_cameraman = skyfetch_uav.film_nodes:cameraman",   # DEMO ONLY (demo_film)
                                        "film_recorder = skyfetch_uav.film_nodes:recorder"]})
