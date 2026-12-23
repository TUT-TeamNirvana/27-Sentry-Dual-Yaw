from setuptools import find_packages, setup
setup(name='rm_vision_manager', version='0.1.0', packages=find_packages(),
      data_files=[('share/ament_index/resource_index/packages', ['resource/rm_vision_manager']),
                  ('share/rm_vision_manager', ['package.xml'])],
      install_requires=['setuptools'], zip_safe=True,
      maintainer='rm_vision maintainers', maintainer_email='maintainer@example.com',
      description='Search, handoff, and unified serial control', license='MIT',
      entry_points={'console_scripts': [
          'manager = rm_vision_manager.node:main',
          'serial_v2 = rm_vision_manager.serial_node:main',
          'simulate = rm_vision_manager.simulation:main']})
