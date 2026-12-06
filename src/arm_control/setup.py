from setuptools import setup
setup(name='arm_control', version='1.0.0', packages=['arm_control'],
      data_files=[('share/ament_index/resource_index/packages', ['resource/arm_control']),
                  ('share/arm_control', ['package.xml'])],
      install_requires=['setuptools'], zip_safe=True,
      maintainer='Project Maintainer', maintainer_email='maintainer@example.com',
      description='Robotic arm assignment', license='MIT',
      entry_points={'console_scripts': ['trajectory_publisher = arm_control.publisher:main', 'sliders = arm_control.sliders:main', 'sim_adapter = arm_control.sim_adapter:main', 'pick_and_place_server = arm_control.pick_and_place_server:main', 'sim_state = arm_control.sim_state:main', 'gripper_adapter = arm_control.gripper_adapter:main', 'scene_markers = arm_control.scene_markers:main']})
