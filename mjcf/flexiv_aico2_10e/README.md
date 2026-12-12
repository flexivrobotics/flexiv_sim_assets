# Flexiv AICO2-10E (MJCF)

> [!IMPORTANT]
> Requires MuJoCo 3.11.0 or later.

MuJoCo model of the Flexiv AICO2-10E, based on the MJCF of [Flexiv Sim Assets v1.0.1](https://github.com/flexivrobotics/flexiv_sim_assets/tree/v1.0.1), where Flexiv releases it.

<p float="left">
  <img src="flexiv_aico2_10e.png" width="400">
</p>

`flexiv_aico2_10e.xml` is the robot, fixed to the world at its base, and `scene.xml` puts it on a floor, with lights. A tool attaches at the sites `left_arm_attachment_site` and `right_arm_attachment_site`. To attach a wrist force-torque sensor, the Flexiv FT Sensor, in place of an arm's flange body, remove the body `left_arm_link7_removable_shell` or `right_arm_link7_removable_shell`, which has that body's mass.

Flexiv generates the model from its robot data: the joint limits, masses and inertias, and for each joint a position actuator of the same name with the real joint's position-control gains and torque limit, and its motor's reflected inertia as armature. The joints are in the order of the robot's controller, and the `home` keyframe is the pose it starts from. The robot does not collide with itself.

## License

This model is released under an [Apache-2.0 License](LICENSE).
