# Flexiv Enlight L (MJCF)

> [!IMPORTANT]
> Requires MuJoCo 3.11.0 or later.

MuJoCo model of the Flexiv Enlight L, based on the MJCF of [Flexiv Sim Assets v1.0.1](https://github.com/flexivrobotics/flexiv_sim_assets/tree/v1.0.1), where Flexiv releases it.

<p float="left">
  <img src="flexiv_enlight_l.png" width="400">
</p>

`flexiv_enlight_l.xml` is the robot, fixed to the world at its base, and `scene.xml` puts it on a floor, with lights. A tool attaches at the site `attachment_site`.

Flexiv generates the model from its robot data: the joint limits, masses and inertias, and for each joint a position actuator of the same name with the real joint's position-control gains and torque limit, and its motor's reflected inertia as armature. The joints are in the order of the robot's controller, and the `home` keyframe is the pose it starts from. The robot does not collide with itself.

## License

This model is released under an [Apache-2.0 License](LICENSE).
