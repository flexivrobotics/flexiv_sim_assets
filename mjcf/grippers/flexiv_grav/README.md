# Flexiv Grav (MJCF)

> [!IMPORTANT]
> Requires MuJoCo 3.11.0 or later.

MuJoCo model of the Flexiv Grav, based on the MJCF of [Flexiv Sim Assets v1.0.1](https://github.com/flexivrobotics/flexiv_sim_assets/tree/v1.0.1), where Flexiv releases it.

<p float="left">
  <img src="flexiv_grav.png" width="400">
</p>

`flexiv_grav.xml` is the gripper on its own, fixed to the world at its base, and `scene.xml` puts it on a floor, with lights. Its root body has its origin at its mount, so MuJoCo's `MjSpec` attaches it at the site of a robot's flange in one call.

Flexiv generates the model from its robot data. A joint that follows another, like one of a gripper's linkage, is held to it by an `<equality joint>` and has no actuator. The `home` keyframe is the pose it starts from.

## License

This model is released under an [Apache-2.0 License](LICENSE).
