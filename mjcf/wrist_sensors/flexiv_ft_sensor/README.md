# Flexiv FT Sensor (MJCF)

> [!IMPORTANT]
> Requires MuJoCo 3.11.0 or later.

MuJoCo model of the Flexiv FT Sensor, based on the MJCF of [Flexiv Sim Assets v1.0.1](https://github.com/flexivrobotics/flexiv_sim_assets/tree/v1.0.1), where Flexiv releases it.

`flexiv_ft_sensor.xml` is the wrist sensor on its own, fixed to the world at its base, and `scene.xml` puts it on a floor, with lights. Its root body has its origin at its mount, so MuJoCo's `MjSpec` attaches it at the site of a robot's flange in one call. It replaces the arm's flange body: remove the arm's `link7_removable_shell` body, which has that body's mass.

Flexiv generates the model from its robot data. It has a wrist force-torque sensor, `link7_ft_sensor_force` and `link7_ft_sensor_torque`, at the site `link7_ft_sensor`.

## License

This model is released under an [Apache-2.0 License](LICENSE).
