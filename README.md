# MPO-700 swerve drive for Isaac Sim

This Isaac Sim extension converts a mobile base velocity command into four wheel
speeds and four steering angles. The OmniGraph node supports forward, lateral,
rotational and combined motion. It was used with the MPO-700 in Isaac Sim 6.1.0.

**Node type** `swerve_drive.SwerveDrivePy` · **Graph editor name** `OgnSwerveDrivePy` · **Extension version** `0.1.0`

The extension supplies the controller. Bring your own robot articulation and
Action Graph. You can supply velocity commands directly or connect a ROS 2
velocity source.

## Install and enable

For a fresh checkout on Linux, clone the repository into a directory named
`swerve_drive`. The folder directly inside the [Kit extension search path](https://docs.omniverse.nvidia.com/kit/docs/kit-manual/latest/guide/extensions_advanced.html)
should contain `config/extension.toml`.

```bash
mkdir -p "$HOME/isaac-exts"
git clone https://github.com/mmonem1996/Swerve-Drive-Isaac-Sim.git \
  "$HOME/isaac-exts/swerve_drive"
```

If you already cloned this fork under its GitHub name, you can instead run the
following from the repository root, provided the destination is unused.

```bash
mkdir -p "$HOME/isaac-exts"
ln -sT "$PWD" "$HOME/isaac-exts/swerve_drive"
```

Set `ISAAC_DIR` to your Isaac Sim installation directory and launch with the
parent directory on the extension search path.

```bash
export ISAAC_DIR="/path/to/isaac-sim"
"$ISAAC_DIR/isaac-sim.sh" --ext-folder "$HOME/isaac-exts" \
  --enable isaacsim.core.nodes --enable swerve_drive
```

To check registration, run this in Isaac Sim's Script Editor. The expected
node version is `1`.

```python
import omni.graph.core as og

print(og.GraphRegistry().get_node_type_version("swerve_drive.SwerveDrivePy"))
```

## Connect the Action Graph

1. Add **OgnSwerveDrivePy** and connect a simulation tick to `execIn`.
2. Supply `inputVelocity` as `[vx, vy, omega]` in the robot body frame.
   Linear velocities are in m/s and yaw rate is in rad/s.
3. Set `wheelRadius` to four positive radii in metres and `wheelPositions`
   to four XYZ vectors in metres. Keep the same module order on every array.
4. Connect `driveVelocityCommand` to the drive joints' velocity targets in
   rad/s and `steeringAngleCommand` to the steering joints' position targets
   in radians. Configure the articulation controllers to apply these targets
   in the same simulation step.

| Index | Module | Steering pivot (x, y) in m | Caster offset in m | Drive joint sign |
| --- | --- | --- | --- | --- |
| 0 | Back left | (−0.24, +0.18) | +0.045 | −1 |
| 1 | Back right | (−0.24, −0.18) | −0.045 | +1 |
| 2 | Front left | (+0.24, +0.18) | +0.045 | −1 |
| 3 | Front right | (+0.24, −0.18) | −0.045 | +1 |

The node already applies the drive joint signs shown above. Check your
articulation's joint axes before adding any further sign changes.

## Check the outputs

For a numerical check, use the following example geometry and the default
gains and speed limits. The 0.10 m wheel radius is illustrative.

```text
wheelRadius    = [0.10, 0.10, 0.10, 0.10]
wheelPositions = [[-0.24,  0.18, 0.0],
                  [-0.24, -0.18, 0.0],
                  [ 0.24,  0.18, 0.0],
                  [ 0.24, -0.18, 0.0]]
```

Starting with zero steering angles, send these commands in sequence.

| Motion | inputVelocity | driveVelocityCommand (rad/s) | steeringAngleCommand (rad) |
| --- | --- | --- | --- |
| Forward | `[0.5, 0, 0]` | `[-5, 5, -5, 5]` | `[0, 0, 0, 0]` |
| Reverse | `[-0.5, 0, 0]` | `[5, -5, 5, -5]` | `[0, 0, 0, 0]` |
| Left | `[0, 0.5, 0]` | `[-5, 5, -5, 5]` | All four at +π/2 |
| Stop | `[0, 0, 0]` | `[0, 0, 0, 0]` | All four stay at +π/2 |

## Controller behavior and limits

The [node implementation](swerve_drive/ogn/python/nodes/OgnSwerveDrivePy.py)
calls `forward_ver2()` for every command. The earlier `forward()` method on
`SwerveDriveController` remains in the file.

- **Fixed geometry.** The active method requires four modules and uses the
  pivot coordinates and caster offsets in the table. Supply matching arrays
  for initialization. Changing `wheelPositions`, `wheelBaseLength`,
  `wheelBaseWidth` or `upAxis` alone will not change the active geometry.
- **Steering.** The controller chooses the closest valid target within ±95°
  and can reverse wheel direction to reduce steering travel. It uses the
  previous commanded angle as an estimate of the current joint angle.
  `maxSteeringSpeed` and `optimizeSteeringAngles` have no effect in this method.
- **Stopping.** When linear speed is below 0.001 m/s and absolute yaw rate is
  below 0.005 rad/s, the controller commands zero drive speed and holds the
  last steering angles.
- **Tuning.** Set `linearGain`, `angularGain`, `maxLinearSpeed`,
  `maxAngularSpeed` and `maxWheelSpeed` before the first tick. The node caches
  these settings and the radii at initialization. Reinitialize the node after
  changing them.

See the [OmniGraph definition](swerve_drive/ogn/python/nodes/OgnSwerveDrivePy.ogn)
for port types and defaults and the [extension manifest](config/extension.toml)
for package settings.

## Origins and modifications

This fork packages [Shaurya Jain's original controller and node definition](https://github.com/ShauryaJain03/Swerve-Drive-Isaac-Sim/tree/1643a657d130a8be6dff221f20ecbfd2df49b4e3)
as an Isaac Sim extension. It renames the node, retains per-instance reset handling
and adapts the steering and drive outputs to the MPO-700. The [upstream Python
controller](https://github.com/ShauryaJain03/Swerve-Drive-Isaac-Sim/blob/1643a657d130a8be6dff221f20ecbfd2df49b4e3/OgnSwerveDriveController.py)
carries the following notice under the [Apache License, Version 2.0](https://www.apache.org/licenses/LICENSE-2.0.txt).

> Copyright (c) 2022-2025 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

The active inverse kinematics adapt Frank Shi's
[`SwerveController::compute()` from swerve-nav](https://github.com/FunanShi/swerve-nav/blob/7d8ac74290781eaa03b2976c36af6a913f8aba20/src/sim/swerve_controller.cpp).
The Python implementation uses rear modules first, smaller command thresholds
for Nav2 and the previous steering targets in place of measured angles.

<details>
<summary>MIT license for the adapted swerve-nav code</summary>

```text
MIT License

Copyright (c) 2026 Frank Shi

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
```

</details>
