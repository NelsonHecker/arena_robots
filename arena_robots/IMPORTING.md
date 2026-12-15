# Importing a robot

How an agent turns a public robot description into an Arena robot with the `robots_*` MCP
tools. `robots_guide(kind)` serves this file: the runbook and the section of the kind. What
each file holds and where each value is authored stays in [README.md](robots/README.md),
`robots_guide(kind, contract=true)` adds it.

## Runbook

1. Find the description. Prefer the vendor's own repo, then a maintained description package.
   The repo needs a license that allows redistribution.
2. `robots_fetch(name, source, path, kind)`. Without `path` it lists the URDF and xacro files
   of the source. It copies the description to `urdf/upstream/` and the meshes to `meshes/`,
   rewrites every reference, and writes the attribution. Bring every upstream file in this
   way, never by hand.
3. Read the result. `unresolved` names references the source does not hold, `external` the
   packages that come from this workspace. `robots_files(name, path)` reads a file.
4. Write the definition with `robots_write`: `urdf/<name>.urdf.xacro`,
   `urdf/base_hw/<name>.ros2_control.urdf`, `model_params.yaml`, `control.yaml`, `caps.yaml`,
   `assembly.yaml`. Copy the shape from the robots named in `examples`.
5. `system_build(packages=["arena_robots"])`. The tools read the installed package, so every
   new file needs a build, a change to a file that is installed does not.
6. `robots_check(name)` until it has no errors. Each `import.*` finding carries its `fix`.
7. `robots_definition(name)`: compare the derived footprint, radius, mass and wheel geometry
   with the data sheet. A vendor value that is wrong is corrected in `urdf_patches.yaml`.
8. `robots_preflight([name], all_sims=true)`: the robot stands and drives in every installed
   simulator. Fix `wedged` and `weak` and run it again. A fault of one simulator is reported to
   the user, never hidden in the robot's values.
9. `robots_unroll(name)` prepares the landing and returns the commands. The commands marked
   `outward` push or create a repo: hand them to the user.

### The wrapper `urdf/<name>.urdf.xacro`

The fetched file stays as it came. The wrapper declares the arguments every Arena robot takes,
includes the fetched file and adds what Arena needs:

```xml
<?xml version="1.0"?>
<robot name="NAME" xmlns:xacro="http://www.ros.org/wiki/xacro">
  <xacro:arg name="prefix" default=""/>
  <xacro:arg name="sim_path" default=""/>
  <xacro:arg name="namespace" default=""/>
  <xacro:arg name="gazebo_controllers" default=""/>
  <xacro:arg name="gazebo_classic" default="false"/>
  <xacro:arg name="gazebo_ignition" default="true"/>

  <xacro:include filename="$(find arena_robots)/robots/NAME/urdf/upstream/ENTRY"/>
  <xacro:include filename="$(find arena_robots)/robots/NAME/urdf/base_hw/NAME.ros2_control.urdf"/>
  <xacro:NAME_base_hw_controller/>

  <gazebo>
    <plugin filename="libgz_ros2_control-system.so" name="gz_ros2_control::GazeboSimROS2ControlPlugin">
      <parameters>$(arg gazebo_controllers)</parameters>
      <ros>
        <namespace>$(arg namespace)</namespace>
      </ros>
    </plugin>
    <plugin filename="gz-sim-pose-publisher-system" name="gz::sim::systems::PosePublisher">
      <publish_model_pose>true</publish_model_pose>
      <publish_link_pose>false</publish_link_pose>
      <publish_nested_model_pose>true</publish_nested_model_pose>
    </plugin>
  </gazebo>
</robot>
```

In Gazebo the first plugin runs the controllers and the second gives Arena the pose of the
robot, without it there is no odometry transform and nav2 never starts.

Change the fetched file with `robots_write` only where the wrapper cannot help, the tool marks
it modified. Known cases:

- The upstream file uses `namespace` or `prefix` to name its links. Arena passes a ROS
  namespace as `namespace`, so the links must not depend on it.
- The upstream file carries its own `<ros2_control>`, `<sensor>` or Gazebo plugins. Arena's
  come from the wrapper and the component catalog.
- A joint that the robot does not actuate is not `fixed`.

### Values

| Value | Take it from |
| --- | --- |
| `base_frame` | the root link of the URDF, the odometry transform gives it its only parent |
| `z_offset` | the height of the root link when the lowest collision geometry touches the ground |
| `mobile.velocity_limits`, `acceleration_limits`, `limits` | the data sheet, its URL as `mobile.source` |
| `power.*` | the data sheet, its URL as `power.source` |
| controller, wheel joint names | the wheel joints of the URDF, geometry is derived |
| sensor mounts | the sensor frames of the URDF, one mount per frame, its pose at zero |
| sensor variant and range | the component catalog (`robots_definition` lists the variants), overrides from the sensor's data sheet |

Never fill a gap with a plausible number silently. A section of measured values without a
`source` stays a warning of `robots_check`, name it to the user.

## Kind: wheeled

- Drive by wheel layout: two driven wheels or skid steer take
  `diff_drive_controller/DiffDriveController`, mecanum and omni wheels and steered modules
  take the controllers named in `control.yaml` of the examples.
- Driven wheel joints are `continuous` with a cylinder or sphere collision. `robots_check`
  reports others.
- Caster links need a collision that slides: a sphere, or a box with low friction in a
  `<gazebo reference>` block (`mu1`, `mu2`).
- `control.yaml` names the wheel joints and the limit flags. Wheel radius, separation, frames
  and limit values are derived.

## Kind: quadruped

- The drive is CHAMP: `champ/gait.yaml` and `launch/bringup.launch.py` from `go1`. The joint
  and link maps are derived from the URDF, each leg is a chain of hip, upper leg, lower leg and
  foot below the base.
- The standing pose is the `initial_value` of each joint in the ros2_control block, and
  `nominal_height` of the gait fits it.
- `control.cmd_vel_topic` is `cmd_vel_stamped`.
- `caps.yaml` `drives` carries the joint gains where the derived ones do not hold the robot.

## Kind: humanoid

- The robot walks only under a learned policy of `arena_legged`:
  `config/policies/<variant>.yaml`, `policy` in `assembly.yaml`, and a `launch/bringup.launch.py`
  that names the robot for `legged_bringup_description`. The policy file, its gains and its
  default pose come from one public source, named in the robot's `README.md`.
- The policy walks on MuJoCo physics. Gazebo and Isaac show it with `sim.physics:=mujoco`,
  which `robots_preflight` sets, so `mujoco` must be installed.
- `mobile.fall` says when the robot counts as fallen.
- Without a policy the base still moves in flatsim, where no legs are simulated. Tell the user
  that the import ends there.

## Kind: arm

- An arm that other robots should carry is a component under
  `components/arm/<family>/`, see [components/README.md](components/README.md). The import
  tools write robot directories only, so fetch it as a robot first and move it by hand.
- An arm as its own robot has a `mobile` section with `drive: false`, such as `fr3`, and an
  `arm` section whose `moveit` block names the SRDF.
- The SRDF group states `stow` and `ready` are the poses Arena uses.

## Kind: gripper

- A gripper is a component under `components/gripper/<family>/` with one actuated joint,
  mimic joints for the other fingers, and an SRDF with the states `open` and `close`.
- The import tools write robot directories only, so fetch it as a robot first and move it by
  hand.
