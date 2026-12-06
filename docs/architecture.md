# Architecture and implementation plan

## 1. Paper model and simulation boundary

For agent `i`, the paper uses the planar double-integrator state

`x_i = [p_ix, p_iy, v_ix, v_iy]^T`,

`p_dot_i = v_i`, `v_dot_i = u_i`,

where `u_i = [a_ix, a_iy]^T` is a planar acceleration input. This is a holonomic point-agent model; it is not a differential-drive or unicycle model.

The Gazebo representation is a planar rigid body with a circular collision footprint and three omni-wheel visuals. The visuals communicate the intended robot class, but v0.1 does not simulate wheel joints or actuation. The next plant milestone should add a Gazebo system plugin that accepts world-frame planar acceleration and applies the corresponding planar force while constraining vertical motion and roll/pitch. The plugin must be validated against the double-integrator model before any observer/controller work is connected.

The paper excerpt does not establish a physical meter scale for its numerical coordinates. The current scene maps the paper's numerical coordinates 1:1 to Gazebo length units for visualization. Treat this as a configurable simulation convention, not physical calibration. Any later scale change must be applied consistently to position, velocity, acceleration, collision distance, and disturbance bounds.

## 2. Current v0.1 interfaces

| Interface | Type | Meaning |
|---|---|---|
| `/agent_XX/odom` | `nav_msgs/msg/Odometry` | Gazebo ground-truth pose and velocity for scene validation |
| `/tf` | `tf2_msgs/msg/TFMessage` | Per-agent world-to-base transform; child frame names are unique |
| `/clock` | `rosgraph_msgs/msg/Clock` | Gazebo simulation clock |

`XX` ranges from `01` to `12`. Ground-truth odometry is available to the simulation harness only; it must not be silently treated as a local measurement available to every distributed observer.

## 3. Planned control-facing interface

The planned plant input is one independent planar acceleration command per agent, conceptually:

- ROS topic: `/agent_XX/cmd_accel`
- ROS type: `geometry_msgs/msg/Vector3` (use `x` and `y`; force `z = 0`)
- Gazebo transport topic: `/model/agent_XX/cmd_accel`
- Gazebo type: `gz.msgs.Vector3d`

This interface is a design target only. It is not exposed by a working Gazebo subscriber in v0.1. The custom plant plugin must implement it before a controller can move the robots.

## 4. Planned software layers

1. **Plant adapter** — Gazebo plugin implements the planar double-integrator input and publishes truth state for test/evaluation.
2. **Measurement adapter** — constructs each agent's local output `y_i = C_ii x_i + sum(C_ij x_j) + d_i`; injects bounded disturbance with the paper's `d_bar = 0.05`.
3. **Communication layer** — models the paper's directed communication graph and supports synchronous/asynchronous/delayed message delivery as separate test modes.
4. **Distributed ISS observer** — one observer instance per agent; each reconstructs the 48-dimensional global state from local measurements and neighbor estimates.
5. **Nominal controller** — observer-based PD reference controller. The paper's simulation uses `k_p = 1`, `k_v = 10`.
6. **Safety filter** — each agent solves its own CBF-QP with hard collision constraints; the intended Python implementation uses CVXPY with OSQP.
7. **Evaluation** — compare truth state, local estimates, pairwise distances, control inputs, QP interventions, and communication cost.

## 5. Milestones

- **M0 — scene and interfaces (current):** 12 entities, paper-aligned dodecagon, unique odom topics, TF, launch, static tests.
- **M1 — plant:** acceleration input, planar constraints, initial velocities, and single-agent double-integrator validation.
- **M2 — network and measurements:** paper sensing/communication graph, bounded disturbance, reproducible message timing.
- **M3 — observer:** 12 independent ISS observers, error-bound instrumentation, comparison with paper parameters.
- **M4 — controller and safety:** nominal PD, distributed local CBF-QP, OSQP status and infeasibility handling.
- **M5 — paper reproduction:** swapping task, minimum-distance verification, trajectory/control plots, centralized baseline and communication ablations.

## 6. Scope guard for the current milestone

Do not add Observer, CBF, QP, or nominal PD code to M0. The acceptance checks for M0 are limited to: twelve named entities at the paper's dodecagon positions, twelve distinct odometry topics, unique TF child frames, and successful launch/visualization.
