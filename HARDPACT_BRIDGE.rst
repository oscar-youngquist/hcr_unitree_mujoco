HardPACT actuator bridge changes
===============================

The DDS callback caches the latest complete LowCmd and a steady-clock arrival
time under a mutex. Only the physics thread reads/writes mjData. Before every
mj_step, ActuatorBridge recomputes physical PD+FF from fresh hinge q/qd and clamps
to actuator ctrlrange (the existing Go2 XML uses +/-23.7 and +/-45.43 Nm).
The packet holds position, velocity, gains and FF, never a precomputed torque.
After command handoff, a missing/100-ms-old packet produces kd=3 damping.
MuJoCo additionally enforces its own configured actuator limits. Nonfinite
requested torque also damps.

Go2 visual startup
------------------

The default ``scene_flat.xml`` has an infinite blue checkerboard plane,
sky background, headlight, key/fill lights and a closer initial camera. Its
robot/contact/actuator physics still come from the same ``go2.xml``. Joystick
input remains enabled and the user's ``enable_depth: 0`` setting is retained.

The supplied Go2 home keyframe initializes the base and joints on load/reset.
Previously, zero calf angles and damping alone let the rear legs fold before
the operator could stand the robot. ``go2_startup.hpp`` now installs a local
60 Nm/rad, 3 Nm/(rad/s) joint-PD hold at the reset pose. It applies through the
usual actuator clamps at every physics step, without fixing the floating base
or adding a support wrench. Legacy keyframe ``ctrl`` values resembling joint
positions are cleared, because these actuators take torque in Nm.

The hold persists with no controller and through START's initial damping
packets. The first positive position-gain, nonzero FF or damped nonzero velocity
target hands control to incoming packets permanently for that episode. The
callback records this handoff even if STOP replaces the packet before physics
reads it. Afterwards STOP and stale packets always damp; they never re-enable
local support. Only explicit reset/reload/keyframe load enables it again.
Other robot models without the Go2 home signature retain ordinary damping.

Use START, L1+R2, wait at least one second for standing, then L1+A to enter
HardPACT. To restart an episode, first stop control with L1+B, reset the viewer,
then stand and enter control again. Resetting the simulator cannot reset a
separate controller's policy history; an already active controller can also
immediately retake command ownership. Pausing preserves DDS subscriptions and
the handoff latch; it does not recreate the bridge on each paused frame.

LowState/high-state publication runs after physics, under the existing simulation
mutex. No publisher thread reads live simulation arrays. Reload replaces the
bridge before stepping a new model; subscriber callbacks stop before their cache
is destroyed. Go2 LowState contains synthetic foot-force readings from contacts,
for the hardware-style estimator; QP stance and relative height still come from
the neural explicit estimator. SportModeState root truth is diagnostic only.

Build from this repository::

  cmake -S simulate -B simulate/build -DCMAKE_BUILD_TYPE=Release
  cmake --build simulate/build --target unitree_mujoco -j2
  ./simulate/build/unitree_mujoco -i 1 -n lo -r go2 -s scene_flat.xml -j 1

The GUI's joystick settings remain in simulate/config.yaml. ``-j 0`` disables
the physical gamepad for viewer-only inspection; omit it for joystick driving.
The existing MuJoCo
plugin loader finds the sibling mujoco/build/lib OBJ/STL decoders. The native
headless test is in the deployment repository and uses these same actuator and
LowState helpers with mocked transport::

  cd ../hcr_go2_deploy
  MUJOCO_PLUGIN_DIR=/usr/local/bin/mujoco_plugin \
    ./build/hardpact/hardpact_mujoco_test params/hardpact_config.yaml \
    ../hcr_unitree_mujoco/unitree_robots/go2/scene_flat.xml 5 0.8 1 20 --visual-startup

The standalone native startup regression covers disconnected waiting, START
damping, standing handoff, STOP, timeout, superseded commands and reset::

  # From hcr_unitree_mujoco:
  cmake --build simulate/build --target go2_startup_test -j2
  MUJOCO_PLUGIN_DIR=/usr/local/bin/mujoco_plugin \
    ./simulate/build/go2_startup_test unitree_robots/go2/scene_flat.xml

See ../hcr_go2_deploy/docs/HARDPACT.rst and VALIDATION.rst for pinned source,
controller build commands, tests, timing and unresolved hardware gaps. GUI/DDS
end-to-end operation is not inferred from the mocked transport test. No physical
robot is used by that test. See ``../hcr_go2_deploy/docs/VISUAL_STARTUP.rst`` for
the startup reproduction, updated scene preview and latest validation results.
