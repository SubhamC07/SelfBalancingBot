# How the BD1 Balance Controller Works

This explains `self_balancer.py`: the signal flow, the maths behind the control law, how driving works and how to tune it.

> **Scope:** the results here come from a simplified model and simulation. They are not measurements of BD1 or of a Gazebo run. The model assumes the centre of mass is 0.2 m above the wheel axle.

## 1. Signal flow

```mermaid
flowchart LR
    T[Teleop or Nav2] -->|/cmd_vel_user| B
    G[Gazebo IMU] -->|/imu| B[self_balancer]
    B -->|/cmd_vel| D[Drive plugin]
    D --> W[Wheels]
    W --> R[Robot body]
    R --> G
```

| Part | Job |
|---|---|
| `_imu_callback` | Runs one control step for each valid IMU sample |
| `_user_callback` | Stores the requested speed and turn rate |
| `_publish_speed` | Publishes `linear.x` and `angular.z` |
| `_watchdog` | Publishes zero if IMU data stops arriving |
| `_on_params` | Applies gain changes while running |

With Gazebo, `/imu` and `/cmd_vel` may need a ROS-Gazebo bridge, depending on your setup.

## 2. Why the robot balances

It is like balancing a stick on your hand. If the top falls forward, you move your hand forward **under it**. What pushes the stick back is the **acceleration** of your hand.

For a point mass on a massless rod:

```
l·θ'' = g·sin(θ) − a·cos(θ)
```

| Symbol | Meaning |
|---|---|
| θ | Tilt from the balance point (positive = forward) |
| θ' | Tilt rate |
| a | Acceleration of the wheel axle |
| l | Height of the centre of mass above the axle |
| g | 9.81 m/s² |

For small angles, `sin θ ≈ θ` and `cos θ ≈ 1`:

```
l·θ'' = g·θ − a
```

With `a = 0`, any tilt grows. The wheels must provide enough acceleration to overcome the `g·θ` term.

This model ignores wheel and body inertia, torque limits, slip and delay.

## 3. Why the first code could not be tuned

The first code set wheel **velocity** from tilt:

```
v = kp·θ + kd·θ'
```

Acceleration is the derivative of velocity:

```
a = kp·θ' + kd·θ''
```

Put this into the model:

```
(l + kd)·θ'' + kp·θ' − g·θ = 0
```

The last term is negative. For positive `kd`, one root of this equation is therefore always positive, which means **the tilt grows for any positive `kp` and `kd`** in this ideal model. Higher gains can only slow the fall.

| kp | kd | Unstable root (1/s) |
|---|---|---|
| 0.5 | 0.2 | +4.37 |
| 10 | 0.5 | +0.92 |
| 30 | 1.0 | +0.32 |

**Correction to my earlier explanation:** I said `kd` had to exceed the centre of mass height, and that `kp=30, kd=1` stayed upright. The first statement was wrong. The second came from a 5 s run that was too short: in a longer run of the same simulation, with the 0.3 m/s limit, it fell at 7.13 s.

These results apply to the ideal model and that simulation. Your Gazebo robot may also have had other faults, such as the wrong axis, sign or drive settings.

## 4. The new control law

### Step 1: choose the acceleration

```
a = k_tilt·θ + k_rate·θ'
```

Substitute into the model:

```
l·θ'' + k_rate·θ' + (k_tilt − g)·θ = 0
```

This behaves like a damped spring. It settles when:

- `k_tilt > g`: the restoring action is stronger than gravity.
- `k_rate > 0`: the rocking is damped.

### Step 2: turn acceleration into a velocity command

`/cmd_vel` carries velocity, so the node adds up (integrates) the acceleration:

```
speed = speed + a·dt
```

`dt` is the time between IMU message timestamps. This assumes the drive follows velocity commands quickly.

### Step 3: control the speed too

Step 1 keeps the body upright but lets the robot keep rolling. Add speed feedback:

```
a = k_tilt·θ + k_rate·θ' + k_speed·(speed − target)
```

The plus sign looks backwards, but it is intentional. If the robot is too fast, the wheels briefly speed up. This moves them ahead of the body, so it leans back and can then brake.

### Stability conditions

Call the speed error `u = speed − target`. With a constant target, the linear model has this characteristic equation:

```
l·s³ + (k_rate − l·k_speed)·s² + (k_tilt − g)·s + g·k_speed = 0
```

The Routh-Hurwitz test says it is stable when all of these hold:

```
k_speed > 0
k_tilt  > g
k_rate·(k_tilt − g) > l·k_speed·k_tilt
```

For `k_tilt=25`, `k_rate=3`, `k_speed=0.5` and `l=0.2`, the last test is `45.57 > 2.5`, so it passes.

Calculated roots (a negative real part means that motion dies out):

| k_speed | Balance roots | Speed root | Meaning |
|---|---|---|---|
| 0.0 | −7.50 ± 4.44j | 0 | Balances, but speed is not corrected |
| 0.5 | −7.08 ± 4.58j | −0.35 | Speed error settles slowly |
| 1.0 | −6.63 ± 4.71j | −0.74 | Speed error settles faster |

## 5. Is this PID?

**Not a textbook PID.** It is feedback on three quantities: tilt, tilt rate and speed. Looking only at the tilt part of the velocity command:

```
speed = k_tilt·∫θ dt + k_rate·θ     (+ speed feedback)
```

| In the velocity command | Comes from | Role |
|---|---|---|
| Proportional on tilt | `k_rate` | Responds to the present tilt (assuming the IMU rate matches the change in tilt) |
| Integral of tilt | `k_tilt` | Keeps changing speed while the tilt remains |
| Derivative of tilt | Not present | |
| Speed feedback | `k_speed` | Controls drift and follows the drive command |

So the tilt part acts like a **PI controller in velocity**, or a **PD controller in acceleration**. The integral action is what the first code lacked. The names `k_tilt` and `k_rate` describe the acceleration form.

## 6. One control step

```mermaid
flowchart TD
    A[IMU sample] --> B[Get tilt and tilt rate]
    B --> C{Timestamp and tilt valid?}
    C -->|No| S[No control step; stop if unsafe]
    C -->|Yes| D{Drive command recent?}
    D -->|No| E[Set requested speed and turn to zero]
    D -->|Yes| F[Use requested values]
    E --> G[Limit and ramp the targets]
    F --> G
    G --> H[Calculate acceleration]
    H --> I[Integrate and limit speed]
    I --> J[Publish cmd_vel]
```

The first IMU sample only records the time. An invalid timestamp gap or excessive tilt resets the speed and publishes zero.

**Tilt** comes from the IMU quaternion (pitch by default):

```
pitch = asin(2·(w·y − z·x))
θ     = pitch − setpoint
```

**Direction:** `speed` is stored so that positive means "toward positive tilt". `control_sign` (use `1.0` or `-1.0`) converts it to the motor direction:

```
cmd_vel.linear.x = control_sign · speed
```

The drive target is multiplied by the same sign before it is compared with `speed`. This assumes the selected IMU axis is mounted to match the robot's forward direction, apart from a possible sign flip.

## 7. Driving while balancing

For a forward command:

1. The target speed ramps up.
2. The speed is below target, so the wheels first roll **backward**.
3. The body leans forward.
4. The balance terms drive the wheels forward to catch it.
5. As speed approaches the target, the body returns toward upright.

Stopping does the reverse. `angular.z` is limited and passed through, without a yaw feedback loop or a turn-rate ramp.

## 8. Parameters

| Parameter | Default | Purpose |
|---|---|---|
| `k_tilt` | 25.0 | Restoring action |
| `k_rate` | 3.0 | Damping |
| `k_speed` | 0.5 | Speed control |
| `setpoint` | 0.0 rad | Tilt at which the robot balances |
| `control_sign` | 1.0 | Motor direction |
| `max_linear_speed` | 1.5 m/s | Limit on wheel speed command |
| `max_tilt` | 0.6 rad | Cutoff angle |
| `max_drive_speed` | 0.3 m/s | Limit on requested speed |
| `max_drive_accel` | 0.3 m/s² | Ramp for requested speed (not for balance corrections) |
| `max_turn_rate` | 0.8 rad/s | Limit on turning |
| `cmd_timeout` | 0.5 s | Drive command timeout (set at startup) |
| `imu_timeout` | 0.25 s | IMU timeout (set at startup) |

## 9. Tuning order

Reset the robot upright after each fall. Use decimal values with `ros2 param set`.

1. Set `k_speed` to `0.0` and send no drive commands.
2. Check the sign: when held at a tilt, the wheels should speed up **toward the lean**.
3. Tune `k_tilt`, starting at 25. Raise it if weak; lower it if oscillation is violent.
4. Tune `k_rate`, starting at 3. Raise it to damp rocking; lower it if it jitters.
5. Adjust `setpoint` in steps of about 0.005 rad to reduce steady drift.
6. Set `k_speed` to 0.5, then try up to 1.0.
7. Test driving at 0.1 m/s, then test turning.

## 10. What was checked

Simulation settings: 100 Hz control, one-step command delay, 8 m/s² acceleration limit. The balance test started at 0.05 rad.

- **Balance:** recovered with no motor lag and with a 20 ms lag.
- **Driving** (20 ms lag): a 0.3 m/s target for 10 s, then zero for 10 s.

| k_speed | Speed at about 10 s | Speed at about 20 s |
|---|---|---|
| 0.5 | 0.287 m/s | 0.012 m/s |
| 1.0 | 0.300 m/s | 0.000 m/s |

**Not tested:** the ROS node at runtime, Gazebo, your URDF/SDF, turning or timeouts.

## 11. Limitations

- The speed feedback uses **commanded** speed, not measured wheel speed. Slip or slow wheels cause errors. Odometry feedback is a possible improvement.
- A wrong `setpoint` causes drift, or a speed offset when speed feedback is on.
- Hitting speed or torque limits can prevent recovery.
- At the tilt cutoff the node only commands zero. It cannot keep the robot from falling.
- If the node or simulation freezes, the drive may keep its last command. Use a drive-side command timeout too.
- For a robot whose behaviour differs a lot from this model, consider identifying its dynamics and designing an LQR controller.