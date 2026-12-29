# Running the quadruped in Gazebo and RViz

This is the record of getting the robot to stand, move and sense in Gazebo
Classic 11 under ROS 2 Humble on WSL2. Most of it is about failures whose
symptom pointed somewhere other than the cause, so the explanations are kept
with the fix rather than summarised away.

## Running it

```bash
cd Quardruped_Autonomous_Navigation
source /opt/ros/humble/setup.bash
source install/setup.bash

export QT_QPA_PLATFORM=xcb
export MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA
export MESA_GL_VERSION_OVERRIDE=4.5
export MESA_GLSL_VERSION_OVERRIDE=450

ros2 launch unitree_b2_bringup gazebo.launch.py
```

Never set `LIBGL_ALWAYS_SOFTWARE=1`. It makes gzserver start so slowly that
the spawn times out, and the error blames the factory plugin.

Arguments: `use_arm:=false`, `use_mesh:=false` (primitives instead of STLs),
`auto_stand:=false` (leave the robot where it spawns, for debugging).

## What works

| | state |
|---|---|
| Robot stands at full height, level | yes - z 0.034, roll/pitch under 0.006 rad |
| Legs track commands | yes - within 0.016 rad of the stance |
| Arm, six joints | yes - tracks to 0.02 rad |
| Gripper | yes - sliding jaws, see "Pick and place" |
| LiDAR `/lidar/points` | yes - 57600 points/scan (32 x 1800, PandarXT-32), ~1.8 Hz |
| IMU `/imu/data` | yes - ~94 Hz |
| ToF `/tof/range` | yes - ~7 Hz |
| Ultrasonics x3 | yes - ~3.6 Hz each |
| `/joint_states` | yes - ~92 Hz |
| Ground-truth odometry | yes - ~19 Hz |
| Cameras | yes - ~5.7 and ~4.7 Hz |
| Foot contacts | marginal - see below |
| RViz, meshes and TF | yes - `base_link -> lidar_link` = [0.390, 0.000, -0.120], matching the CAD |

## The things that cost the most time

### PID gains, and the key spelling that silently does nothing

`gazebo_ros2_control` declares its gains as

```yaml
pid_gains.position.<joint>.kp / .ki / .kd
```

Written the way the rest of ros2_control spells it - `pid_gains.<joint>.p` -
the block is ignored **in silence**. No warning, no error. Without gains the
plugin does not run a PID at all: it calls `SetPosition` and teleports the
joint every cycle, which on a floating-base quadruped injects energy with
nothing to absorb it. The robot left the world at 460 m and climbing.

The symptom is intermittent, which is what makes it so misleading. A robot
that has already collapsed is being commanded to the pose it is already in,
so nothing teleports and the run looks stable. One still standing when its
controller activates is tracking a moving target, and it goes.

Check they are live:

```bash
ros2 param get /gazebo_ros2_control pid_gains.position.FL_calf_joint.kp
```

### Leg gains of 5000, not 500

`ki` is 0, so a joint's steady-state droop is just (holding torque / kp). A
knee carrying its quarter of a 65 kg robot needs about 40 Nm, so kp = 500
droops ~0.08 rad. That sounds tolerable and is not: the droop compounds down
the leg, the robot settles into a crouch, and in a deep enough crouch the
calf lies nearly **horizontal**, so knee torque pushes the foot sideways
instead of lifting. From there it cannot stand up whatever it is commanded.
A `FollowJointTrajectory` goal to the stance was accepted and then aborted
with `error_code -4`, PATH_TOLERANCE_VIOLATED, while the knees sat at 50 Nm
of a 320 Nm limit - not saturated, just far too soft to be near the
commanded angle. At kp = 5000 the legs hold the stance to 0.016 rad on
60-80 Nm and the robot stands at full height.

### The robot was invisible while working perfectly

`gz sdf` rewrites `package://` mesh URIs as `model://`, resolved against
`GAZEBO_MODEL_PATH`, which arrives empty. gzclient logs
`[Err] [Visual.cc:2956] No mesh specified` per link and draws nothing, while
the robot is still physically present - colliding, LiDAR and IMU publishing
normally. The viewport looks like a failed spawn when the spawn was fine.

Setting `GAZEBO_MODEL_PATH` to the ament share directory fixes the meshes and
breaks something worse: Gazebo treats every subdirectory there - `ament_index`,
`colcon-core` - as a model, finds no `model.config`, and falls back to
fetching them from `models.gazebosim.org`. With no network each lookup blocks,
gzserver never finishes loading the world, `/spawn_entity` is never
advertised, and spawn_entity dies on *"Was Gazebo started with
GazeboRosFactory?"* - blaming a plugin that was loaded the whole time.

The launch file instead rewrites the URIs to absolute `file://` paths, which
need no search path and no model database.

Do **not** set `GAZEBO_RESOURCE_PATH` either. Gazebo falls back to its
built-in `/usr/share/gazebo-11` only while that variable is unset; setting it
replaces the default, the shadow-caster materials go missing, and gzclient
aborts outright on `assertion px != 0` after
`[Err] [RenderEngine.cc:197] Failed to initialize scene`.

### Spawn height is a base_footprint height

`-z` is the height of the model **origin**, and this model's root is
`base_footprint`, fixed 0.50 m below `base_link`. The original `-z 0.62` was
a base_link height applied to a base_footprint origin: it dropped the robot
0.62 m onto straight legs and it toppled every run. It is now 0.05.

Spawning **folded** was tried, to protect the seconds between spawn and
controller activation when the joints are limp. It cannot be done: folded,
the knee hangs about 0.195 m below base_link, lower than the feet, so any
height that puts the feet near the ground buries the knees in it, and Gazebo
answers interpenetration by throwing the robot away at ~40 m/s.

### Controller startup order

A joint nobody holds is limp, so every spawner that runs before
`joint_trajectory_controller` is time the robot spends falling. The leg
controller now goes first and the broadcasters, which only read, wait.

Starting them all at once was tried and is worse: they race on
`switch_controller`, one wins and the rest come up **inactive** - the leg
controller among them - so the legs stay limp and the robot settles flat on
its belly, level and 0.39 m low, which reads nothing like a controller fault.

Starting the world **paused** to protect the handover does not work either:
`gazebo_ros2_control` drives the controller manager from the world update
event, so with physics paused that loop never runs and every controller loads,
configures, then sits inactive forever.

Use `controller_manager`'s own `spawner`, not `ros2 control load_controller`.
The bare CLI call waits forever and never gives up, so a failed launch leaves
orphans; when the next launch brings a manager up they pounce first and the
new run fails with *"A controller named 'joint_state_broadcaster' was already
loaded"* - which reads like a controller fault and is a stale process from
minutes ago.

### Case-sensitive mesh names

SolidWorks writes `.STL` whatever path you give it. Identical on Windows,
fatal on Linux: all 27 meshes were "missing" and RViz drew invisible links.
The exporter now forces lowercase (`ForceLowerExt` in `SwRobotBuilder.cs`).

### Odometry needs base_footprint, not base_link

Gazebo lumps links joined by fixed joints into the first one, so `base_link`
is absorbed into the root and ceases to exist as a body. Asking p3d for it
gives `body_name: base_link does not exist` and no odometry at all.

### A URDF comment that breaks the controller manager

A malformed xacro comment leaks its text into the document as element
content. That is still valid XML, so xacro and `check_urdf` both pass it;
gzserver gets the prose on its `--param` command line, reports
`parser error Couldn't parse parameter override rule`, and carries on with
no controller manager. The robot spawns, looks fine, and no controller ever
loads. The launch file now rejects a URDF containing a stray `-->`.

Relatedly, the URDF is flattened to a single line before being passed as a
parameter: rcl cannot parse a parameter override rule whose value spans lines.

### Reading the pose without being fooled

`gz model -m unitree_b2 -p` reports **base_footprint**, not base_link, and
they differ by 0.50 m. A reading of z = -0.26 is not the robot sinking
through the floor; it is a robot resting on folded legs, with a virtual
frame that has gone underground with them. This misreading cost real time
twice.

## Known defects

### The gripper, fixed - and now different from the CAD

The jaws used to turn about Y, the closing direction, so they scissored past
each other instead of closing, and their gains were unstable for parts this
light. In `arm.xacro` they now **slide** along Y, 0 to 35 mm each, with new gains
in `controllers.yaml`. The SolidWorks model still has the turning jaws.

Wrist joints 5 and 6 also shook, by up to 2 rad. The links are so light that the
gains were unstable; `wrist_rotor` in `const.xacro` adds the inertia of a geared
motor, and the gains are lower. The hand now stops 0-3 mm from where it is sent.

### Foot contacts are marginal

The four bumper sensors load and advertise `/foot_contacts/{FL,FR,RL,RR}`
correctly, but publish only intermittently. `FL_foot` sits at world z = 0.041
with a 0.040 m collision sphere, so the foot rests within a millimetre of the
surface, against a `minDepth` of 0.001 - right on the threshold. The robot
stands correctly; the sensors are simply borderline. Lowering `minDepth`, or
accepting a millimetre more penetration, would make them reliable.

### Correction to an earlier conclusion

An earlier version of these notes said the cameras could not work under
WSLg - that gzserver never gets an offscreen GL context, and native Linux was
required. **That was wrong.** Both cameras publish. The
`[Err] [Model.cc:1057] Sensors failed to initialize ... via the factory
mechanism` that prompted it came from the spawn failing, not the renderer;
once the model spawned cleanly the sensors initialised too.

Two other diagnoses in that same area were also wrong and are recorded here
so they are not repeated: that the silent cameras were caused by the spawn
timeout (raising it to 180 s changed nothing but the error text), and
`<ignition:model_plugin_loading_timeout>`, which Gazebo itself suggests. The
latter is actively harmful - it makes the world load block for 180 s instead
of 30, which is longer than spawn_entity waits, so the robot never spawns at
all. It has been removed from the world file.

---

# Navigation

    ros2 launch unitree_b2_bringup navigation.launch.py

Wait for `nav2 active` (about 60-75 s - see "Why the launch is staggered"),
then give it a goal, either with RViz's **2D Goal Pose** button or:

    ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped \
      '{header: {frame_id: map}, pose: {position: {x: 2.0, y: -3.5},
        orientation: {w: 1.0}}}'

Arguments: `world` (default `office`), `slam` (default true), `rviz`,
`autostart`. Anything `gazebo.launch.py` accepts works too, e.g.
`use_arm:=false`.

## What it does

| piece | what it is |
|---|---|
| `gait_controller.py` | `/cmd_vel` -> a diagonal trot on 12 torque-controlled leg joints |
| `pointcloud_to_laserscan` | the 32-ring LiDAR -> the 2D `/scan` Nav2 needs |
| `low_obstacles.py` | marks things too low for `/scan`, such as the 10 cm step, in both costmaps |
| `slam_toolbox` | builds the map, publishes `map -> odom` |
| `nav2` | plans and drives |
| `odom_tf.py` | `odom -> base_footprint`, from Gazebo ground truth |

## Measured results

Both runs from a single launch, in `office.world`:

| goal | distance | time | recoveries | falls |
|---|---|---|---|---|
| (2.0, -3.5) | 3.5 m | 57 s | 0 | 0 |
| (4.2, 3.2), through two doorways | 7.4 m | 120 s | 0 | 0 |

Roll stayed inside 0.04 rad throughout. Real-time factor 0.92.

## Things that cost a long time to find

**The LiDAR could not see anything at all.** `lidar_link` - the point the ray
sensor fires from - sat inside its own housing and mounting bracket, and a
Gazebo ray sensor hits its own model's collisions. All 57600 points came back
at radii of 0.02 to 0.09 m: the inside of its own case. Nothing reports this.
The topic is alive at the right rate with the right point count, TF is right,
`/scan` publishes, SLAM runs and produces an empty map, Nav2 comes up with
every server active, and the robot simply never moves. The fix is no
`<collision>` on `lidar_base` and `lidar_bracket` (`sensors.xacro`).

**Then it could see, and mapped its own legs.** The LiDAR is on the chin,
0.34 m up and 0.39 m forward, so the legs and belly are in its field of view.
A scan band starting at 0.15 m swallowed them, putting phantom obstacles on
the robot's own footprint; Nav2 behaved exactly as it should when the robot is
inside an obstacle - every plan failed, and so did the recoveries, with
"Collision Ahead - Exiting Spin". `min_height: 0.45` in
`pointcloud_to_laserscan.yaml` excludes them by HEIGHT, not range: a range
filter would also discard nearby walls and, worse, let the costmap raytrace
through them and clear real obstacles.

**Two rooms had no doors.** The east-west dividers ran the full width, so the
north-east and south-west rooms were sealed. "GridBased: failed to create plan
with tolerance 0.30" was correct - the robot and planner were both fine, the
building was wrong.

**The gait walked backwards.** Rotating the leg vector (0,0,-L) about +Y gives
x = -L*sin(q), and the forward kinematics had +L*sin(q). In the stance the
thigh and calf terms cancel exactly, so the robot stood correctly and the
joints tracked their commands to 0.01 rad - the one configuration that hides
the error. `check_ik()` now round-trips IK against FK at deliberately
off-axis points, and fails loudly.

**The arm, not the gait, was knocking the robot over.** The arm is 3.4 kg
against 65 kg and looks far too small to matter. Measured both ways over a
navigation run: with the arm at its old half-raised home pose the robot tipped
mid-turn every time; with `use_arm:=false` it ran 312 s with many turns and
never passed 0.11 rad of roll. It sits on top, where it has leverage, and the
gait has no attitude control. `home_j2/j3/j4` in `const.xacro` now stow it
folded over the trunk.

**The gait node was starving the controller manager.** It polls
`/controller_manager/list_controllers` to find out when the leg controller is
active. With no rate limit, called from a 200 Hz loop, that is a few hundred
requests a second at the controller manager's single-threaded executor - and
the spawners need that same executor. `leg_position_controller` and
`arm_controller` both died with "Could not successfully call service ... after
3 attempts" despite a 120 s timeout, and the robot sat on its belly at
z = -0.35. Now capped at 2 Hz.

**`hold_joints` does not hold position-commanded joints.** It is set true, and
it reads back true, and it does nothing for these joints. The limp window
between spawn and controller activation was closed with hip-roll joint
friction instead (`roll_fric` in `const.xacro`): 32 Nm refuses the ~18 Nm a
leg applies about that axis, so the robot sinks instead of toppling. Startup
went from about two runs in three to 4 of 4, landing within a centimetre of
the same pose every time.

## Why the launch is staggered

Gazebo at 0 s, scan bridge at 10 s, SLAM at 25 s, Nav2 at 45 s, RViz at 60 s.
Start Nav2 earlier and its lifecycle transitions land while Gazebo is still
loading a robot with eight sensors: the `change_state` responses time out in
transit ("failed to send response to /planner_server/change_state"), the
lifecycle manager waits for replies that were already dropped, and the stack
stays half-configured with nothing marked as failed. `bond_timeout: 30.0` in
`nav2_params.yaml` covers the rest.

When scripting this, wait for readiness rather than sleeping - and note that
**"inactive" contains "active"**, so match `ros2 lifecycle get` output from
the start of the string. Getting that wrong publishes the goal before
`bt_navigator` is up, and the goal is silently dropped: no "Begin navigating",
no error, a robot that just stands there.

## Performance

Real-time factor was 0.21 and is now 0.92, from one change: the LiDAR is a
`gpu_ray` sensor rather than a `ray` sensor. A `ray` sensor casts every beam
on the CPU inside the physics loop - 1800 x 32 beams at 10 Hz is 576,000 casts
a second, which dwarfed everything else. Horizontal samples are also halved to
900 (0.4 deg; `/scan` is binned at 0.5 deg anyway) and the rate dropped to
5 Hz, which still beats the 1.8 Hz it actually managed before.

ODE's solver is CPU-only and no graphics setting touches it. `iters` was
briefly halved to 50 to buy speed and that was the wrong place to take it
from - at 50 the contacts are soft enough that the feet creep and the robot
goes over mid-turn. It is back at 100.

## Speed limits must agree

`gait_controller.py` and `nav2_params.yaml` both carry max_vx 0.18, max_vy 0
and max_wz 0.30. Promise Nav2 more than the legs deliver and it plans
trajectories the robot never achieves, decides it is stuck, and starts
spinning and backing up. Change one, change the other.

## Known limits

- **It cannot get up.** `gait_controller.py` detects a fall from the IMU and
  stops walking - without that it paddles along on its side, dragging itself
  across the floor and still reporting progress to Nav2 - but there is no
  self-righting. Restart to recover.
- **`step_obstacle` blocks the only doorway to the east rooms.** It is below the
  `/scan` band, but `low_obstacles.py` now marks it, so Nav2 refuses goals such
  as (4.2, 3.2) instead of walking into it. See "Seeing the step".
- The simulated gripper is **not the SolidWorks one**: its jaws slide, see
  "The gripper, fixed".
- Odometry is **ground truth**, not estimated. Real odometry for a legged
  robot needs leg kinematics fused with the IMU.
---

# Gait smoothness

The walk used to lurch. The cause was in the foot trajectory, and it was
arithmetic rather than tuning.

A planted foot travels backwards at exactly body speed - that is what moves
the body forwards. The swing then has to return it to the front in a fraction
of the time: at duty 0.85 the stance lasts 1.36 s and the swing 0.24 s, so a
straight-line swing covers the same ground 5.7x faster, in the opposite
direction. The foot's velocity therefore jumped from +v to -5.7v at lift-off
and back at touchdown - a reversal of about 1.2 m/s, eight times per cycle.
The height profile was a half sine, which has its maximum vertical speed at
the ground, so each foot hit the floor at 0.79 m/s.

Both are now trajectories with matched end conditions: a quintic that imposes
the stance velocity and zero acceleration at BOTH ends of the swing, and a
cycloid for height, whose derivative is zero where it meets the ground.

| over one cycle | before | after |
|---|---|---|
| velocity jump at a handover | 0.450 m/s | 0 |
| peak foot acceleration | 56,250 m/sÂ² | 16.2 m/sÂ² |
| touchdown vertical speed | 0.785 m/s | 0 |
| foot speed vs ground at touchdown | +0.72 m/s | âˆ’0.180 = ground speed |

That last row is the one that matters most: the foot now arrives already
travelling backwards at exactly ground speed, so touchdown transfers no
momentum and there is nothing to scuff against.

In navigation, on the same two goals and the same world:

| goal | before | after |
|---|---|---|
| (2.0, âˆ’3.5) | 57 s, roll to Â±0.10 | 96 s, roll to Â±0.036 |
| (4.2, 3.2), two doorways | 120 s, roll to Â±0.13 | **84 s**, roll to Â±0.097 |

both with zero recoveries and zero falls.

## Duty is support, not smoothness

Lowering duty from 0.85 to 0.80 looks like a free gentleness win - a 0.32 s
swing instead of 0.24 s. It is not. A crawl with 0.25 phase offsets needs duty
above 0.75 or two feet are airborne at once, so 0.80 spends most of the static
stability margin, and the robot fell mid-turn at a doorway, rolling to
âˆ’0.77 rad, having been reliable at 0.85. The smoothness here comes from the
SHAPE of the swing, not its duration. It is back at 0.85 and still smooth.

## Attitude feedback: tried, measured, left off

The gait is open loop - it works out where feet belong relative to the body and
never asks which way up the body is - so it cannot recover from a disturbance.
Three ways of closing that loop were tried and none of them earned its place:

1. **A PD on each foot's height**, pushing down on the side that is high.
   Steadied the body most of all, and cut travel to about a third while veering
   twenty times as much.
2. **A rigid rotation of all four foot targets** by the negative of the tilt.
   Fell over while standing still, peak roll rate 14.7 rad/s. Rotating about
   the body origin swings the feet horizontally by body height times angle -
   3.8 cm at 0.1 rad - dragging every planted foot sideways. Rotating about the
   foot plane instead avoids that and then reduces to case 1.
3. **Shifting the trunk over the stance**, which disturbs no contact at all.
   Mildly worse in travel, either sign.

The common cause is that these legs are position controlled at kp 5000: a
commanded height change is not a push, it is a jack, so any correction routed
through a planted foot's height makes it slip rather than grip. Real
quadrupeds do this with force control, where the leg yields. Nothing here
yields. The next thing to try is an effort interface, not another way of
commanding position into a stiff one.

It is all still in `gait_controller.py`, switchable, and off:
`gait.balance:=true`. Every parameter the gait declares can be overridden the
same way - `gait.body_height:=0.40`, `gait.balance_kp_roll:=0.2` - without
editing or rebuilding anything.

**Caveat on all of the above.** Two runs of the IDENTICAL configuration
differed by 1.4 m of travel, a factor of two in roll rate, and 0.48 rad of
heading. That spread is as wide as most of the differences between the
variants, so one run each cannot rank them, and the table in the source says
so. What survives that spread is the trajectory arithmetic, which is not a
measurement at all, and the two effects large enough to be unambiguous: the
rigid rotation is unstable, and the per-foot PD really does trade travel for
steadiness.

## Slip compensation does not work

The robot delivers about 72% of commanded forward speed, because a planted
foot does not grip perfectly. Scaling the commanded stride up by 1.35 to
compensate cut travel from 4.64 m to 2.12 m: the contact is already at its
limit, so a longer stride buys more slipping rather than more ground. The
honest fix for the shortfall is the other direction - tell Nav2 what the robot
actually does.

## Two traps that cost several runs

**The ROS 2 daemon caches discovery.** `kill -9` across two dozen nodes leaves
that cache describing a world that no longer exists, and the CLI then talks to
nothing - silently. `ros2 topic pub /cmd_vel` reached no subscriber at all, so
the robot stood still through an entire walk test and read as 0.011 m/s, which
looks exactly like a locomotion failure. `ros2 topic echo` returned no samples
either. Any script that kills nodes must restart the daemon afterwards:

    ros2 daemon stop; sleep 2; ros2 daemon start

**Send goals through the action, not the topic.** A `/goal_pose` publish is
fire-and-forget: if `bt_navigator` is not listening yet the message is dropped
in silence, and the run looks like a robot refusing to walk - no "Begin
navigating", no error, a pose that never changes. `ros2 action send_goal
/navigate_to_pose` reports whether the goal was accepted and how it finished.
Waiting on `ros2 lifecycle get` is not a substitute: it reported both servers
active three seconds after Nav2 launched, which cannot be true. Wait for
`navigate_to_pose` to appear in `ros2 action list`.

Also kill leftover `ros2 action send_goal` processes between runs. One
survived into a later test and the stack serviced a goal that run never sent.

## The walls were in the test

Every "36 s forward walk" figure from here up, and the tables in the next two
sections, was taken in a world with something in the way. In `office.world` a
wall end stands at x = 2.43 for y > 0.4, so the nose meets it after about 2 m
if the robot drifts slightly left. `flat_ground.world` is not flat: a 10 cm
step spans x = 1.5 to 2.5. Some runs walked into these and some missed them.
That may be much of the "same configuration, factor of two apart" spread.
Treat those tables as rough, and use the open-floor table under "The walk from
the video" to compare gaits.

## Trot, retested

A Boston Dynamics Spot, and a real B2 at speed, TROT: diagonal pairs move
together, two feet down at a time, and the body glides without the sway. That
is the gait that looks smooth in a video. This robot CRAWLS - one foot at a
time, planted 85% of the cycle, with a deliberate side-to-side sway to keep the
centre of mass inside the triangle of the three feet still down. The sway is
the rocking, and it is the price of being statically stable at every instant.

The trot was retested after the trajectory fix, because the earlier verdict
was reached while the feet were still slamming down at 0.79 m/s - and a trot
is far less forgiving of that than a crawl, having no third foot to absorb it.
Same 36 s forward walk:

| gait | travel | roll rms | roll peak | pitch peak | yaw peak |
|---|---|---|---|---|---|
| crawl, 1.6 s (one run) | 3.24 m | 0.439 | 2.162 | 1.870 | 2.446 |
| trot, 1.6 s | 1.25 m | 0.603 | 1.237 | 0.680 | 0.644 |
| trot, 0.7 s, 6 cm step | 1.04 m | 0.624 | 1.109 | 0.826 | 0.636 |

It no longer falls over, which it always used to, and it has the gentlest
peaks of anything measured here - half the crawl's peak roll, a quarter of its
peak yaw. It also barely travels: about a metre where the crawl manages three
to four.

The reason is the same one that defeated the balance controller. In a trot two
feet carry the whole robot, so the load on each is doubled and has to be shared
between them. Position-controlled legs cannot share a load - they hold an
angle and whatever force that takes - so the body settles onto the loaded
diagonal, the planted feet stop tracking the ground properly, and the stride
goes into rocking rather than translating.

Both results point the same way: a trot needs load sharing, and disturbance
recovery needs compliance. Both are force control. Available meanwhile as
`gait.gait:=trot`. (Later: with torque control the trot became the default.)

## Torque control: the legs as springs

The section above ends by saying the trot and the balance controller both need
force control. They do, and they now have it.

    ros2 launch unitree_b2_bringup gazebo.launch.py legs_controller:=effort
    ros2 launch unitree_b2_bringup gazebo.launch.py legs_controller:=effort \
        gait.gait:=trot gait.gait_period:=0.7 gait.step_height:=0.06

`legs_controller:=effort` swaps `leg_position_controller` for
`joint_group_effort_controller` and puts `gait_controller.py` into impedance
mode, where the twelve numbers it publishes are torques rather than angles. The
law, per joint:

    tau = kp*(q_des - q) + kd*(qd_des - qd) + tau_ff

The PD half is a spring and damper to the commanded angle, at kp 600 Nm/rad
against the position interface's 5000 - so the leg gives when it is pushed
instead of refusing. The feedforward half is what holds the robot up: the leg's
own gravity, plus, for a planted foot, its share of the 666 N body weight,
converted to joint torque through `-J^T f`. Because the load is fed forward,
the spring does not have to carry it, and stiffness stops being tied to load
capacity. That decoupling is the whole point.

And the share is where the load sharing lives. A planted foot is **told** to
take `body_weight / (feet on the ground)`. In a trot that is each of two feet
being assigned half the robot, which is a thing position control has no way to
say - it can only command an angle and let the contact work out the force.

### Measured

36 s forward walk, office.world, 0.18 m/s commanded, same test as everything
else here.

| legs | gait | travel | roll rms | roll peak | pitch peak | yaw peak | falls |
|---|---|---|---|---|---|---|---|
| position | crawl | 2.07-5.48 m | 0.50 | 2.167 | 1.577 | 1.972 | 0 |
| position | trot 0.7 s | 1.04 m | 0.624 | 1.109 | 0.826 | 0.636 | 0 |
| **effort** | crawl (one run) | 2.57 m | 0.526 | 1.435 | 0.839 | 0.822 | 0 |
| **effort** | **trot 0.7 s** | **2.58-2.66 m** | **0.34** | **0.689** | **0.480** | **0.570** | **0** |

The trot is the result worth having. It travels 2.6 m where position control
managed 1.04, and it is the smoothest thing measured here by a wide margin:
peak pitch 0.48 rad/s against the position crawl's 1.58, peak yaw 0.57 against
1.97. That is the gliding quality a real machine has, and it came from giving
the diagonal a way to share the load rather than from any change to the
footfall pattern.

An earlier version claimed this trot was "far more repeatable" than position
control. That compared two trot runs with position runs of differing
configurations, some of which may have hit a wall. It is withdrawn.

The cost is speed: on an open floor 0.106 m/s delivered against 0.18
commanded, where the position crawl manages about 0.18. **So the default stayed position
control at the time**; it is effort now, see "The diagonal trot". Nav2 is configured for 0.18 m/s in `nav2_params.yaml` and decides
the robot is stuck when it cannot keep up, so running navigation on the effort
interface means lowering `max_vel_x` and `max_velocity` to match first.

### Three things that had to be fixed first, none of them the control law

**One command interface per joint, not three.** The leg joints used to declare
`effort`, `position` and `velocity` together, on the theory that an unclaimed
interface costs nothing. Under gazebo_ros2_control 0.4.x it does not: the
plugin builds a position PID for every joint that declares a position interface
and then has to switch that joint to effort when an effort controller claims
it. That switch kills the simulator -

    [joint_group_effort_controller]: configure successful
    terminate called after throwing an instance of 'std::runtime_error'
      what():  Error in state! Internal state_handle is NULL.

\- so the visible symptom is not a controller fault. (This was seen once, and
earlier runs with all three interfaces activated fine, so the PID-switch
explanation is a hypothesis.) It is a spawner timing out
three times against a controller manager that no longer exists, and a robot
that never stands. `legs_iface` in the xacro now emits exactly the interface the
active controller will claim.

**The robot starts almost weightless.** Until the leg controller activates nothing
holds the legs, and in effort mode the robot folded and fell before the gait
had sent a torque. Spawning the leg controller first seemed to fix it, but only
with the Gazebo window open: headless, 6 runs out of 6 fell. Now the world
loads with gravity at 0.3 m/s2 and `gz physics` restores it once the leg
controller is active. Until then the gait holds a latched pose on its springs
alone, and it ramps the 666 N of weight support in as it stands up. An earlier
version applied that support while gravity was still off, which launched the
robot 0.3-0.4 m and dropped one on its side.
`zero_g_start:=false` restores the old behaviour.

**The gains had to be measured.** One 36 s crawl each:

| kp hip/thigh/calf | travel | calf tracking error | falls |
|---|---|---|---|
| 400 / 220 / 220 | 1.23 m | 0.143 rad | 0 |
| 800 / 600 / 600 | 2.57 m | 0.048 rad | 0 |
| 1600 / 1200 / 1200 | 0.28 m | - | 1 |

Both ends fail for the reason this exercise is about. Too soft and the leg
cannot track its own swing: at kp 220 the calf's natural period is 0.17 s
against a 0.24 s swing, so it is still catching up when the foot is due to
land, and a foot 5 cm off a 24 cm stride does not push the body the distance the
gait thinks it does. Too stiff and it is a position controller again - the leg
stops yielding, a planted foot gets jacked instead of loaded, and it went over.
`gait.imp_report:=3.0` prints the tracking error and mean torque per joint
type, which is the number that explains a torque-controlled gait.

### The balance loop, for the fourth time

Force control gave the trot what it needed. It did not rescue the attitude
controller.

Retesting the body-shift variant on the effort interface: it still fell, roll
0.774. Compliance was never its limitation.

So a fourth variant was written, and it is the one that only a torque interface
can express - redistribute the **vertical load** between the planted feet, so
the feet on the side that is dropping press harder. No foot moves; the
correction rides on the same feedforward that holds the robot up, so it costs
nothing in tracking and cannot fight the gait's geometry. It is what a real
quadruped does. Two runs of the crawl:

| gains | result | travel |
|---|---|---|
| kp 2.5, kd 0.25 | fell, roll -0.876 | 0.10 m |
| kp 1.2, kd 0.04 | fell, roll +0.857, heading 1.53 rad off | 1.80 m |

against 2.57 m and no fall with the loop open. The second set is gentle enough
that this is not simply too much gain, and the heading error says what goes
wrong: in a crawl the three planted feet make a triangle with an edge through
the body centre, and changing a foot's load also changes the **friction**
available there. Press lighter to correct a lean and that foot starts to slide,
which is a yaw.

All four variants are off by default. `gait.balance:=true` with
`gait.balance_mode:=shift|force` runs them; `force` needs
`control_mode:=impedance` and says so rather than silently doing nothing.

### Checking the mechanics without the simulator

`leg_jacobian` and `leg_gravity` are differentiated by hand, so both are
checked against the forward kinematics at node start, alongside the IK
round trip:

    IK/FK round trip agrees to 1.11e-16 m
    Jacobian agrees with the FK to 5.64e-11

A wrong Jacobian column does not fail visibly - the robot stands, slightly
crouched, and the stiffness term quietly makes up the difference - so it is
worth the twelve microseconds. The same check runs off-line in
`imp_check.py`, which also prints the feedforward torques per stance: 44.9 Nm
at the knee with four feet down, 60.4 with three, 91.6 with two, none of them
near the 200/200/320 Nm ceilings. The 44.9 agrees with the 40 Nm the position
PID was independently measured to be using, which is the cross-check that
matters.

## The diagonal trot, now the default

    ros2 launch unitree_b2_bringup navigation.launch.py

No gait options needed: this starts torque-controlled legs
(`legs_controller:=effort`) and `gait.gait:=trot`, two diagonal feet at a time.
Each gait brings its own cycle time, step height and tuning, so
`gait.gait:=walk` or `gait.gait:=crawl` is enough to change it.
`gazebo.launch.py` on its own still starts the trajectory controller, with no
gait; add `legs_controller:=effort` to walk there.

The first navigation runs with the trot reached the goal point and then could not
turn to the goal heading, so Nav2 never finished. The hip-roll joints have 32 Nm
of dry friction, and the trot's small sideways steps barely overcame it.
`gait.imp_fric` (0.9 for the trot) adds that friction back as torque in the
direction the joint should move. Open floor, one 25 s run each:

| command | before | with `imp_fric` 0.9 |
|---|---|---|
| turn on the spot, 0.3 rad/s | 0.128 rad/s | 0.307 rad/s |
| forward 0.15 m/s, turn 0.2 rad/s | 0.078 m/s, 0.060 rad/s | 0.107 m/s, 0.256 rad/s |
| forward 0.18 m/s | 0.109 m/s | 0.113 m/s |

`gait.turn_slip` is -0.09 for the trot (chosen between runs at 0 and -0.15): with
the friction compensated the body slides inwards in a turn. Walk and crawl keep
their old values.

Navigation with the final defaults, headless:

| route | result |
|---|---|
| (2.0, -3.5) | reached 2 of 2, 53 s sim |
| detour round the step (see "Seeing the step") | reached 4 of 4, 78-87 s sim, 0.09-0.13 m clear |

No falls, tilt at most 0.15 rad. One further launch died in the start-up
`gzserver` segfault and is not counted. The trot passes the step closer than the
walk does (0.25-0.39 m), and still delivers only about 60% of the commanded
forward speed.

## The walk from the video

    ros2 launch unitree_b2_bringup gazebo.launch.py legs_controller:=effort gait.gait:=walk

`gait.gait:=walk` copies the footfall of a Boston Dynamics Spot in
https://www.youtube.com/watch?v=f0IcmHEV0Yk, read frame by frame at 8.5-10 s
and 32.4-35.5 s. One foot lifts at a time, RR -> FR -> RL -> FL, so each rear
foot is followed by the front foot on the SAME side. The old `crawl` follows it
with the front foot diagonally opposite. Lifts are about 0.41 s apart with
about 0.28 s in the air, giving a 1.6 s cycle at duty 0.83. Frames were 1/15 s
apart, so timings are good to about 0.07 s.

What was matched is order and timing. Step height, stride length, walking
speed and body motion were not measured from the video. The step height is
still this robot's own 8 cm.

On paper, with this robot's sway, the worst static margin is 39 mm for the
walk and 1 mm for the crawl.

36 s at 0.18 m/s on an OPEN floor (`flat_ground` with its step removed). Rates
in rad/s, tilt and heading in rad:

| legs | gait | runs | travel | roll rate rms | pitch rate rms | peak tilt | heading change |
|---|---|---|---|---|---|---|---|
| effort | **walk** | 8 | 4.53-4.79 m | 0.50-0.62 | 0.22-0.25 | 0.16-0.18 | 0.01-0.06 |
| effort | walk, `imp_distribute` | 3 | 3.98-4.04 m | 0.51-0.59 | 0.29-0.32 | 0.18-0.20 | 0.01-0.23 |
| effort | trot 0.7 s, 6 cm | 2 | 3.80-3.84 m | 0.35 | 0.13 | 0.08 | 0.06-0.07 |
| position | walk | 2 | 3.01-3.17 m | 0.62-0.71 | 0.24 | 0.17-0.18 | 0.77-0.84 |
| position | crawl | 3 | 6.44-6.92 m | 0.65-0.76 | 0.39 | 0.11-0.12 | 0.01-0.29 |

No falls. In all eleven effort walks every rear step was followed by the same-side
front foot. Use the walk with `legs_controller:=effort`: under position control
it curves away. The trot is still the smoothest gait here, but it is not what
the video shows.

### Under navigation

    ros2 launch unitree_b2_bringup navigation.launch.py gait.gait:=walk

In position mode the walk fell in both of its attempts at (4.2, 3.2). The
original behaviour is `legs_controller:=group_position gait.gait:=crawl`.

| goal | gait | result |
|---|---|---|
| (2.0, -3.5) | effort walk | reached 2 of 2, 113 and 135 s |
| (4.2, 3.2) | effort walk | 0 of 1, stuck at the step |
| (4.2, 3.2) | position crawl | 1 of 2, the other stuck at the step |
| (4.2, 3.2), step removed | effort walk | 1 reached in 182 s, 1 was 0.4 m short at the 240 s limit |

This table is from before `low_obstacles.py`; see the next section for now.

No falls in these runs. Two further goals were never accepted by Nav2 and are
not counted. The step (x 3.0-4.2, y -2 to 0) is 10 cm high, the feet lift
8 cm, and `/scan` cannot see it, so Nav2 drives the robot into it. The earlier
note that it is "meant to be walked over" does not hold. The walk delivers
about 0.13 m/s, while Nav2 is still configured for 0.18.

## Seeing the step

`low_obstacles.py` reads the full LiDAR cloud, moves it into the level odom
frame and remembers every 5 cm cell with something 5-50 cm high in it. Both
costmaps draw it as `low_obstacle_layer`. `low_obstacles:=false` turns it off.

Measured with the walk (`gait.gait:=walk`), headless. "Detour" is a copy of
`office.world` with the step moved to (0, 2.3), between the robot and a goal at
(0, 4.6), with open floor on both sides:

| route | result |
|---|---|
| detour, detection on | reached 3 of 3, 112-146 s sim, 0.25-0.39 m clear of the step |
| detour, detection off (one run, before the gait fix below) | stuck against the step |
| (2.0, -3.5) | reached 2 of 2, 68 and 94 s sim |
| (4.2, 3.2) | refused, no path; robot stops well clear of the step |

No falls. The last row is the building, not the planner: the gap between the
step and the wall is 0.42 m, 0.58 m at the corner, and the robot is 0.46 m wide.

Start-up is not fully reliable. Of 29 logged launches, run two to four at a
time, `gzserver` segfaulted while loading in 2, and in 1 more SLAM never
published. Relaunch if the robot does not move.

Three faults had to be found on the way:

- **The costmap erased the step as the robot reached it.** A costmap layer clears
  whatever lies under the robot's outline unless
  `footprint_clearing_enabled: false`.
- **The planner hugged the step.** The global inflation is now 1.2 m wide and
  gentle, so paths take the middle of the free space.
- **The gait slid sideways under Nav2, 45 cm in 1.3 m.** Nav2 steers on the body
  pose, which sways with each step, so it flipped the turn command 2-5 times a
  second, and each flip scrubbed the planted feet. `gait.cmd_tau` (0.8 s) smooths
  the command; `gait.turn_slip` (0.09 m) cancels an outward slide in turns. Both
  act in effort mode only. With neither, the detour was reached 2 times in
  5; with `turn_slip` alone, 0 in 5; with both, every run that got moving.

The detector assumes a flat floor and exact attitude, which the simulator gives.
On the real robot 1 degree of attitude error is 7 cm of height at 4 m, so
`max_range` (6 m) would have to come down.

---

# Pick and place

    ros2 launch unitree_b2_bringup pick_place.launch.py auto:=true

Everything `navigation.launch.py` does, plus two tables, a red box,
`object_detector.py` and `pick_place.py`. Without `auto:=true` it waits for your
own goals: the first facing the red box, the second facing the green table.

The mission follows Nav2 instead of replacing it. When a goal is reached, it
looks for the object (or the table, if the hand is full), walks up BESIDE it and
uses the arm. Beside, because the arm stands on the rear deck and reaches only
about 12 cm past the nose. After letting go, the side camera has to see the box
standing on the table before it reports `PLACED`.

## Results

| test | result |
|---|---|
| automatic goals | 5 of 5 delivered, box within 2 cm of the table centre in the 4 measured runs |
| goals sent by hand | 1 of 1 complete run delivered; 2 earlier runs hit the test's time limit while putting the box down |

## What had to be fixed

- **A round can turned in the gripper.** Flat jaws touch a cylinder along one
  line, and it crept round by about 0.6 degrees a second while walking. Stiffer
  contacts did not help, nor did Gazebo's own `<gripper>` grasp lock. The object
  is now a square box.
- **The box wedged by its corners** when it stood askew. With its friction at
  0.4 instead of 1.5, the closing jaws swing it flat.
- **It toppled when let go**, because a long walk leaves it up to 10 degrees
  askew. The grip is now loosened a little and the box pressed down until it
  stands flat, and only then released.
- **It reported success with the object on the floor.** Hence the camera check.
- **Docking hunted until its timeout**, because the tolerance was tighter than
  the body's own sway. It now settles within 3.5 cm and accepts up to 5.5 cm.
