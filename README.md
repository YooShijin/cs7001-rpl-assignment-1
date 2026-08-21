# Assignment 1

**Course:** CS7001: Robot Perception and Learning

**Semester:** Autumn 2026

**Due date:** 4th September, 2026 (11:59 PM)

**Total marks:** 10

## Description

A TurtleBot3 Burger drives through a house environment in Gazebo with **20 ArUco markers** fixed to
the walls at known positions. Its forward-facing camera detects an ArUco marker and converts into
a **range and bearing** observation. The robot's wheel odometry is noisy and it drifts from the ground truth 
trajectory the longer the robot drives.

Your task is to implement an **Extended Kalman Filter** that fuses the two: odometry
tells you how you *predict* you moved, the observations from the markers give you a *correction*, and
the filter combines them into an estimate better than either one.

You will see three trajectories in RViz - **red** ground truth, **blue** dead reckoning
(odometry alone), and **green** your EKF estimate. 
If your filter is performing as expected, the blue line (odometry/dead-reckoning) will drift away from red (ground truth),
while green (EKF estimate) stays close to the ground truth.

You need to edit **ONLY one file**: `src/ekf_assignment/scripts/ekf_localization.py`. Everything
else - the Gazebo world, the camera, the marker detector, the ROS connections, the evaluation
scripts - is provided and you should not need to modify it.

Read this whole page before starting. Detailed requirements are in
[Tasks](#tasks); this section only sets up the problem.

## Learning Objectives

By the end of this assignment you should be able to:

- Derive and implement the **odometry motion model**, and explain why it needs an
  inverse form as well as a forward one.
- Implement an **observation model** for a range-bearing sensor and understand how the
  measurement relates to the state. 
- Implement the **prediction** and **correction** steps of an EKF and explain what each
  does to the mean and the covariance.
- **Quantify** localization accuracy against ground truth, and present it with figures
  and a written discussion.
- Explain how the filter behaves when landmarks become **unavailable**.

## Prerequisites

- **Concepts:** Lecture on recursive state estimation, the Kalman filter (EKF variant).
- **Prior labs:** Assignment 0 (environment setup) must be complete: you will need a
  working course Docker container. 
- **Programming:** Python 3.10 with `numpy`. Familiarity with ROS 2 topics and launch
  files is helpful but the commands you need are given below.

You do **not** need to install Python packages yourself. Everything runs inside the
course container, which already has `numpy`, `matplotlib` and OpenCV.

## Setup

**You edit files on your own machine. You run every command inside the container.**

Nothing is copied between the two. The folder you clone on your laptop is *bind-mounted*
into the container, which means both sides are looking at the same files on disk. Save a
file in VS Code on your laptop and the container sees the change immediately - no syncing,
no rebuilding the image, no copying files in.

So, throughout this assignment:

| do this | where |
|---|---|
| Edit `ekf_localization.py` | **your laptop**, in VS Code |
| `colcon build`, `ros2 launch`, `ros2 run`, teleop, recording | **inside the container** |
| `git add` / `commit` / `push` | **your laptop** |

The simulator's GUI appears in your **browser**, not as a desktop window.

**1. Use the container from Assignment 0**

You already built it in Assignment 0. Do not build it again - start the same one.

**2. Clone your repository into the container's workspace folder**

```bash
cd ~/CS7001-docker-setup/workspace
git clone <forked_repository_url> cs7001-rpl-assignment-1
```

The location is not optional. `CS7001-docker-setup/workspace` is the one folder the
container mounts, at `/home/ros/ws`. Clone anywhere else and the assignment is invisible
inside the container.

The trailing `cs7001-rpl-assignment-1` names the folder, so every path in this document
works for you as written. After cloning:

* on your laptop: `~/CS7001-docker-setup/workspace/cs7001-rpl-assignment-1`
* inside the container: `/home/ros/ws/cs7001-rpl-assignment-1`

Those are the **same files**. Open the laptop path in VS Code and leave it open - that is
where all your editing happens.

**3. Start the container**

```bash
cd ~/CS7001-docker-setup
docker compose up -d
docker ps        # expect: ros2-humble-tb3   Up ... (healthy)
```

Open **<http://localhost:6080/vnc.html>**, password `turtlebot3`. This is where Gazebo and
RViz will appear.

**4. Install the packages this assignment needs**

The image does not ship these. Run this **inside the container**:

```bash
docker exec -it ros2-humble-tb3 bash
sudo apt update
sudo apt install -y python3-matplotlib python3-opencv python3-yaml \
                    ros-humble-plotjuggler-ros
```

`matplotlib` is not optional - `ekf_localization.py`, the file you edit, imports it at the
top, so without it nothing runs at all. `plotjuggler` is only needed for Task 6's plots.

> ⚠️ **Stop the container, never `down` it.** These packages are installed *inside the
> container*, not in your mounted folder, so `docker compose down` deletes them along with
> the container. Use `docker compose stop` and `docker compose start` instead and they
> persist indefinitely. If you do run `down` by accident, just repeat the `apt install`.

**5. Build, inside the container**

```bash
cd /home/ros/ws/cs7001-rpl-assignment-1
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

Expect `Summary: 3 packages finished`.

`--symlink-install` is why editing on your laptop works: the build links to your source
files rather than copying them, so a saved edit takes effect without rebuilding. You only
need to re-run `colcon build` if you add a new file.

**6. Check it runs**

```bash
ros2 launch ekf_assignment ekf_demo.launch.py
```

Gazebo and RViz appear in the browser tab after ~60 s. Nothing will be localizing yet - that
is what you are about to implement.

You will also see one node fail, and it is expected:

```
[ERROR] [ekf_node.py-8]: process has died ...
NameError: name 'rot1' is not defined
```

`ekf_node` runs your filter, and none of it is written yet, so it exits. Gazebo, the camera
and the marker detector keep running regardless, which is why markers are still detected.

The exact error changes as you work: it names whichever function you have not finished yet,
so it moves from Task 1 to Task 3 to Task 4 as you go. It stops appearing once Task 5 is
done.

## Tasks

Tasks 1-5 are code. You implement functions in `ekf_localization.py` and run each one on
its own, offline, with no simulator:

```bash
cd /home/ros/ws/cs7001-rpl-assignment-1/src/ekf_assignment
python3 scripts/ekf_localization.py --task <N>
```

Tasks 6 and 7 have offline modes too - `--task 6` and `--task 7` - which is where the
numbers for your report come from. They are described in their own sections below.

Every task that draws a figure accepts **`--save DIR`**, which writes the figures to that
directory as PNGs instead of opening a window. Use it for the plots in your report:

```bash
python3 scripts/ekf_localization.py --task 2 --save ../../submission/figures
```

### How to check your work

Each of Tasks 1-5 ends with a **self-check**: run the command, compare what you get
against what is listed, move on only when it matches. Self-checks are for you to 
check if the implementation is correct. It's recommended to check each task before you 
move on to the next as its easier to find any mistakes.

### Commit after every task

**Commit and push once each task's self-check passes.** Your commit history is how we
track progress, so one commit per task, with the task number in the message:

```bash
git add src/ekf_assignment/scripts/ekf_localization.py
git commit -m "Task 3: EKF prediction step"
git push
```

Run these on your **host machine**, in
`~/CS7001-docker-setup/workspace/cs7001-rpl-assignment-1` - git is not set up inside the
container. One commit per task by the end. Do not squash them into one at the
end: the point is the sequence.

### Task 1: Motion model and inverse motion model *[1 mark]*

Implement the **odometry motion model** `p(x_t | u_t, x_{t-1})` - the probability that
the robot ended up at a given pose, given what the odometry reported. You need to complete the following functions:

- `inverse_motion_model(pose_prev, pose)` - recover the relative motion
  `(δ_rot1, δ_trans, δ_rot2)` between two poses.
- `motion_model(...)` - the probability density of a hypothesised pose, given the
  odometry reading and the noise parameters `alpha`.

Write the inverse first. The forward model calls it **twice**: once on the odometry pair
to get the motion that was *measured*, once on `(x_{t-1}, x_t)` to get the motion being
*hypothesised*, then compares the two.

**Self-check.** `--task 1` moves the robot from `[0,0,0]` to `[4,3,0]`, a 3-4-5 triangle:

```
inverse_motion_model([0,0,0] -> [4,3,0])
     rot1=+0.6435  trans=5.0000  rot2=-0.6435
```

`trans` must be exactly **5**, and `rot1` must be the negative of `rot2` - the robot turns
to face the goal, drives straight, then turns back to its original heading. It also plots
the posterior belief as a cloud of probable poses. Add `--fast` for a coarser, quicker plot.

### Task 2: Observation model and likelihood field *[1 mark]*

Implement the sensor model `p(z | x, m)` - how likely a measurement is, given a robot pose
and a marker at a known position. Then evaluate it at every point on a grid to get a
**likelihood field**: a map of where the robot could be, given what it just saw.

- `landmark_observation_model(...)` - the density of a single **range** measurement.
- `observation_likelihood(...)` - that model evaluated at every cell, normalised.
- `joint_observation_likelihood(...)` - several independent measurements combined.
- `landmark_observation_model_rb(...)` - the density of a **range and bearing**
  measurement. This is the same model your EKF correction step will use in Task 4, so it
  is worth getting the two consistent.

**Self-check.** `--task 2` prints the density at the true range and again 5 cm away from it -
expect the density to drop by roughly **100×**, since being 5 cm wrong is very unlikely
for this sensor.

It then opens **one figure containing four plots, side by side**. Each plot is the
likelihood field over the real map: bright means "the robot could be here", dark means "it
could not". The white star is the robot's true position, and red squares are the markers
used. Left to right, you should see:

1. **One marker, range only** - a bright **ring** around that marker. Knowing only the
   distance, the robot could be anywhere on a circle. The star sits somewhere on it.
2. **Two markers, range only** - **two bright spots**, where the two rings cross. The
   ambiguity is down to two possibilities, and one of them is wrong.
3. **Three markers, range only** - **one bright spot**, at the star.
4. **One marker, range *and* bearing** - **one bright spot**, from a single marker.

Compare the last two: **bearing gets you from one marker what range needed three markers
for.** That is why each observation in this assignment carries both, and why the robot's
heading has to be part of the filter's state - a bearing is meaningless unless you know
which way the robot is facing.

If a single marker gives you a spot instead of a ring, or the whole field is uniformly
bright, the model is wrong.

### Record your dataset

Tasks 3, 4 and 5 run on a recording **you** make. Nothing is provided, so do this before
Task 3. You do not need any working code yet: the recorder listens to the simulator, not to
your filter.

This takes **three terminals**: one for the simulator, one to drive, one to record. Every
one of them needs the two `source` lines - a fresh terminal knows nothing about ROS or
about this workspace until you source them.

**1. The simulator.** If it is not already up from Setup step 6:

```bash
source /opt/ros/humble/setup.bash
source /home/ros/ws/cs7001-rpl-assignment-1/install/setup.bash
ros2 launch ekf_assignment ekf_demo.launch.py
```

Leave it running and wait for Gazebo and RViz to appear in the browser.

**2. Driving.** Use the terminal *inside* the noVNC desktop, not `docker exec`:

```bash
source /opt/ros/humble/setup.bash
source /home/ros/ws/cs7001-rpl-assignment-1/install/setup.bash
export TURTLEBOT3_MODEL=burger
ros2 run turtlebot3_teleop teleop_keyboard --ros-args -p use_sim_time:=true
```

We recommend a linear velocity of around **0.16 m/s**, turn around **0.5 rad/s**, ease off in doorways, and **do
not drive into walls**. Drive one continuous run - do not stop and restart the recorder mid-drive, as that leaves a gap the filter cannot account for.

**The route.** The floor of each room carries a letter. Drive this sequence:

```
B - A - F - A - B - G - D - E - D - C
```

You start in **B**, and you pass back through **A** and **B** on the way out, and through
**D** twice - that is intended, not a typo. Following this route matters: it is the one the
marker coverage was checked against, and Task 7 depends on you passing through **F**.

**3. Recording the dataset.** Start this just before you start driving:

```bash
source /opt/ros/humble/setup.bash
source /home/ros/ws/cs7001-rpl-assignment-1/install/setup.bash
cd /home/ros/ws/cs7001-rpl-assignment-1/src/ekf_assignment
ros2 run ekf_assignment record_dataset.py --out data/my_run.p
```

**Check the recording before you move on.** The recorder prints the distance driven and
the marker ids it has seen. A usable recording must have:

| check | required | checked for you? | why |
|---|---|---|---|
| **all 20 marker ids seen** (0-19) | 20 of 20 | yes | Task 4 corrects against them; a missing id is a marker you never looked at |
| **the full route completed** | 30 m+ | yes | short runs do not drift enough for the comparison to be visible |
| **room F visited** | on the route | indirectly | Task 7 blocks room F's markers, ids 7, 11 and 16. They are part of the 20, so the id check above catches a missed room F |
| **one continuous run** | 1 run | **no** | nothing detects a restart, so this one is on you - see below |

The first two are **enforced**: Tasks 3-7 refuse a recording that does not meet them, and
tell you what is missing. That is deliberate, because on a sparse recording a *correct*
filter can score worse than dead reckoning, and you would have no way to tell it was the
data rather than your code.

Nothing checks that the run is **continuous**, though. A stopped and restarted recorder is
accepted silently and will quietly give you bad results, so take care over that one
yourself.

Things that will ruin a recording:

* **Driving into a wall.** Contact makes the wheels slip, so odometry reports motion that
  did not happen. Ease off in doorways and take corners wide.
* **Stopping and restarting the recorder mid-drive.** That leaves a gap the filter cannot
  account for, and the run is unusable. One continuous recording.
* **Driving too fast.** Around 0.16 m/s and 0.5 rad/s. Faster and the camera sees each
  marker for too few frames.
* **Parking against a wall while the recorder runs.** Resting contact can make the
  simulator push the robot slowly while the wheels report nothing.

If a recording fails any of the checks above, record another one. Keep the good one as
`data/my_run.p`: Tasks 3, 4 and 5 default to that filename, so they need no `--dataset`
flag. Task 6 records a second dataset during its live drive, and Tasks 6 and 7 name that
one explicitly.

### Task 3: EKF prediction step *[1 mark]*

Implement `ekf_predict(mu, S, u, R)`: move the estimate forward using the odometry, and
compute the uncertainty to account for the noise in that odometry.

**Self-check.** `--task 3` prints `trace(S)`, a single number summarising how uncertain the
filter is, after each step. It must **grow** at every step, without exception. Prediction uses odometry alone, and using the odometry alone will result in the 
uncertainty increasing. If you don't observe this, check for errors in the Jacobian terms.

### Task 4: EKF correction step *[1 mark]*

Implement `ekf_correct(mu, S, z, Q, M, gate)`: for each marker the camera saw, work out
what measurement you *expected* from your current estimate, compare it to what was
*actually* measured, and pull the estimate towards agreement.

Each observation carries **range and bearing**, so the difference between expected and
actual has two components.

> 💡 **Bearing is an angle.** Wrap that component to `[-π, π]` before using it. Otherwise
> a marker just behind the robot produces a difference of nearly 2π.

An **innovation gate** is provided. It discards observations that disagree with the current
belief so wildly that they are more likely a misread marker than a real measurement. This is a measure to deal with outliers. 

**Self-check.** `--task 4` prints `trace(S)` after each predict and each correct. Correct
must make it **shrink** sharply - typically by an order of magnitude on the first correction.

### Task 5: EKF localization - the complete loop *[1 mark]*

Wire prediction and correction together into the recursive filter, inside
`run_ekf_localization`. For each step you must:

- get the control `u` from the odometry pair using your inverse motion model
- run the prediction step
- decide whether a correction is possible - the sensor timestep must be neither
  `FLAG_SENSOR_FAILURE` nor `FLAG_TIME_MISSMATCH`, and the observation must be non-empty
- run the correction step only when it is

Set the `corrected` flag as you go: the plotting below it colours each step by whether a
correction happened, so you can see at a glance where the filter was flying blind.

**Self-check.** `--task 5` runs the filter over your whole recording and prints
your error against ground truth, and dead reckoning's error for comparison. On a clean
recording a correct filter should be **at least 10x better than dead reckoning** in position,
stay in centimetres rather than metres, and show no single jump larger than 0.5 m.

The exact numbers depend on your recording, so there is no target to hit. The ratio is what
matters: if your filter is not clearly beating dead reckoning, it is not working.

If the individual steps passed their own self-checks but this is metres out, the wiring is
wrong - most often a correction being applied when it should have been skipped, or the
control being computed from the wrong pair of poses.

### Task 6: The full run, live *[2 marks]*

Now that the filter works, run the whole thing live and watch it localize.

**This needs a second drive.** The recording you made before Task 3 was captured without a
filter, which was fine then. The `/diag/*` diagnostics are different: they are computed from
your filter's output, so they only carry anything once your code works. Drive the route
again, this time with the filter running, and record the diagnostics as you go.

**Record both the dataset and the bag during this one drive.** Everything you submit should
describe the same run, so start `record_dataset.py` **and** `ros2 bag record` before you
begin driving. They are both just subscribers and run happily side by side. The dataset you
made before Task 3 stays where it is - Tasks 3 to 5 still use it - but the one you record
here is the one you submit, and the one the CSVs are built from.

- **(a)** *[1 mark]* Run the full stack live and drive the route with your filter running.
  In RViz, **red** is ground truth, **blue** is dead reckoning and **green** is your
  estimate. Green should track red while blue drifts away.
- **(b)** *[1 mark]* During that drive, record the dataset and the diagnostics bag, then
  produce the two trajectory CSVs from the dataset you just recorded.

Launch and drive exactly as you did for the recording: simulator in one terminal, teleop in
the noVNC one. You will need two more terminals for the recorders below, and every one of
them needs both `source` lines run first.

**Recording the dataset.** In one terminal, before you start driving:

```bash
source /opt/ros/humble/setup.bash
source /home/ros/ws/cs7001-rpl-assignment-1/install/setup.bash
cd /home/ros/ws/cs7001-rpl-assignment-1/src/ekf_assignment
ros2 run ekf_assignment record_dataset.py --out data/live_run.p
```

The same constraints apply as before: the full route, all 20 markers, one continuous run.

**Recording the diagnostics bag.** In another terminal, also before you start driving. The
eight `/diag/*` topics are recorded to a ROS 2 bag and replayed into PlotJuggler
**afterwards**, with the simulator shut down:

```bash
source /opt/ros/humble/setup.bash
source /home/ros/ws/cs7001-rpl-assignment-1/install/setup.bash
cd /home/ros/ws/cs7001-rpl-assignment-1
mkdir -p recordings
ros2 bag record -o recordings/diag_run1 \
  /diag/ekf_err_pos /diag/ekf_err_yaw_deg /diag/dr_err_pos /diag/dr_err_yaw_deg \
  /diag/clean_err_pos /diag/sqrt_trace_S /diag/markers_in_view /diag/corrected
```

> ⚠️ **Do not use `ros2 bag record -a`.** It includes the camera stream at roughly 800×
> the diagnostic traffic and will consume most of your CPU.

Stop the recording with `Ctrl-C` when your drive is finished.

**What the eight signals mean.** All eight are `std_msgs/Float32`:

| topic | meaning |
|---|---|
| `/diag/ekf_err_pos` | your EKF's position error against ground truth, in metres |
| `/diag/ekf_err_yaw_deg` | your EKF's heading error, in degrees |
| `/diag/dr_err_pos` | dead reckoning's position error - the baseline you are beating |
| `/diag/dr_err_yaw_deg` | dead reckoning's heading error |
| `/diag/clean_err_pos` | error of the *noise-free* odometry against ground truth. Should stay near zero for the whole drive; if it grows, something is wrong with the run itself, not your filter |
| `/diag/sqrt_trace_S` | how uncertain the filter believes it is. Grows during prediction, drops on correction |
| `/diag/markers_in_view` | how many markers the camera decoded this step |
| `/diag/corrected` | 1 if a correction was applied this step, 0 if the filter only predicted |

**Plotting the bag in PlotJuggler.** Shut the simulator down first, then load the bag
straight from the command line:

```bash
source /opt/ros/humble/setup.bash
cd /home/ros/ws/cs7001-rpl-assignment-1
ros2 run plotjuggler plotjuggler --nosplash -d recordings/diag_run1
```

Note it is `ros2 run plotjuggler plotjuggler` - `plotjuggler` on its own is not on the
`PATH`. The `-d` flag loads the bag directly; without it you would use **File → Open** and
select the bag folder. Tick all eight topics when it asks - they are tiny.

Then, in the GUI:

1. Drag a topic name from the list on the left onto the plot area. Drag more onto the *same*
   plot to overlay them, or right-click the canvas to split it into more plots.
2. The signals are published at **different rates** - roughly 10 Hz for `corrected` up to
   110 Hz for the dead-reckoning errors - so keep the x-axis as time and do not expect
   sample-for-sample alignment between curves.
3. The most useful pairings:
   * `ekf_err_pos` **with** `dr_err_pos` - your filter against the baseline, on one axis.
     This is the figure that shows the assignment working.
   * `sqrt_trace_S` **with** `corrected` - uncertainty rising while `corrected` is 0, then
     collapsing when it returns to 1.
   * `markers_in_view` **with** `ekf_err_pos` - error growing wherever no marker is visible.

Use **File → Save Layout** if you want to keep an arrangement for the Task 7 run, so you can
compare the two on identical axes.

**Evaluating, and the two CSVs.** With the simulator shut down:

```bash
cd /home/ros/ws/cs7001-rpl-assignment-1/src/ekf_assignment

# the error summary for your report
python3 scripts/ekf_localization.py --task 6 --dataset data/live_run.p

# the two CSVs and the EKF-vs-ground-truth plot, straight into submission/
python3 scripts/evaluate.py --dataset data/live_run.p \
        --csv ../../submission \
        --out ../../submission/figures/ekf_vs_groundtruth.png
```

`--task 6` prints mean, median and max position error against ground truth, and the same
for heading. Those are the numbers to quote in your report.

`evaluate.py --csv` writes **two separate CSVs** for your run:

| file | columns |
|---|---|
| `ground_truth.csv` | `step, distance_m, x, y, yaw_deg` |
| `ekf.csv` | the same, plus `err_pos_m, err_yaw_deg` |

> ⚠️ **Pass `--csv ../../submission`, not the default.** With no argument, `--csv` writes to
> `src/ekf_assignment/docs/`, and `.gitignore` excludes that folder. CSVs left there will
> never be committed and your submission will silently be missing them.

**Submit:** your dataset, both CSVs, the bag directory, and your plots. The bag lands in
`recordings/diag_run1` at the top of the repo, not in `submission/` - Submission
Instructions at the end of this page has the commands to collect everything at the end.

### Task 7: Localization under landmark degradation *[2 marks]*

The markers in **room F** have been made unreadable, as if they were removed or damaged.
The robot must cross the room on dead reckoning alone and then re-converge when it
re-acquires a marker on the way out.

```bash
source /opt/ros/humble/setup.bash
source /home/ros/ws/cs7001-rpl-assignment-1/install/setup.bash
ros2 launch ekf_assignment landmark_degraded.launch.py
```

The blocked markers are still detected and are still drawn on the debug overlay in
**red, labelled "blocked"** - so you can see the correction being withheld rather than
guessing whether the detector failed.

- **(a)** *[1 mark]* Drive through room F with the degraded launch running, and record a
  second diagnostics bag as you go - same eight `/diag/*` topics as Task 6, but named
  `recordings/diag_run2` so you keep both. Show the covariance growing while no marker is
  usable, and collapsing when one becomes available again.

  > ⚠️ Your run must pass **through room F**. If it does not, there is nothing for the task
  > to block, the degraded and intact runs come out identical, and nothing will tell you
  > why. If the two runs match, that is the first thing to check.

  The recording command, in its own terminal, before you start driving:

  ```bash
  source /opt/ros/humble/setup.bash
  source /home/ros/ws/cs7001-rpl-assignment-1/install/setup.bash
  cd /home/ros/ws/cs7001-rpl-assignment-1
  ros2 bag record -o recordings/diag_run2 \
    /diag/ekf_err_pos /diag/ekf_err_yaw_deg /diag/dr_err_pos /diag/dr_err_yaw_deg \
    /diag/clean_err_pos /diag/sqrt_trace_S /diag/markers_in_view /diag/corrected
  ```

- **(b)** *[1 mark]* Quantify the degradation: how far does the estimate drift, how large
  does the heading error become, and how long does recovery take once corrections resume?

**Getting the numbers for (b).** Do not read them off the plots by hand. `--task 7` runs
your filter over the *same* recording twice - once intact, once with room F's markers
blocked - so the degradation is the only variable:

```bash
cd /home/ros/ws/cs7001-rpl-assignment-1/src/ekf_assignment
python3 scripts/ekf_localization.py --task 7 --dataset data/live_run.p
```

It prints the intact and degraded error side by side, the mean and peak cost of the
degradation in metres and degrees, and the single **worst-divergence step**. Quote that
worst step, not the run mean - the mean averages the blackout away over the whole route.

**In your report:** compare against your Task 6 run over the same stretch - the saved
PlotJuggler layout, if you saved one in Task 6, puts `diag_run1` and
`diag_run2` on identical axes. Explain why the
position error grows the way it does, and why the heading error matters more than it
first appears.

> 💡 **Hint:** the filter is not broken during the blackout. It is doing exactly what it
> should - propagating uncertainty in the absence of evidence.

### Analysis and plots *[1 mark]*

One mark across Tasks 6 and 7 is for the quality of your written analysis and figures. It is
not for producing *more* plots, but for choosing the right ones and interpreting them
correctly.

Every figure must have labelled axes with units, a legend, and a caption stating what it
shows and what the reader should conclude. A plot with no interpretation will not be given any points.

## If nothing is detected

If your filter never corrects and you suspect an issue with the environment rather than your code:

```bash
cd /home/ros/ws/cs7001-rpl-assignment-1
./test/test_live.sh
```

If the script reports `ok    N real marker id(s) decoded, none spurious` with `N` greater
than zero, marker detection is fine and the bug is in your own code. If that check fails,
the problem is the simulator and not your implementation - please report it rather than
debugging your own code.

## Grading

| Task | Description | Marks |
| --- | --- | --- |
| Task 1 | Motion model and inverse motion model | 1 |
| Task 2 | Observation model and likelihood field | 1 |
| Task 3 | EKF prediction step | 1 |
| Task 4 | EKF correction step | 1 |
| Task 5 | EKF localization, complete loop | 1 |
| Task 6 | The full run, live: dataset, diagnostics bag and CSVs | 2 |
| Task 7 | Localization under landmark degradation | 2 |
| - | Analysis and plots (across Tasks 6 and 7) | 1 |
| **Total** | | **10** |

Marks are awarded for correct, readable code **and** a clear explanation. Code that
does not run, or a missing report, will lose points even if the approach is correct.

## Submission Instructions

**Everything is submitted through this repository.** There is no zip and no Moodle
upload.

Your code stays where it is - `src/ekf_assignment/scripts/ekf_localization.py`, committed
task by task as you go. Everything else goes in the `submission/` folder at the top of
this repo:

```text
submission/
├── report.pdf                 your approach, results and assumptions
├── ground_truth.csv           Task 6
├── ekf.csv                    Task 6
├── live_run.p                 the dataset from your Task 6 drive
├── diag_run1/                 the ros2 bag of /diag/* topics, Task 6
├── diag_run2/                 the ros2 bag of the degraded run, Task 7
└── figures/                   the plots your report refers to
```

Two of those are not written there by default, so collect them before you commit:

```bash
cd /home/ros/ws/cs7001-rpl-assignment-1
cp src/ekf_assignment/data/live_run.p submission/
mv recordings/diag_run1 recordings/diag_run2 submission/
```

**Push the results only once you are convinced your filter works.** Your task commits
should already be pushed as you complete each one; the contents of `submission/` are the
final step:

```bash
git add submission/
git commit -m "Submission: report, CSVs, bags and figures"
git push
```

Do **not** commit `build/`, `install/` or `log/` - `.gitignore` already excludes them.

Late submissions are penalised as per the course late-days policy. The timestamp we use is
your last push.

## Academic Integrity

This assignment is to be completed individually. Any collaboration must be acknowledged
explicitly in your report. Copying code or solutions from other students, previous
years, or online sources without attribution will be treated as a violation of academic
integrity and handled as per institute policy.

## Contact

For questions, post on the course discussion forum or drop by the TAs' office hours.
Please avoid emailing individual TAs directly for conceptual doubts so that all students
can benefit from the discussion.

## Fixes

Changes made to this repository after release. If you cloned before one of these, refer
to the instructions given on Moodle to pull them into your own repository.

**Tasks 5, 6 and 7 now print dead reckoning.** The Task 5 self-check asks you to confirm
your filter is at least 10x better than dead reckoning, but the command printed only your
own error, so there was nothing to compare against. It now prints both and the ratio.

The last two lines below are the new ones, and the numbers are **an example from one
recording, not a target** - yours will differ, because they depend on the route you drove:

```
position error over 1051 steps: mean 0.055 m  median 0.036 m  max 0.441 m
heading error: mean 1.60 deg  max 8.62 deg
dead reckoning: mean 1.489 m  18.32 deg          <- new
-> your filter is 27x better in position, 11x in heading   <- new
```

What matters is the ratio on the last line: comfortably above 10x means the filter is
working. Nothing about your filter changed here, only what gets reported.

**Task 6 now records its own dataset.** Previously the CSVs were built from the recording
made before Task 3 while the diagnostics bag came from the Task 6 drive, so the two
described different runs and their curves would not line up. Task 6 now records a dataset
during the same live drive, as `data/live_run.p`, and the CSVs, the bag and the submitted
dataset all describe that one run. The earlier `data/my_run.p` stays as it is; Tasks 3 to 5
still use it.

Also corrected: the Grading table described Task 6 as "record, localize, compare" when the
task no longer asked for a recording, Task 7 referred to a saved PlotJuggler layout as
though it always existed, and a typo in the self-check paragraph.

**Quieter Gazebo startup.** The launch used to print about thirty warnings and errors that
looked alarming but meant nothing: twenty `Ignoring version 1.9` lines, an `incorrect
plugin type` error, and a block of ALSA and OpenAL audio errors. All of them are gone.

Some messages still appear on every launch and are **expected**. You can ignore all of
these:

| message | why it appears |
|---|---|
| `[Err] InsertModelWidget: Missing model.config` | Gazebo's model browser lists folders that are not models. It only affects the Insert tab, which you never use. Six of these on every start is normal. |
| `[Wrn] Unable to connect to model database using [//database.config]` | The online model library is switched off on purpose, so nothing tries to reach the internet. This one line replaces six that used to appear. |
| `[Wrn] QStandardPaths: XDG_RUNTIME_DIR not set` | Qt has no runtime directory in the container and falls back to `/tmp`. Harmless. |
| `This version of Gazebo ... reaches end-of-life` | Gazebo Classic says this on every start. |
| `[Wrn] Deleting a connection right after creation` | Internal to Gazebo. |
| `[Wrn] Queue limit reached for topic ...` | Printed once, harmless. |
| `Message Filter dropping message: frame 'odom'` | RViz before the transform cache fills, at startup only. |
| `process has died` **after you press Ctrl-C** | Shutdown races in Gazebo and RViz. Everything already stopped. |

If something is genuinely wrong, it shows up as markers not being detected, not as any of
the above. Run `./test/test_live.sh` to check.

### Your container's `~/.bashrc`

The end of `~/.bashrc` **inside the container** should look like this. It is what the image
ships, so you should not need to change anything:

```bash
source /opt/ros/humble/setup.bash
source /opt/turtlebot3_ws/install/setup.bash
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-30}
export LIBGL_ALWAYS_SOFTWARE=1
export QT_X11_NO_MITSHM=1
```

`LIBGL_ALWAYS_SOFTWARE` and `QT_X11_NO_MITSHM` are what let Gazebo and RViz render without
a GPU. If either is missing, the GUIs fail to start.

Two things are deliberately **not** here. `TURTLEBOT3_MODEL` is exported in the teleop
block where it is used, and this assignment's `install/setup.bash` is sourced per terminal:

```bash
cd /home/ros/ws/cs7001-rpl-assignment-1
source install/setup.bash
```

Do not move that into `~/.bashrc`. It has to be sourced *after* the lines above, or the
container's own copy of `turtlebot3_teleop` takes precedence over this assignment's.
