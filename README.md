# MTE544 Final Exam — Mecanum Robot Navigation

**Weight in the course: 35%**

The final exam is an **individual project** consisting of:

- **Take-home component (60% of the final exam grade):** implementation, required experiments, and a **report (maximum 3 pages)**.
- **Oral examination (40% of the final exam grade):** a 20-minute individual examination. **Book your slot before December 10, 2026, at 5:00 PM** (see Section 5 on oral exam booking link and policy)

**Important:** The oral examination includes questions about your submitted code, experiments, and report. Your take-home grade **may be reassessed** based on your ability to explain, justify, and demonstrate understanding of the submitted work.

Read the entire README, including the assessment requirements, before beginning. You can also consult the slides from the December 2 lecture for the overview of the exam and expectations. For the detailed marking scheme, see [`rubrics.md`](rubrics.md).

## Exam rules and support

- **GenAI** usage is **not permitted** for this final exam.
- Work **individually**. You may reuse material from your own previous labs, but you must comply with [University of Waterloo Policy 71](https://uwaterloo.ca/secretariat/policies-procedures-guidelines/policy-71).
- **Ask questions on [Piazza](https://piazza.com/uwaterloo.ca/fall2026/mte544), not by email. All questions related to the take-home exam via email will not be answered.** Use public questions unless the question contains identifying information (e.g., your name in a screenshot) or part of your solution. Private questions without such information may be redirected to the public forum.
- You may request a **maximum 15-minute individual meeting** with the teaching team between **December 4 and December 10**. Please request meetings at least 12 hours in advance when possible. Include all three contacts so the first available person can reply: 
  - Pi (`tchoopoj@uwaterloo.ca`), 
  - Jeffrey (`Jeffrey.Lee@uwaterloo.ca`),
  - Prof. Hu (`yue.hu@uwaterloo.ca`).
- In case of emergency with your setup, contact Ramisha Anjum (`r3anjum@uwaterloo.ca`) about access to a laptop. **Resource requests close at 12:00 PM on December 10.**
- After **12:00 PM on December 10**, responses to questions are not guaranteed and further meetings will not be scheduled.

## 1. Project overview

You will navigate a simulated **mecanum-wheeled robot** to a goal selected in RViz, through an arena containing walls, obstacles, and narrow passages. The robot uses the same general software stack as the labs: localization, A* path planning, and PID-based control.

**What you must implement:** 
- The missing **mecanum inverse kinematics** in `kinematics.py` (Part 1).

**What is already implemented:** 
- Wheel odometry, particle-filter localization, A* planning, PID control, simulation, and evaluation tools. **You are not expected to implement these algorithms from scratch.** You must, however, understand how the code works, run the **required experiments** in Parts 1–2, analyze the results, and be prepared to explain the relevant code and parameters in the oral examination. You may change configuration parameters as required for the experiments.

Unlike the TurtleBot3/4, the robot cannot receive `/cmd_vel` commands. It accepts only four wheel angular speeds on `/cmd_wheels`. The robot has wheel-encoder odometry and a 2D lidar, but no IMU; localization uses a particle filter rather than the EKF from the labs.

![Robot geometry](mte544_robot_geometry.png)

*Figure 1: Top view of the robot, to scale (front at the top, y to the left). Grey: wheels, 0.10 m long (2r, r=wheel radius) and 0.045 m wide, centres marked with dots and given in metres in `base_link`. Orange: the axes of the rollers in contact with the ground, seen from above through the robot (the rollers on top of a wheel, the ones you see in a photo, appear mirrored). Blue: the lidar, positioned at the origin of the `base_link`. See [Appendix A](#appendix-a) for the coordinate conventions and numerical parameters.*

![Arena](mte544_arena.png)

*Figure 2. Navigation arena (map frame, 1 m grid, walls in black), showing the spawn pose, dividing walls, doors, and narrow passages. The map of this environment is already provided, so you do not need to do mapping.*

## 2. Getting started

The course VM already contains the required environment (**Ubuntu 22.04, ROS 2 Humble, Gazebo**). There is nothing additional to install or build.

```bash
git clone https://github.com/UW-MTE544/MTE544_student.git
cd MTE544_student
git checkout FinalExam
```

Run all commands **from the project folder**, with ROS sourced in each terminal (already configured in the course VM's `~/.bashrc`, or do `source /opt/ros/humble/setup.bash` in each terminal). Start the following programs **in separate terminals, in order**:

| Terminal | Command | Purpose |
|---|---|---|
| 1 | `ros2 launch sim/sim.launch.py` | Start Gazebo, robot, sensors, and odometry. If without GUI (to save compute), run with argument `gui:=false` |
| 2 | `python3 mapPublisher.py` | Publish `/customMap` and `map → odom` |
| 3 | `rviz2 -d pathPlanner.rviz --ros-args -p use_sim_time:=true` | Visualize the robot and select a goal.  |
| 4 | `python3 decisions.py` | Run localization, planning with A*, and control. Use the default A* trajectory mode for the required experiments |

`use_sim_time` is needed because every topic of the robot is stamped with
the simulation clock. RViz shows the map, the lidar scan (red points), the
robot outline (cyan rectangle) and the ground truth (green arrow: for you
only, the robot's code never uses it). Check that the scan lines up with the
walls before going on.

Wait until Gazebo has started before proceeding. In RViz, use **2D Goal Pose** to select a goal. If `decisions.py` stops with **`TODO Part 1`**, you must complete the kinematics implementation first.

To test wheel motion directly, stop `decisions.py` and run `python3 teleop_wheels.py` instead. Do **not** run both at the same time, because both publish `/cmd_wheels`.

For logging, plotting, restarting, troubleshooting, and additional commands, see [Appendix C](#appendix-c).

## 3. Required project tasks and experiments

**All three parts and described experiments are required.** Only Part 1 requires implementing missing code. Wheel odometry, particle-filter localization, A* planning, PID control, and the evaluation utilities are provided. You must understand how these components work and interpret the results, but you do **not** need to reimplement or systematically retune A* or PID control.

Run comparisons from consistent initial conditions. Unless a task explicitly says otherwise, keep all other parameters unchanged. Record failures as results rather than omitting them. You may use `/ground_truth` **only** for evaluation and plotting, never as input to the robot's algorithms.

**Check section 4 on report format and discussion.**

### Part 1 — Mecanum kinematics and motion

**Objective:** Derive and implement the missing inverse kinematics, then investigate how the mecanum drive behaves in simulation.

**Implementation (required):**

1. From the robot geometry in [Appendix A](#appendix-a), derive the mapping from body twist `(vx, vy, ω)` to wheel angular speeds `[ω_fl, ω_fr, ω_rl, ω_rr]` in **FL, FR, RL, RR** order.
2. Complete the `TODO Part 1` sections of `mecanum_kinematics` in `kinematics.py` (`self.lx`, `self.ly`, and `inverse_kinematics(vx, vy, w)`). Use the geometry parameters to be initialized in `mecanum_kinematics` class (see `TODO Part 1` in `__init__`).
3. Verify the wheel-speed saturation behaviour: when a command exceeds the limit, all wheel speeds must be scaled by the same factor.
4. Run `python3 kinematics.py` and use `teleop_wheels.py` to verify forward/backward, lateral, and rotational commands.

**Required experiment — forward versus lateral motion:**

Using `teleop_wheels.py`, perform two motion trials:

1. Straight forward motion (`vx`).
2. Pure lateral (strafing) motion (`vy`).

Start both trials from the same initial pose and use the same commanded speed magnitude and motion duration. Select conditions that allow both motions to be completed without encountering obstacles.

For each trial:

- Record the commanded speed and motion duration.
- Record the ground-truth and wheel-odometry trajectories using the provided evaluation tools (see [Appendix C.2](#appendix-c2)).
- Compare the actual motion and odometry error.

The purpose is to investigate the behaviour of mecanum motion, including possible wheel slip, rather than simply verifying the signs of the kinematic equations.

**Report evidence:** Follow the requirements for Section 1 of the report in [Section 4.1](#41-report-format), including the inverse-kinematics equation, Figure 1, and the required discussion. Retain the experimental CSV logs for submission.

### Part 2 — Particle-filter localization: parameter investigation

**Objective:** Investigate how the provided particle filter uses odometry and lidar to estimate the robot pose, and how its configuration affects accuracy and robustness.

**Provided code to understand (not implement):** `wheel_odometry.py`, `localization.py`, `particle_filter.py`, and their use in `decisions.py` (see [Appendix B](#appendix-b) for the code overview). You are **not** required to implement or modify the localization algorithms. Change configuration values only for experimentation and analysis.

**Required parameter investigation:** 
- Analyze the code provided in `particle_filter.py` and `localization.py` to identify the parameter locations within the code, and their role within the code/algorithm. 
- Select **two parameters from different categories** in the following table (e.g. `num_particles` and `z_hit`), we will refer to them as **parameter 1** and **parameter 2**. 
- For each parameter, choose **one meaningful alternative value** to compare with its default (the one provided in the code). You must explain why you selected the parameter and alternative value. Change **one parameter at a time**; keep the other settings at their defaults. Do not change the robot geometry, A* parameters, or PID gains for these comparisons.

| Category | Parameters you may investigate | 
|---|---|
| Particle representation | `num_particles` | 
| Motion uncertainty | One of the motion-noise `alpha_*` parameters | 
| Measurement model | `z_hit`, `z_rand`, or the **particle-filter** likelihood parameter `laser_sig` | 
| Resampling | `resample_neff_ratio` | 

The planner's `laser_sig` is a **different parameter** and must not be changed for this task.

**Required experiments:**

Select two goal locations in the arena (see [Appendix A.2](#appendix-a2)):

- **Goal A:** A goal requiring navigation through the upper doorway of the first dividing wall.
- **Goal B:** A goal requiring a longer navigation route through both dividing walls.

Perform the following six navigation trials, starting each trial from the spawn pose:

| Localization configuration | Goal A | Goal B |
|---|:---:|:---:|
| Odometry only (`rawSensors`) | Required | Required |
| Default particle filter | Required | Required |
| Particle filter — Parameter 1 changed | — | Required |
| Particle filter — Parameter 2 changed | — | Required |

For the modified particle-filter configurations, change only the selected parameter and retain all other parameters at their default values.

For each trial:

- Record the selected goal coordinates and localization configuration.
- Record the estimated and ground-truth trajectories using `eval_logger.py` and inspect them using `plot_eval.py` (see [Appendix C.2](#appendix-c2)).
- Calculate the mean and maximum position errors.
- Record whether the robot reached the goal and whether a collision occurred.

Keep the planner, controller, robot geometry, and initial conditions unchanged across comparable trials. Analyze the results you obtain, including unsuccessful navigation attempts, if any.

**Report evidence:** Follow the requirements for Sections 2 and 3 of the report in [Section 4.1](#41-report-format), including Tables 1–2, Figures 2–3, and the required discussions. Retain the CSV logs from all six trials for submission.

### Part 3 — Integrated-system interpretation

**Objective:** Understand how mecanum motion, wheel odometry, particle-filter localization, path planning, and control interact within the complete navigation system.

Using the experimental results from Parts 1 and 2:

1. Investigate how errors in wheel motion or odometry can propagate through localization and affect path execution.
2. Consider the respective roles of localization accuracy, robot footprint and obstacle clearance, path planning, and trajectory execution in the observed navigation behaviour.
3. Identify one limitation of the integrated system and propose a plausible improvement.

You should understand the roles of `decisions.py`, `planner.py`, `a_star.py`, `controller.py`, and `pid.py`. You are not required to reimplement these algorithms, tune their parameters, or implement your proposed improvement.

**No additional experiments are required for this part.**

**Report evidence:** Follow the requirements for Section 4 of the report in [Section 4.1](#41-report-format). Support your discussion with specific observations from Parts 1 and 2. No additional figures or tables are required.

## 4. Report format and submission

<a id="41-report-format"></a>

### 4.1 Report format

Prepare **one PDF report, maximum 3 pages total, minimum font size 10 pt, US Letter page (8.5 × 11 inches) with at least 0.75 inch margin on all sides—top, bottom, left, and right**, including identification, equations, figures, and tables. **Equations must be typed in and not hand-written.**


**No separate title page is required**: place your **family name, first name, and student ID** at the top of page 1. 
The report is intended as a concise record of your work that the examiner can scan quickly and use to ask **one or two questions** during the oral exam. It is **not** a full project report.

**Follow the structure below, in order.** Consult [`rubrics.md`](rubrics.md) for grading criteria and any applicable format penalties.

#### 1. Mecanum kinematics and motion (Part 1)

**Required results:**

- Final inverse-kinematics equation, indicating wheel order and defining the geometry parameters.
- **Figure 1:** Ground-truth and wheel-odometry trajectories for forward and lateral motion, shown in two subplots. Indicate the commanded speed and duration of each motion.

**Required discussion (max 100 words):**

- How did you verify your inverse-kinematics implementation?
- Which motion resulted in a larger odometry error, if any?
- What could explain the observed difference or similarity?

#### 2. Particle-filter parameter choices (Part 2)

**Required results:**

- **Table 1:** Two selected particle-filter parameters from different categories, their default values, and their tested alternative values.

**Required discussion (max 100 words total for both parameters):**

- What does each parameter affect within the particle filter?
- Why did you choose these alternative values?
- What effect did you expect each change to have on localization?

#### 3. Localization and navigation results (Part 2)

**Required results:**

- **Figure 2:** Comparison of odometry-only and default particle-filter localization:
  - (a) Goal A.
  - (b) Goal B.
  - Each subplot must show the estimated and corresponding ground-truth trajectories for both localization configurations.
- **Figure 3:** Position error against elapsed simulation time for Goal B, comparing the default particle filter and the two modified particle-filter configurations.
- **Table 2:** Quantitative results for all six required navigation trials, using the following format:

| Goal | Localization configuration | Mean position error (m) | Maximum position error (m) | Goal reached (Y/N) | Collision (Y/N) |
|---|---|---|---|---|---|
| A | Odometry only | | | | |
| A | Default PF | | | | |
| B | Odometry only | | | | |
| B | Default PF | | | | |
| B | PF — Parameter 1 | | | | |
| B | PF — Parameter 2 | | | | |

Replace Parameter 1 and Parameter 2 with the parameters you have selected and changed. Calculate position errors as the Euclidean distance between the estimated and ground-truth positions.

**Required discussion (max 150 words):**

- How did the default particle filter perform compared to odometry-only localization for each goal?
- How did the two parameter changes affect localization performance? Were the results consistent with your expectations?
- How did localization performance affect navigation success or failure?

Support your discussion with specific observations or numerical values from your results.

#### 4. Integrated-system discussion (Part 3)

**Required discussion (max 100 words):**

- Using your experimental results, explain how errors in wheel motion or odometry can propagate through localization and affect path execution.
- Identify one limitation of the integrated navigation system and propose one possible improvement.

No additional experiment, figure, or table is required for this section.

#### General report requirements

- Include the three required figures and two required tables but no more tables or figures, you may retain additional figures and tables for the oral examination.
- Identify the start and goal positions on trajectory plots.
- Include readable axes, units, legends, and captions. Use consistent axis scales for comparable trajectory plots.
- You must report all required trials, includng unsuccessful ones. Marks are based on the quality of the experiments and analysis, not solely on successful navigation.
- The discussion word limits apply separately to each section. Figure captions and table entries should be concise and must not be used to circumvent the word limits.
- Do not include lengthy descriptions of A*, PID, or particle-filter theory.

**Do not include raw CSV logs or full code listings in the report.** Submit them with your code archive instead. Keep additional plots available for discussion during the oral examination.

### 4.2 Submission instructions

**Submission deadline for all files: December 10, 2026, at 5:00 PM.**

You must submit your work on **both LEARN and Crowdmark** by the deadline, as follows:

| File | LEARN (Dropbox) | Crowdmark |
|---|:---:|:---:|
| Report (PDF) | Required | Required |
| Code and experimental data (ZIP) | Required | — |
| Demonstration video (MP4) | Required | — |

#### LEARN — Submit three files

Submit the following three files as a single file named `{Family Name}-{First Name}-{Student ID}.zip` (e.g. Lee-Jeffrey-123456.zip) to the corresponding Dropbox folder on LEARN:

1. **Report (PDF):** One PDF named `{Family Name}-{First Name}-MTE544-Final-Report.pdf`. The PDF must contain selectable text to allow Turnitin verification. Scanned or image-only PDFs are not acceptable.
2. **Code and experimental data (ZIP):** One ZIP archive named `{Family Name}-{First Name}-MTE544-Final-Code.zip`. Include all project code needed to reproduce your work, your clearly commented `kinematics.py` implementation, relevant configuration changes, map files, and **CSV data logs from all required experiments**. Organize and name the logs so that each of the six navigation trials and the forward/lateral motion tests can be clearly identified.
3. **Demonstration video (MP4):** One video named `{Family Name}-{First Name}-MTE544-Final-Video.mp4`, following the video requirements below.

#### Crowdmark — Submit the report only

Submit **the same report PDF** to the corresponding Crowdmark assessment. Do not upload the ZIP archive or video to Crowdmark.

**Both submissions are mandatory.** The report submitted on LEARN and Crowdmark must be identical. Submitting to only one platform constitutes an incomplete submission.

#### Video demonstration requirements

Prepare **one screen-recorded video**, not using an external camera pointed at the screen, demonstrating:

- **Mecanum motion (Part 1):** Forward, lateral (strafing), and rotational motion using your implemented inverse kinematics.
- **Autonomous navigation (Part 2):** One complete navigation attempt from the spawn pose to Goal B using the default particle filter and A* navigation stack. Show the robot's motion in Gazebo, as well as its localization and planned path in RViz.

Do not omit intermediate portions of the navigation attempt or conceal failures.
No narration, slides, or elaborate video editing is required. 

#### Oral examination preparation

The submitted video serves as evidence of your implementation and experimental work. **It does not replace the live simulation demonstration or your ability to explain and justify your work during the oral examination.**

Make sure you can launch the project, demonstrate its functionality, and explain your experimental results. See [Appendix C](#appendix-c) for launch and logging instructions.


## 5. Oral examination

The oral examination lasts **20 minutes** and accounts for **40% of the final exam grade**. The examination consists of four questions, with **5 minutes allocated to each question** (excluding the time for the examiner to ask the question). 
Notes on the time:
- The time limit for each question is strict and is per question. 
- Within the 5 minutes of each question, you may re-elaborate your answer, answer to follow-up questions, write notes for helping your thought process, etc. 
- Once time is up, regardless of the status of the Q&A, the examiner will move on to the next question (no negotiation).
- If you answered within less time, you or the examiner may move the process to the next question. The time remaining for the current question does not accumulate for the next question (you will not have more time to answer the next questions).
- You will not be able to go back and answer a previous question again.

### 5.1 Examination structure

| Question | Scope | Time |
|---|---|---|
| **Q1 — Take-home exam: implementation and results** | Questions related to your submitted code, implementation, experiments, or report. You may be asked to modify your code or simulation parameters live and demonstrate or explain the resulting behaviour. | 5 min |
| **Q2 — Take-home exam: system understanding** | Questions assessing your deeper understanding of the interactions between the components of the navigation stack. You may be asked to reason about alternative algorithms, changes to individual components, or their implications for the overall system. | 5 min |
| **Q3 — Course content** | Questions on any topic covered in MTE544 Fall 2026, including topics not directly related to the take-home exam. | 5 min |
| **Q4 — Course content** | Questions on any topic covered in MTE544 Fall 2026, including topics not directly related to the take-home exam. | 5 min |

As stated at the beginning of this document, **your take-home grade may be reassessed based on your ability to explain, justify, and demonstrate understanding of your submitted work during the oral examination.**

### 5.2 Permitted materials and aids

- You may bring your laptop **solely for the purpose of demonstrating the simulation and interacting with the project code when requested by the examiner**.
- The laptop must not be used to consult lecture materials, notes, online resources, AI tools, or any other aids when answering questions. You may show the report and any additional supporting plot on your laptop on the examiner's request.
- **No other aids are permitted.**
- Pen and paper will be provided to help you organize your thoughts, sketch diagrams, or work through your reasoning. **Written work will not be graded; only your oral answers and requested demonstrations will be assessed.**

### 5.3 Arrival and preparation

- All exams take place in E3-3178, unless otherwise instructed/arranged.
- Arrive **5–10 minutes before your booked examination time**.
- Use this time to prepare your laptop and launch the simulation so that it is ready for demonstration when the examination begins.
- Wait **outside the examination room until you are called in**.
- Ensure that your working code and simulation environment are accessible and functional before your examination. The allocated examination time includes any requested live demonstrations or code modifications.

### 5.4 Recording and transcription

The oral examination will be **audio-recorded and transcribed** to allow the teaching team to review and verify your answers during grading.

If you object to being recorded, you must contact the instructor **in advance of your examination** to arrange an alternative. In this case, the instructor will take written notes during your examination instead. Your decision not to be recorded will not affect your grade.

### 5.5 Oral examination booking link and policy


**Book your oral examination here: [MTE544 Oral Examination Booking](https://bookings.cloud.microsoft/book/bkgMTE544OralExam@uofwaterloo.onmicrosoft.com/?ismsaljsauthenabled).**

**Booking deadline: December 10, 2026, at 5:00 PM.**

- Examination slots are allocated on a **first-come, first-served basis**. Students may only book from the available time slots shown on the booking calendar.
- Each student may book **one examination slot only**.
- Select your examination time carefully. **Bookings are final**. Unauthorized cancellation, modification, or rebooking will result in a **10-mark deduction from the final exam grade (out of 100)**.
- Rescheduling and additional accommodations will only be considered in cases of documented extenuating circumstances and must be arranged directly with the instructor.
- Your booking confirms your examination time, not a specific examiner. The teaching team may reassign examiners internally without prior notice.
- **Attendance at the oral examination is mandatory. Failure to attend without an approved arrangement will result in failure of the course.**

---

<a id="appendix-a"></a>

## Appendix A — Robot model and arena

### A.1 Coordinate frames and wheel conventions

- The robot body frame is `base_link`, centred on the chassis, with **x forward, y left, z up**.
- The body twist is `(vx, vy, ω)` in `base_link`, with translational velocities in m/s and positive yaw counter-clockwise in rad/s.
- Wheel order is **FL, FR, RL, RR** (front-left, front-right, rear-left, rear-right).
- Positive wheel angular speed corresponds to the rotation that would drive an ordinary wheel forward (+x).

![Robot geometry](mte544_robot_geometry.png)

*Figure A1. Top view of the robot. Roller directions refer to the axes in contact with the ground.*

| Parameter | Value |
|---|---|
| Chassis collision box | 0.50 × 0.25 m, centred on `base_link` |
| Wheel centres | FL `(+lx,+ly)`, FR `(+lx,-ly)`, RL `(-lx,+ly)`, RR `(-lx,-ly)` |
| Half wheel spacing | `lx = ly = 0.10 m` |
| Wheel radius and width | `r = 0.05 m`; width 0.045 m; all wheel axles parallel to y |
| Roller axes at ground contact | FL −45°, FR +45°, RL +45°, RR −45°, measured from +x toward +y |
| Rollers | Free to spin about their axes |
| Wheel-speed limit | Software 12 rad/s (`max_wheel_speed`); motor limit 20 rad/s |
| Lidar | `(0, 0, 0.15) m`, `lidar_link`; 360 beams over 360°, range 0.12–8 m, 10 Hz |
| Spawn pose | `(−3.5, −3.0) m`, heading +y (90°) |

<a id="appendix-a2"></a>

### A.2 Arena

![Arena](mte544_arena.png)

*Figure A2. Arena map (10 × 8 m, 1 m grid).* Divider 1 (`x = −1.5`) has a 0.45 m slot and a wide upper door. Divider 2 (`x = 2.0`) has a narrow L-shaped corridor and a wide lower door. The arena also contains a U-shaped pocket and other obstacles.

### A.3 Simulation characteristics

The wheels may slip, especially during lateral motion, and the encoders are noisy. Wheel odometry therefore drifts. If no wheel command arrives for 0.5 seconds, the robot stops. When the robot pushes against a wall, its wheels may continue turning.

<a id="appendix-b"></a>

## Appendix B — Code Structure

| File(s) | Purpose |
|---|---|
| `decisions.py` | Main program: goal handling, localization, planning, control, wheel commands |
| `kinematics.py` | **Student implementation:** mecanum inverse kinematics and wheel-rate saturation |
| `wheel_odometry.py` | Provided encoder-based odometry |
| `localization.py`, `particle_filter.py` | Provided localization interface and particle filter |
| `planner.py`, `a_star.py` | Provided A* planning |
| `controller.py`, `pid.py` | Provided trajectory and PID control |
| `mapUtilities.py`, `utilities.py`, `mapPublisher.py` | Map and supporting utilities |
| `teleop_wheels.py` | Manual wheel-motion tests |
| `eval_logger.py`, `plot_eval.py`, `plot_errors.py` | Data collection and plotting |
| `arena.pgm`, `arena.yaml`, `sim/` | Map and simulation; do not edit |

<!-- TECHNICAL REFERENCE (temporarily hidden):
The software pipeline is:
Gazebo + wheel bridge -> /odom and /scan -> localization -> decisions.py -> A* planner -> trajectory controller -> desired (v, 0, omega) -> mecanum inverse kinematics -> /cmd_wheels.
The particle filter returns [x, y, theta, stamp] and publishes /robot_pose and /particles.
The controller currently uses vy=0 for autonomous navigation, while teleoperation also exercises lateral velocity.
-->

<a id="appendix-c"></a>

## Appendix C — Running, evaluation tools, and troubleshooting

All terminals must run from the project folder. If ROS is not already sourced, use `source /opt/ros/humble/setup.bash`.

### C.1 Simulation and navigation

```bash
ros2 launch sim/sim.launch.py               # Gazebo with GUI
# OR
ros2 launch sim/sim.launch.py gui:=false    # Headless mode for slower VMs
python3 mapPublisher.py
rviz2 -d pathPlanner.rviz --ros-args -p use_sim_time:=true
python3 decisions.py                       # A* trajectory navigation
# OR
python3 decisions.py --motion point        # Direct point motion
```

Run each command in its own terminal as described in Section 2; the alternatives are **not** meant to run simultaneously. The simulation may take 10–30 seconds to start. In RViz, use **2D Goal Pose** to choose a target. A goal inside or too close to an obstacle may produce `no path found`.

<a id="appendix-c2"></a>

### C.2 Logging and plotting

Start the logger **before sending the goal**, and stop it after the run:

```bash
python3 eval_logger.py             # writes eval.csv
python3 plot_eval.py               # trajectories and localization errors
python3 plot_eval.py --pid         # include PID logs
python3 plot_errors.py robotPose.csv
```

Available logs include `eval.csv`, `robotPose.csv`, `linear.csv`, `angular.csv`, and `wheel_odom.csv`. They are written to the current working directory.

### C.3 Manual wheel testing

Stop `decisions.py`, then run:

```bash
python3 teleop_wheels.py
```

Controls: **w/s** forward/backward, **a/d** strafe left/right, **q/e** rotate, **space** stop, **+/−** adjust speed.

### C.4 Restarting and troubleshooting

- After modifying robot code, stop and restart only `decisions.py`; the simulation, map publisher, and RViz can remain running.
- If the robot is no longer at its spawn pose, use **2D Pose Estimate** in RViz to reinitialize the particle filter at its actual pose.
- To restore the initial conditions for a controlled experiment, restart the simulation and the other programs.
- Stop terminals in reverse order. If a previous Gazebo process prevents restarting, use `pkill -f gzserver; pkill -f gzclient` before launching again.
- If simulation is slow, try `gui:=false`; use `gz stats` to inspect the Real Time Factor, which should ideally be near 1.
