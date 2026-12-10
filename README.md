# FRC Swerve Trainer Robot

A simple **swerve drive base** for teaching students to drive. It has no shooter, intake, camera or
autonomous - just four swerve modules, a gyro and a roboRIO, driven by a person with a joystick or an
Xbox controller.

The code is written in **Java** using WPILib's **command-based** style. If you are new to Java, this file
is your map. Read it first, then follow the "Where to start reading" section.

## What is on the robot

| Part | Details |
|---|---|
| Controller | roboRIO |
| Swerve modules | 4 West Coast Products modules, each with a drive NEO and a turning NEO |
| Motor controllers | REV Spark MAX (all 8 motors) |
| Gyro | CTRE Pigeon 2, CAN ID 10 |

CAN IDs (set in `Constants.java`):

| Module | Drive motor | Turning motor |
|---|---|---|
| Front left | 5 | 6 |
| Front right | 3 | 4 |
| Back left | 7 | 8 |
| Back right | 1 | 2 |

## How to drive it

**Quick setup:** in Elastic, use **File, then Open Layout** and pick `src/main/deploy/elastic-layout.json`. It has a
"Driving" tab (both dropdowns, the field, the gyro angle) and a "Drivetrain Debug" tab (each wheel's target
versus actual speed and angle). Or build the view yourself as described next.

Plug the controller into **USB port 0** in the Driver Station. In the **Elastic** dashboard, add the
**"Driver Input"** dropdown to your layout (Add Widget, then find `Driver Input` under `SmartDashboard`)
and pick the device. You can change it while the robot is running. It starts on **Joystick**, so a
gamepad will not drive properly until you switch it to **Xbox Controller**.

The **"Drive Mode"** dropdown (add it to Elastic the same way) picks how the sticks work. It starts on
**Robot-Relative**.

- **Robot-Relative:** "forward" always means the front of the robot, no matter which way it has turned.
- **Headless:** "forward" means *away from the driver*, no matter which way the robot is facing, like a drone's
  headless mode. Point the robot directly away from you and press the **zero button** (below) first. Pressing it
  again later re-sets "forward" to wherever the robot is facing right then. It uses the gyro, so the gyro must be working.

**Joystick**

| Control | Action |
|---|---|
| Push forward / back | Drive forward / backward |
| Move left / right | Strafe left / right |
| Twist | Rotate |
| Hold button 20 | Lock the wheels in an X so the robot is hard to push |
| Press button 12 | Headless zero: sets "forward" to the way the robot is facing now |

**Xbox controller (drone-style, "Mode 2")**

| Control | Action |
|---|---|
| Right stick up / down | Drive forward / backward |
| Right stick left / right | Strafe left / right |
| Left stick left / right | Rotate |
| Left stick up / down | Does nothing |
| Hold X button | Lock the wheels in an X |
| Press Back button | Headless zero: sets "forward" to the way the robot is facing now |

## Where to start reading

Read the files in this order. Each one is small.

1. **`Robot.java`** - Starts the robot code. It runs the command scheduler 50 times a second. You rarely need to change it.
2. **`RobotContainer.java`** - Connects the joystick/Xbox controller to the robot. Start here to change controls or buttons.
3. **`subsystems/SwerveDrivetrain.java`** - The whole drive base. It turns "go forward and rotate a bit" into a target for each wheel, and keeps track of where the robot thinks it is.
4. **`subsystems/motors/SwerveModule.java`** - One wheel: how it steers and how it drives.
5. **`utils/DriveInput.java`** - Takes raw stick values, ignores tiny stick drift (the "deadband"), and scales them to real speeds.
6. **`Constants.java`** - Numbers that describe the robot: CAN IDs, size, speeds, gear ratios, wheel offsets.
7. **`Configs.java`** - Settings sent to the Spark MAX motor controllers (current limits, PID values).

`BuildConstants.java` is generated automatically on every build. Do not edit it.
`utils/SimulatedBattery.java` only matters when running the robot in simulation.

## How driving works (the short version)

1. `RobotContainer` reads the sticks.
2. `DriveInput` removes drift and converts stick values to speeds.
3. `SwerveDrivetrain.drive(...)` builds a `ChassisSpeeds` (forward speed, sideways speed, rotation speed).
4. WPILib's `SwerveDriveKinematics` converts that into a speed and an angle for each wheel.
5. Each `SwerveModule` points its wheel and spins it at that speed.

## Building and deploying

Use the WPILib VS Code with the "WPILib: Build Robot Code" and "Deploy Robot Code" commands. They
use the right Java automatically.

If you build from a command line, use the JDK that ships with WPILib
(for example `C:\Users\Public\wpilib\2026\jdk`). The newest system JDK can break this project's Gradle version.

## Things to know

- **Module offsets:** Each wheel has an angle offset in `Constants.java`
  (the `k...ChassisAngularOffset` values). If a module is replaced or re-assembled, its offset must be re-measured.
- **Sign conventions:** WPILib says +X is forward, +Y is left and positive rotation is counter-clockwise.
  This code follows the original robot's behavior, which does not exactly match that. The directions
  and the front/back wheel ordering in `SwerveDrivetrain.setModuleStates` have not been re-verified on the
  robot since the cleanup. Test with the robot up on blocks first.
- **No vision or autonomous.** They were removed on purpose. See git history if you want to see how they worked.
- **Headless mode is new and untested on the robot.** It also relies on the signs above being right, so do the
  robot-relative blocks test first. To check it: choose Headless, zero it, then turn the robot by hand about 90 degrees
  and push the stick forward. The wheels should still point away from you. If forward or sideways comes out
  wrong at 0 degrees, that is the sign problem above. If it only goes wrong after turning, the gyro direction is
  suspect (the heading should increase when the robot turns counter-clockwise).

## Troubleshooting

**Safety first:** when testing, put the robot up on blocks with the wheels off the ground and keep
the Driver Station's disable key (Enter / Space bar) ready.

Many of these are checked with the **Driver Station** (bottom-left status lights and the Diagnostics tab)
and the **REV Hardware Client** (for Spark MAX) or **Phoenix Tuner X** (for the Pigeon).

### The robot does not move at all
- Is the Driver Station **Enabled** in **Teleoperated** mode, with a green "Robot Code" light?
- Is the controller showing up as device **0** in the Driver Station's USB tab? The code only reads port 0.
- Check the **"Driver Input"** dropdown matches the device you plugged in. Joystick and Xbox are
  separate settings, so the wrong one will ignore your sticks.
- Move the stick past the **deadband** (a small area around the center where input is ignored; set in
  `OIConstants.kDriveDeadband`).

### The robot moves but a direction is backwards
This is a known open item, not a wiring fault. The stick directions have not been re-verified since the cleanup.
- Test one motion at a time with the robot on blocks: forward, strafe, rotate.
- The signs live in `DriveInput.java` (look for the leading `-`), so each motion can be flipped there.
- Tell a mentor which motion is wrong before changing it, and re-test all three afterwards.

### The wheels point the wrong way, or the robot drives in a crooked line
- A module's **angle offset** is probably wrong. These are the `k...ChassisAngularOffset` values in `Constants.java`.
- They must be re-measured any time a module is rebuilt, re-assembled or its turning encoder is replaced.
- Point all four wheels straight ahead by hand, read each absolute encoder, and use that as the offset.
  (Ask a mentor to show you how in the REV Hardware Client.)

### One wheel spins the wrong way
- Each module has a drive-inverted setting in `Constants.java` (`k...DriveInverted`). All four are currently `true`.
- If only one wheel is wrong, check its Spark MAX CAN ID and wiring before changing the value.

### One module does nothing or behaves strangely
- Open the REV Hardware Client and check that **all 8** Spark MAX controllers show up with the CAN IDs
  in the table above. A duplicate or missing ID is the most common cause.
- Check for a loose CAN wire or Anderson connector, and look at the Spark MAX's status LED.
- Check the module's absolute encoder cable. A turning motor that spins endlessly usually means it can't read its encoder.

### The robot shakes, buzzes or the wheels jitter
- The turning controller settings are in `Configs.java`. Don't change PID values without a mentor.
- Check for a loose or damaged encoder cable first.

### The robot's brownout light comes on, or the roboRIO reboots
- Check the battery charge and the main breaker wiring first.
- The current limits are in `Configs.java` (`smartCurrentLimit`). These protect the battery and motors.

### The gyro shows nothing, or the "Angle" on the dashboard doesn't change
- Open Phoenix Tuner X and check that the Pigeon 2 is visible at **CAN ID 10** (`GyroConstants.kPigeonPort`).
- The robot can still drive without the gyro in Robot-Relative mode, but the field display will be wrong and
  Headless mode will not work properly.

### The "Driver Input" dropdown does not appear
- Make sure Elastic is connected to the robot (a green Robot Code light).
- Elastic does not add it for you. Use Add Widget, find `Driver Input` under `SmartDashboard`, and add it to the view.

### The gamepad only rotates when I pull the left trigger (or sticks do the wrong thing)
- The robot is still on **Joystick** mode. A joystick's twist axis is axis 2, which is the left trigger on a gamepad.
  Switch the **Driver Input** dropdown to **Xbox Controller**.
- If it still misbehaves, open the Driver Station USB tab, move the left stick left and right, and see which
  axis number moves. On an Xbox-style gamepad in XInput mode it should be axis 0. If it is something else, check the
  X/D mode switch on the gamepad.

### The wheels lock in an X by themselves, or pressing a button does nothing
- Joystick button 20 locks the wheels when **Joystick** is selected. The Xbox **X** button does it when **Xbox** is selected.
  If the wrong device is selected, its lock button will not work.

### The build fails
- Run the WPILib "Build Robot Code" command rather than a plain `gradlew` in a terminal.
- If you do use a terminal, set `JAVA_HOME` to the WPILib JDK (see "Building and deploying").
  A very new system JDK causes the error `Could not create task ':test'... Type T not present`.
- A message like "No cached version ... available for offline mode" means the build needs the internet to
  download libraries the first time. Connect to the internet and build without `--offline`.
- Read the **first** error, not the last. Later errors are often caused by the first one.

### Deploy fails, or "Robot Code" never turns green
- Check that the laptop is connected to the robot (radio, or USB cable) and that the team number is set in WPILib.
- Open the Driver Station's message log. It shows errors from the robot code, including a stack trace with the file and line number.
- If you just changed code, build it first and fix any compile errors before deploying.

### Still stuck?
- Write down exactly what you did, what you expected, and what happened (including any error text).
- Check `git diff` to see what changed since it last worked. `git stash` saves your changes aside if you need to test the old version.
- Ask a mentor before changing numbers in `Constants.java` or `Configs.java`.

## AI help

See [CLAUDE.md](CLAUDE.md). In short: people write new code. AI may help with cleanup, explanations and references.

## Learning resources

- WPILib docs: <https://docs.wpilib.org>
- Command-based programming: <https://docs.wpilib.org/en/stable/docs/software/commandbased/index.html>
- Swerve drive kinematics: <https://docs.wpilib.org/en/stable/docs/software/kinematics-and-odometry/swerve-drive-kinematics.html>
- REV Spark MAX / REVLib: <https://docs.revrobotics.com>
- CTRE Phoenix 6 (Pigeon 2): <https://v6.docs.ctr-electronics.com>
- Java basics: <https://dev.java/learn/>
