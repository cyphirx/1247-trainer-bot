# AI Usage Guidelines - FRC Swerve Trainer Robot

This file is read automatically by Claude Code at the start of a session. Other AI tools may
read it too. It describes how AI help is allowed on this project. **Mentors: please review and edit
the wording before relying on it.**

## Why these rules exist

This is a teaching robot. Our students are new to Java, and the previous advanced programmer has
graduated. The most important goal is that the **students understand and own the code**. Code that
works but that nobody on the team can explain is a failure for this project.

## The rules

1. **New code is written by people.** Students and mentors write any new features, commands or logic.
2. **Cleanup is fine for an AI to do.** This means deleting dead or unused code, removing stale
   comments, renaming for clarity, formatting, and simplifying existing code. Cleanup should not
   change robot behavior.
3. **Guidance is fine.** Explanations, suggestions, links to WPILib documentation and examples, and
   code review comments are all welcome.
4. **Writing new code is a last resort.** If it truly can't be avoided, say so first, keep it as small
   and simple as possible, and **explain every part of it** in plain language so a student could
   re-write it from the explanation.
5. **Keep it beginner-readable.** Prefer plain Java over clever tricks. Use clear names. Avoid heavy
   abstractions, generics and lambdas where a simple version will do. Comments should explain *why*,
   not just *what*.
6. **Don't change driving behavior without a person testing it.** Signs, directions and module order
   can only be verified on the real robot.
7. **Don't commit or push unless asked.**

## About this robot

- Teleop-only **swerve drive base**: 4 swerve modules (REV NEOs on Spark MAX controllers), a
  CTRE Pigeon 2 gyro and a roboRIO. All other mechanisms, vision and autonomous have been removed.
- Driving is **robot-relative** by default. A "Drive Mode" dashboard dropdown can switch to **Headless**
  (forward means away from the driver, using the gyro; there is a zero button). Headless is new and untested on
  the robot. There is no camera.
- The driver chooses Joystick or Xbox controller on the "Driver Input" dropdown in the Elastic dashboard. The
  Xbox layout is drone-style "Mode 2": right stick drives forward/back and strafes, left stick left/right
  rotates.

## Where to start reading

`Robot` -> `RobotContainer` (buttons and driver input) -> `SwerveDrivetrain` (driving the whole base)
-> `SwerveModule` (one wheel). Numbers and CAN IDs live in `Constants`; motor settings in `Configs`.

## Building

Use the WPILib JDK (installed with WPILib, e.g. `C:\Users\Public\wpilib\2026\jdk`). The default
newest JDK breaks this project's Gradle version. The WPILib VS Code "Build Robot Code" command already
uses the right one.

## Known open items

- Joystick/stick directions and the module order in `SwerveDrivetrain.setModuleStates` follow the
  original code and have not been re-verified on the robot.
- Headless mode (and its zero buttons: joystick button 12, Xbox Back) has not been tested on the robot. It sits on
  top of the unverified signs above, so test robot-relative driving first.
