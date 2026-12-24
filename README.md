# Syrup Quickstart · 0.14 beta

**Start here: [complete self-guided tuning guide](docs/TUNING.md)** — exact steps, buttons, expected values, troubleshooting and deployment instructions. The same guide is available offline at `http://192.168.43.1:8080/syrup-guide` and linked from Pilot and Live.

Clone this complete Android Studio project to get Syrup Pathing 0.14 beta for a Pinpoint-equipped FTC mecanum robot with X-pattern rollers.

FTC SDK 12.0.0 · Java · Pinpoint and X-roller mecanum.
The SDK base comes from FIRST-Tech-Challenge/FtcRobotController v12.0, with unused samples removed. LICENSE covers the FIRST SDK sources. The Gradle wrapper and standard FTC public debug keystore are included in the complete starter only. Never use that shared debug key for production signing.

## Clone into Android Studio

From the welcome screen choose **Clone Repository** or **Get from VCS**. From an open project use **File → New → Project from Version Control**. Choose Git, paste the URL below, choose a new directory and click **Clone**.

```text
https://github.com/TeamWafflesJordan/SyrupQuickstart.git
```

Alternatively, run these commands in a terminal from the folder where you keep projects.

```sh
git clone https://github.com/TeamWafflesJordan/SyrupQuickstart.git
cd SyrupQuickstart
```

Open the folder containing settings.gradle. Use Gradle JDK 17 or 21 and Android SDK Platform 30. Let Gradle sync with internet access. Build with `./gradlew :TeamCode:assembleDebug` on macOS or Linux, or `.\gradlew.bat :TeamCode:assembleDebug` in Windows PowerShell.

[Setup guide](https://syruppathing.com/setup.html) · [Visualizer](https://syruppathing.com/editor) · [Library and issue tracker](https://github.com/TeamWafflesJordan/SyrupPathing)

Keep your competition project separate. Back up your Robot Controller configuration before deploying. A clone is a snapshot. Review upstream changes before merging them into customized TeamCode.

## Setup

1. Keep the robot stationary during initialization. Replace the sample RobotConfig.java under TeamCode/src/main/java/org/firstinspires/ftc/teamcode/syrup using https://syruppathing.com/setup.html or edit its device names, motor reversals, pod type, signed offsets in mm and encoder directions. Keep CHECKED=false.
2. Verify forward, left and CCW readings and scale using Syrup • Pose check. Verify motor directions with Wheel check if drive encoders are present or Powered wheel check (15% maximum, 0.5-second pulse) with the robot secured on stands if not. Only after verification, set CHECKED=true and rebuild.
3. Use Syrup Tune in a clear practice area with an operator ready to stop. See https://syruppathing.com/tuning.html. The local hub page is at http://192.168.43.1:8080/syrup on the usual Control Hub network. Release controls to arm. Hold RB + A for forward or RB + X for left. Release to cancel. Keep clear while the robot brakes. Each run commands 25% power for about 0.95 s. Wait for the result, then return the robot by hand. Three accepted runs per axis are required. Use LB + D-pad Up to retry forward only or LB + D-pad Down to retry left only; Y without RB clears all readings.
4. Review the downloaded MotionLimits.java and replace the one beside RobotConfig.java. DRIVE_SCALE extrapolates from a constant power test. It is not a verified maximum. The tuner assumes constant acceleration, steady cruise and braking to rest within 0.6 s. Optional RB + D-pad Up measures CCW rotation at 18%, Down ramps forward up to 20% to estimate breakaway. Repeat each three times with clearance. Check the live guide before testing. Translation PID suggestions and bounded voltage compensation are opt-in via USE_PID and USE_VOLTAGE. Keep both disabled until reviewed. Replace the matching FirstAuto and MotionLimits together when upgrading. Validate behavior at low speed.
5. FirstAuto is disabled. Review the 12-inch plan before removing @Disabled. Verify the start pose and clearance. Use the SDK stop control if movement is unexpected. For visualizer routes replace TeamCode/src/main/java/syrup/AutoPlans.java and return AutoPlans.auto1() from plan(). The export uses editor settings, so keep its constraints within tested limits. Review and implement each mechanism event in onMarker and stopSubsystems. Full reference at https://syruppathing.com/docs.html.

An initial real Pinpoint mecanum hardware session succeeded; broader repeatability and safety validation remain outstanding. The example has no obstacle avoidance and no automatic mechanism control.
Optional AutoTune after six drive runs: hold RB + D-pad right for each of six separate 8-inch trials. Clear the lane, release to cancel, wait for the score, then reposition from rest. See the live guide for scoring and limitations. Compare traces in the same browser session. Gain edits only affect downloads.
v0.9: BaseAuto logs the latest run in memory. Save JSON from /syrup. Adaptive corrections default off. Trial gain proposals on the default hub network require Driver Station review. LB+A accepts and LB+B rejects. Release all controls before holding RB + Left for a custom 8-inch trial. All controls require a clear practice lane. Initial drivetrain testing is complete; wider validation remains pending.


## Pilot beta

Read [Pilot instructions](https://syruppathing.com/tuning.html#pilot) before testing. Use the separate Hand pivot and Path tests TeleOps. Open http://192.168.43.1:8080/pilot on the default hub network. Results are saved locally for review and never automatically applied. Validate each change before enabling. The new cubic editor export requires this release or later. Initial hardware validation is complete; repeated field validation is pending.

## 0.12 tools with the 0.11 core

- [Pilot](https://syruppathing.com/pilot.html) generates RobotConfig, MotionLimits and optional PilotGains for a two-pod Pinpoint mecanum robot. Use the Hub /pilot page for saved tuner readings. Keep the generated safeguards in place until hardware verification.
- [Composer](https://syruppathing.com/editor.html#compose) exports ComposedAuto.java to TeamCode/src/main/java/org/firstinspires/ftc/teamcode/syrup. Each step combines one optional drive route with concurrent timed DC motors and a minimum wait. Shoot uses a flywheel motor and delayed feeder motor. Check motor directions, available space, shot timing and power. No velocity sensor interlock is provided. The example is disabled.
- [Replay](https://syruppathing.com/live.html#replay) opens a saved run. Use Save run at http://192.168.43.1:8080/syrup on the default Hub network before starting another auto. Recording covers follower samples only. During stationary-only steps no samples are added. Review error peaks against independent field measurements.

## 0.13 beta · development and practice

Use a clean FTC SDK 12 project. The core, examples and both web assets should match this release. Back up team code first. Initial real-robot testing succeeded; rigorous repeatability and head-to-head measurements are pending.

### Optional Sloth and Slothboard

Quickstart defaults to the normal Robot Controller build. For an isolated practice project add `syrupSloth=true` to the project gradle.properties. Sync and do a normal full install first. Do not add standard FTC Dashboard alongside Slothboard. With the robot stopped, use `./gradlew :TeamCode:deploySloth` for TeamCode changes. Run `./gradlew :TeamCode:removeSlothRemote` before a normal install while the option is enabled. Changes to dependencies or assets require a full build. Disable the option and install a normal build for a clean baseline. Check Hub pages and OpMode registration after reloading. No hot reload or robot commands are performed by the website.

- [Sloth setup and compatibility](https://github.com/Dairy-Foundation/Sloth)
- [Pilot calibration](https://syruppathing.com/pilot.html?v=130)
- [Examples and API](https://syruppathing.com/docs.html?v=130#api13)
- [Practice protocol](https://syruppathing.com/tuning.html?v=130#bench13)

Start with the disabled FirstAuto example. SensorAuto illustrates alternative tracking. Verify mounting and direction. AssistExample uses a pre-cleared lane and a held gamepad control. MarkerAuto shows nonblocking subsystem hooks. These examples must be adapted before use.

The stall cutoff detects little measured movement under sustained commands. It cannot detect a sliding wheel or all collisions. The optional replan uses a caller-provided planner, with no built-in obstacle sensing. AprilTag corrections require a known field transform and calibrated camera. Keep an operator ready to stop.

## 0.14 beta — hardware validation update
- Pinpoint hand-pivot calibration now exposes both signed offset estimates, turn angle, average and disagreement; rejected sets are saved as diagnostics, never applied.
- Encoderless stand-only motor verification uses one 15% pulse for at most 0.5 s and driver-held controls.
- Drive tuning exposes per-axis speed, acceleration and braking values with 40% spread PASS/FAIL checks, selective retries and saved trial reports.
- Pilot path tests use reviewed translation PID and conservative 6 in/s, 12 in/s² caps; FirstAuto is still disabled by default and adds a practice time/pose cutoff.
- First hardware session: six accepted drive trials and translation trials, straight/strafe/curve tracking, six curve comparison runs, and a completed 12-inch autonomous (0.11 in reported endpoint error, 2.73 s). One robot only; repeat independently before competition.
