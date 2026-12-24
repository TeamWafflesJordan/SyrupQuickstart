# Syrup Pathing 0.14 beta — complete self-guided tuning
For FTC SDK 12, X-pattern mecanum, and goBILDA Pinpoint with two odometry pods. Other localizers are supported by the core but this calibration flow is for Pinpoint. Budget a session with an operator and spotter; there is no automatic obstacle detection.

## 0. Before touching the robot
- Use a separate practice project. Back up the installed Robot Controller APK, robot configuration and team source before deploying. The Quickstart replaces the installed Robot Controller application when you run it in Android Studio.
- Have a charged FTC battery, Driver Station, gamepad 1, a ruler/tape measure, tape for floor marks, stable stands, and a spacious, unobstructed practice area. Secure the robot on stands while checking powered wheels; stand clear, and put it on the floor only for driving tests.
- Clone [SyrupQuickstart](https://github.com/TeamWafflesJordan/SyrupQuickstart). Open the folder with `settings.gradle` in Android Studio, sync Gradle, use a compatible JDK (17 or 21 recommended) and SDK Platform 30. Run `./gradlew :TeamCode:assembleDebug` (Windows: `.\gradlew.bat :TeamCode:assembleDebug`). Keep the SDK bundled in the Quickstart; don't import two copies of the library.
- While connected to the robot Wi-Fi, use [Syrup Pilot](http://192.168.43.1:8080/pilot) for calibration/checklists and [Syrup Live](http://192.168.43.1:8080/syrup) for the tuner and replay (default Control Hub IP). No internet is required for these Hub pages. Ethernet or another network interface may keep internet available. The public website cannot control the drivetrain.
- Use a Driver Station connected to the same robot. Select the named TeleOp, press INIT, wait for the Pinpoint to become READY when applicable, then press START where instructed. Release all controls to arm each new test. STOP on the Driver Station overrides the test. Do not stand in the path or reposition until the robot is completely stopped. Upgrade the TeamCode sources and both assets together; if a page is stale, reload it after deploying.

## 1. Hardware configuration (movement locked)
Open `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/syrup/RobotConfig.java`. The generator in Pilot can create a replacement. Before deploying, compare the active configuration on the Driver Station (Configure Robot) to your physical wiring:
- `MOTORS` lists **front left, front right, back left, back right**, in that order. Names are case-sensitive. `PINPOINT` must match the configured goBILDA Pinpoint device name exactly.
- The Pinpoint I²C cable must be on the same Hub and I²C bus as its configured device. I²C bus 1 is not bus 2. Check that the Pinpoint is powered. Stop the OpMode and power the robot off before moving or reseating cables; never assume a particular bus is required by Syrup.
- Choose **4-Bar** or **Swingarm** odometry pods according to what is actually installed. The current example defaults to 4-Bar. Confirm matching pod type, orientation, secure mounting, and ground contact; both pods must use the supported common resolution.
- Start with measured offsets if known, otherwise leave offset placeholders for the hand-pivot test. Leave `CHECKED=false`. Do not enable automatic movement until steps 2–4 are verified. Rebuild and deploy to the Control Hub with the robot stopped.

**I²C troubleshooting:** If the Driver Station says “error communicating with I2C device(s) pinpoint,” stop. Check the LED, actual bus, correct Hub, device name/type and cable. Correct the physical cable OR the active configuration (not both at random), power back on, and retry Pose check. Missing responses are not a PID tuning problem.

## 2. Verify pose directions and scale — no motor power
Select **Syrup • Pose check**. Keep the chassis stationary for initialization. Wait for READY. Stop and reinitialize between each separate measurement. Use a taped straight line and a ruler, not a guess. Push gently and avoid spinning or slipping pods:

| Test | Expected X (in) | Expected Y (in) | Expected heading |
|---|---:|---:|---:|
| Push forward 12 in | +12 | near 0 | near 0° |
| Push left 12 in | near 0 | +12 | near 0° |
| Rotate counterclockwise 90° around the center | near 0 after offsets are calibrated | near 0 after offsets are calibrated | +90° |

Forward is positive X, left is positive Y, and counterclockwise is positive heading. If X decreases when pushed forward, flip `REVERSE_X`; if Y decreases when pushed left, flip `REVERSE_Y`. Stop, rebuild, deploy and retest. If distance is noticeably wrong, verify actual measured distance and pod resolution/type before changing gains or offsets. If both axes move significantly, check pod mounting/orientation, robot yaw, contact, slip and scale. If heading is wrong, verify the direction of rotation and IMU/mounting first. Do not confuse movement after several sequential tests with one isolated measurement.

## 3. Calibrate Pinpoint offsets — no motor power
Mark a fixed center point and a starting heading on the floor. Choose the desired tracking center (typically chassis center).
1. Stop Pose check. Select **Syrup Pilot • Hand pivot**; INIT while stationary, then START. The robot is moved only by hand.
2. Release the gamepad buttons, tap **A** once to mark the start, then rotate the chassis counterclockwise about that same physical point. Watch the signed Turn telemetry or the Live calibration panel on Pilot until it is near **+180°**. Do not translate the center. Tap **A** to end.
3. After the first estimate is displayed, tap **A** again to mark a NEW start. Rotate clockwise around the same point until Turn is near **−180°**. Tap **A** again. Wait for the result.
4. Read the CCW estimate, CW estimate, average and pair disagreement on Pilot. **CONSISTENT** means the two estimates differ by at most 6 mm. The average is a candidate, not an automatic setting. **REJECTED** is diagnostic only. If disagreement exceeds 6 mm, press **Y**, repeat both turns on a marked center, and reduce slip or accidental translation. If “Wrong angle or direction” appears, tap A to mark a fresh start for the requested direction and watch the signed angle again. Do not just tap A several times.
5. Compare against physical measurements: the X (forward-tracking) pod's sideways distance to the center is positive to the left and negative to the right; the Y (lateral-tracking) pod's longitudinal distance to the center is positive forward and negative behind. Measure from the wheel center perpendicular to its direction of travel in **millimeters** (1 in = 25.4 mm). Manual measurement is a valid alternative if a hand pivot cannot repeat within the limit. See the [goBILDA Pinpoint user guide](https://www.gobilda.com/content/user_manuals/3110-0002-0001%20User%20Guide.pdf).
6. Enter reviewed `X_OFFSET_MM` and `Y_OFFSET_MM` in RobotConfig (or use the Pilot profile export). Preserve hardware names and encoder reversals. Keep CHECKED false. Stop the OpMode, rebuild/install, then re-run Pose check. A rotation about the same center should cause little X/Y drift. Repeat the forward and left distance tests with a ruler.

**Example only:** if a forward pod is 72 mm right and the side pod is 121 mm behind the tracking center, the offsets are approximately -72 and -121. These are not universal values. Never copy another robot's numbers simply to pass a test.

## 4. Check wheel mapping and polarity — on secure stands
All four wheels must be off the ground. Keep hair, clothing and hands clear of wheels, gears, and rollers. Check wheel ordering before enabling general movement.

**With drive encoders connected:** Use **Syrup • Wheel check**, INIT, START, and hand-turn the displayed wheel forward. When one unused encoder moves by at least 20 ticks, check the suggested name and reversal and tap A to confirm. B re-zeros; Y restarts. If there are no encoder ticks, verify the encoder wires. Do not keep turning harder.

**Without drive motor encoders:** The Pinpoint-only drivetrain can use **Syrup • Powered wheel check**. Secure the chassis on stands, INIT then START. Release all controls to arm. D-pad left/right selects a named motor. With hands clear, hold **RB + A** for one 15% power pulse (limited to 0.5 seconds); release either button to stop, then release all controls before another pulse. Observe the selected physical wheel and whether the bottom of the wheel would roll toward the rear to drive the chassis forward. Confirm all four names match their physical locations and each wheel spins in the correct forward-drive direction. If the wrong wheel spins, correct MOTOR names/order; if it goes backward, toggle the corresponding REVERSE boolean. Rebuild and re-test. Do not use this diagnostic with wheels on the floor.

**Gate:** Only after localization, offsets, mapping and motor directions are independently verified, set `CHECKED=true` in RobotConfig. Stop, rebuild/deploy, remove the robot from stands and prepare a clear lane. FirstAuto remains disabled. Confirm a charged battery and a clear stop path.

## 5. Drive model — six repeatable low-power measurements
Select **Syrup Tune**, INIT while stationary, wait for READY, START. Open Syrup Live or Pilot; the report updates as tests are performed. The following are driver-held tests; release controls immediately if the robot moves in the wrong direction.

| Gamepad 1 control | Test | Expected accepted trials |
|---|---|---:|
| Hold RB + A | Forward at 25% power for about 0.95 s | 3 |
| Hold RB + X | Left strafe at 25% power for about 0.95 s | 3 |
| LB + D-pad Up | Clear forward dataset only | no movement |
| LB + D-pad Down | Clear left dataset only | no movement |
| Y without RB | Reset whole tuning session | no movement |

Start with one forward trial. The robot should drive briefly, stop, and show Accepted, Forward 1/3. Wait until fully stopped including braking; move it back by hand to the same marked start. Release controls between attempts. Complete forward 3/3, then do left 3/3 with clearance on that side. The dashboard shows each trial's speed, acceleration and brake estimate. Use the same surface, battery condition and starting pose.

**Interpret the report:**
- An individual Accepted is not the same as a passed dataset. All speed, acceleration and braking spreads must pass the 40% consistency guard. The spread is (maximum minus minimum) divided by the median. If a row says FAIL, inspect the metric, check slipping, loose pods, surface transitions, obstruction, battery and stop distance. Retry only that axis using the LB combination above; repeat that axis three times. The other dataset is retained.
- “No steady cruise” means two sampled velocities are too different or too low; verify pods, wiring, movement and traction. “Brake travel out of range” means measured coasting/braking did not fit this model; check sensor scale, surface and braking. “Unreliable ramp” means the acceleration model does not fit; repeat under consistent conditions. “Motion or timing outside limits” means the test detected drift, wrong direction, excessive distance or loop delay; stop and recheck configuration. A released run is discarded.
- If voltage spread exceeds 0.75 V or readings are missing, charge/check the battery and retry; do not invent a voltage. Keep voltage compensation disabled until evaluated separately.
- Once six runs are consistent, read median forward/left speed at **25% power**, strafe ratio, recommended SPEED/ACCEL/BRAKE, DRIVE_SCALE, REF_VOLTS and PID suggestion. Full-power estimates are extrapolated, **not measured maxima**. Do not set route speed to those estimates.

Example from the first hardware session (not a preset): at 25% power, forward 12.37 in/s, strafe 9.36 in/s, ratio 75.6%; a conservative starting speed 7.484 in/s, acceleration 21.482 in/s², brake 42.886 in/s², drive scale 37.421 in/s, reference 12.619 V. Your values will differ. Save your own report.

## 6. AutoTune translation feedback (recommended)
Stay in the same **Syrup Tune** session after all six drive runs pass. Mark an 8-inch lane with generous extra clearance. Hold **RB + D-pad Right** to run the 8-inch path; release to cancel. Wait for the accepted score, then return to the same start from rest. Repeat until AutoTune 6/6. The candidate order is A, B, C, C, B, A; paired trials reduce ordering effects. Lower scores are better. If no repeatable pair is found, retain the baseline rather than applying inconsistent results. Very close scores do not establish a meaningful performance difference. Review the selected kP/kI/kD and trace, including final error. Never force a failed comparison to count.

Optional in Syrup Tune: hold RB + D-pad Up for a low-power CCW turn (three accepted measurements); RB + D-pad Down measures breakaway proxy (three accepted ramps). These are independent diagnostic estimates, not a required prerequisite for the short straight path. Keep clear of all sides. The **Syrup • Axis Tune** TeleOp separately compares heading P (RB+A, 25° CCW) and strafe scale (RB+X, 6 in left) over six trials per axis; review the reported values and only change the corresponding follower overrides after comparison. Custom browser gain proposals require LB+A to accept or LB+B to reject at the Driver Station, then RB+Left for a held trial; proposals never automatically change the deployed defaults.

## 7. Save and apply tuning values
Stop Syrup Tune after collecting the report. The Drive diagnostics are stored in the Hub's calibration notebook; a valid set includes REF_VOLTS and the limit recommendations. Use the Live dashboard's **Download MotionLimits.java** (or manually transcribe the reviewed values). Replace the file in the same package as RobotConfig. Keep the correct package name. Check the exact values with the current dashboard first; do not copy a screenshot from another robot.
- Set `SPEED`, `ACCEL`, `BRAKE`, `DRIVE_SCALE` and `REF_VOLTS` to the reviewed values. Begin with conservative caps; DRIVE_SCALE is an estimate.
- The export starts with `USE_PID=false` and `USE_VOLTAGE=false`. After reviewing a successful PID comparison, enable USE_PID to use the selected KP/KI/KD in FirstAuto and Pilot path tests. Leave USE_VOLTAGE false until separately validated. Avoid enabling PilotGains overrides unless intentionally reviewed; those can override the translation gains. Export/local changes do not automatically deploy.
- Stop the robot, rebuild/sync as needed, and install the updated TeamCode using Android Studio. Verify the dashboards and OpModes again. Save a dated report and log; keep version and surface information.

## 8. Validate three path types — still driver-held
Select **Syrup Pilot • Path tests**, INIT stationary, START. Begin with plenty of clear space. The 0.14 starter caps these practice paths at 6 in/s, 12 in/s² acceleration and braking, with a 25% power limit. The measured limits may lower these values. The path ends where specified; the software does not sense obstacles.

| Hold until completion | Path (relative to starting heading) |
|---|---|
| RB + A | 12 inches forward |
| RB + X | 12 inches left |
| RB + D-pad Up | Bend to 12 inches forward AND 12 inches left |

Measure the physical center-to-center endpoint with a taped start and target. Compare the reported endpoint error and RMS tracking error to the ruler; also record heading and cross-track deviation. Release buttons if motion is unexpected. Repeat straight and strafe at least three times each. Set realistic independent tolerances (for instance 1 inch and 3° as a starting practice criterion, not a universal guarantee); aim to improve repeatability rather than raising speed immediately. Stop if a path is unsafe, overshoots or faults. Use Pilot's Verify on the field entry form to log independent measurements.

For curves, repeat six accepted runs from the same starting pose if comparing centripetal compensation (the curved tests use an adaptive follower). Review both pair repeatability and scores. If selected, the value is a suggestion only; enabling a separate adaptive curve setting must be validated. Keep baseline behavior for the first autonomous. Save traces before another run replaces the latest record.

## 9. First actual autonomous
The public starter ships FirstAuto with `@Disabled`. Only after supervised paths work, review `FirstAuto.java` and its plan: 12 inches forward from local pose (0,0,0), conservative 6 in/s maximum planned speed, 12 in/s² acceleration/braking caps, 25% power cap, 6-second practice cutoff and pose-drift cutoff. The cutoff depends on valid localization and is not collision avoidance. Remove only FirstAuto's @Disabled annotation, rebuild and deploy to the stopped practice robot. Keep other examples disabled.
- Mark the start and target; clear the entire lane, have a spotter and operator ready to STOP. Keep the robot stationary during INIT; wait for Pinpoint READY, then press START. This is a real autonomous: it will run without holding buttons.
- Review the dashboard state (DONE, STOPPED, FAULT), endpoint and trace, and measure physical distance. Save the JSON replay before another run. If it did not complete successfully, inspect the fault, pose, timing and hardware and return to supervised tests. Do not increase limits to bypass safeguards.
- Run repeated tests before creating longer routes. Review visualization against actual clearances, heading changes, route limits and mechanism markers. Never trust geometric simulation as a guarantee of safe field performance. Do not run a competition auto until independent tests and stop/failure behavior have been verified.

## What has been demonstrated so far
One real Pinpoint/X-mecanum practice drivetrain was tested during development: I²C communication, sign and offset calibration, encoderless wheel verification, six accepted drive trials, six translation feedback trials, supervised straight/left/curve tracking, six curve comparisons and one completed 12-inch autonomous. Reported autonomous endpoint error was 0.11 in, RMS tracking error approximately 0.30 in, heading deviation 0.19°, and duration 2.73 s. The straight and strafe supervised distances were checked approximately with a ruler. These are single-drivetrain observations, not a guarantee, a competition qualification, or a head-to-head comparison with other pathing libraries. More independent trials, battery/heading comparisons, different robots, high-speed, longer routes and fault checks remain outstanding.

