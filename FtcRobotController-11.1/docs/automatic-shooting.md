# Automatic aiming and shooting

Select **Automatic Red TeleOp** for your confirmed red goal tags **34–37**. The automatic modes aim, choose flywheel RPM and feed a detected ball when the shot is ready. The regular General Red/Blue TeleOps retain their existing controls. Blue goal IDs still need confirmation before using Automatic Blue TeleOp.

The new modes start armed, but feeding is blocked until the measurements in [`AutomaticShootConfig.java`](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Subsystems/Outtake/AutomaticShoot/AutomaticShootConfig.java) are filled in and `calibrationConfirmed` is true. No shooting calibration has been guessed. Keep `motionAllowed = false` until stationary shots are repeatable, then validate moving shots before enabling them.

## Run the camera and turret checks

Select **Turret Camera Calibration** in the Driver Station. This mode works before the mounting and shooting confirmations are enabled. It supports full-power driving, vision aiming, manual shots, and auto shooting while stationary or during the moving test described below. Holding Right Bumper alone only aims.

| Control | Calibration action |
| --- | --- |
| Left stick / right stick horizontal | Drive and strafe / turn at up to full power in robot coordinates. |
| Hold left bumper + tap D-pad left/right | One nominal 5-degree turret step in either direction. |
| Hold left bumper + tap Triangle | Command the servo pair to neutral 0.500. |
| Circle after a measured step | Finish the camera-based movement measurement. |
| Hold right bumper | Aim using fresh, agreeing Red 34–37 observations; release or lose the target to hold the last position. |
| Square | Toggle intake and transfer. This robot has no ball sensors, so stop loading yourself when the queue is full. With the latch open, transfer waits for flywheel speed. |
| Triangle without left bumper | Lock or unlock the ball latch when not in a shot cycle. If Square is on, opening the latch resumes or continues intake, and the transfer waits for flywheel speed and latch settling. Locking the latch turns loading off. |
| Left trigger | Pre-spin the flywheel before Cross, or turn off both auto and the flywheel when auto is on. |
| D-pad up/down | Change the selected flywheel speed by 25 RPM per press. |
| Hold right trigger | Manually shoot after both flywheel motors reach speed and the latch opens. Release to stop feeding and lock the latch. A hold expires after 3.5 seconds. |
| Cross | Toggle automatic timed batches. Tracks the lead while driving, strafing, and turning. Starts feeding when the shot, aim, and RPM checks pass. |
| Driver Station STOP | Stop drive, intake, transfer and flywheel, and lock the latch. |

Set the RPM and press Cross. Auto runs intake and transfer briefly with the latch locked, aims at the red AprilTags, and spins to the **selected RPM**. At rest, aim qualifies using at least three consistent opening measurements over 120 ms after the turret settles. The latch opens after timed loading, aim qualification, and both motors holding within ±2% of the selected RPM for 150 ms. After the latch opens, intake and transfer run together. During each 1.5-second feed window the turret keeps tracking, with a 2.5° alignment limit and an 8.5% speed band for each flywheel motor. Once feeding starts, a loss of usable aim, odometry, or flywheel speed stops both feed motors immediately. The latch stays open for up to 2.5 seconds from the start of the pause. Feeding resumes as soon as the current shot and flywheel speed fully qualify. If the pause reaches the deadline, the latch closes. There are no ball sensors, so the timer cannot confirm how many balls left. Tap Cross again when done. The **Auto readiness** line shows the checks for starting or resuming feed.

For stationary auto feed at 3170 RPM, the working camera range is 78 to 112 cm from the turret pivot. The original 90 cm tape setup read about 109 cm on camera, with successful setup logs reaching 111.1 cm. Moving 31 cm closer scored at the same RPM, giving a 59 cm release-to-opening distance and a provisional camera cutoff of 78 cm. The team reported bottom-lip hits when closer. Verify the camera cutoff at the near scoring spot using **Horizontal range from pivot** and **Stationary shot** telemetry. The gate also checks that the camera sees the expected opening height. These are empirical limits for this setup.

For a faster first shot, tap **Left Trigger** while setting up. When the flywheel shows **READY FOR CROSS**, press Cross. The controller can reuse fresh RPM and stationary camera checks gathered during pre-spin. If the latch has already settled closed, the timed loading step counts 250 ms of transfer time. The latch's opening delay still applies before feeding. A cold Cross start at the calibrated 3170 RPM setting starts with the 3200 RPM motor command measured in the stationary tests. Both motor encoders must qualify at the selected firing speed before the latch opens.

After START, point the camera at the red goal long enough to acquire its field position. Calibration combines agreeing Limelight frames with the Pinpoint pose and turret angle at camera capture. Cross aims from that stored position and the current Pinpoint pose, including between frames and during a camera dropout. New camera measurements must agree across frames before making a gradual correction. The **Goal reference** line shows whether the camera has confirmed the reference recently. Feeding still needs live camera alignment or the short stationary tag-row hold described below.

For the **experimental moving test**, select 3170 RPM, start near the known 90 cm release-to-opening setup with the red goal in view, and tap Cross. Drive with both sticks as usual. The sticks have full drive power and moving aim has no speed or turn-rate gate. The controller updates the lead from current velocity, turn rate, and a provisional 0.52 s flight time. Feed requires a fresh, accepted camera opening, an aligned turret within travel, ready flywheel RPM, and a compensated range of 104 to 114 cm in the camera pivot-to-aim-point reference. Auto stays enabled when feeding pauses and resumes when the shot checks pass. The closer point needs a flight-time measurement before its range can support moving feed. The moving lead still needs on-robot validation, especially at full speed. It uses one measured range and RPM setting and an estimated 0.18 s turret look-ahead.

For a manual batch, press Square to stage balls and Left Trigger to spin the flywheel. Once the flywheel shows READY, tap Triangle to open the latch. The transfer may pause if either motor leaves the ±2% RPM band; it resumes when both recover. The intake request stays on until you press Square again or lock the latch.

First check the preview at the existing 90 cm release-to-opening reference. It displays horizontal range from the turret pivot, opening height, bearing and disagreement between tags. Preview geometry is deliberately separate from accepted shooting observations. The release point and pivot can differ; the CAD-derived pivot is not a measured ball-exit offset. Movement measurements require three or more geometrically consistent tag centres; the held-RB opening-aim test still requires agreeing opening poses.

An initial read-only live inspection on 2026-11-16, using the superseded 30-degree pitch, found about **142 cm pivot range and 118 cm opening height**, versus the reported **90 cm release range and 135 cm height**, and about **19.5 cm disagreement** between individual tag solutions. The [inspection report](limelight-calibration-inspection.json) records samples, settings and limits. Changing pitch alone cannot reconcile both references. The official [manual, section 9.9 and Figure 9-15](https://ftc-resources.firstinspires.org/ftc/game/manual-09), confirms **3.25 in (82.55 mm)** tags, outer centres at **±6.5 in**, and therefore a **13 in (330.2 mm)** outer-tag span. Those values match the current vision model. Continue checking the optical viewing angle and the transformation from tag pose to the intended aim point before confirming the mount. The official SDK describes its cluster origin as roughly corresponding to the opening centre; it is the intended aim point, rather than a guaranteed geometric midpoint. The manual's 135.9 cm high-opening bottom edge must not be substituted for that point. Do not use the diagnostic averages as accepted shot observations.

Once the movement reference is available, leave the chassis and goal stationary. Wait for a stable preview, command a step, let it arrive, then press Circle. Drive input cancels a sweep and clears its baseline; the baseline can start rebuilding 0.8 s after drive input stops. The mode measures actual rotation from the change in camera bearing, rather than treating servo commands as measured travel. It displays observed degrees, signed degrees per servo-position unit, time to the final 5% band and an effective angular speed. The row-centre fit retains the same physical reference when one tag is missing; fewer than three tags or inconsistent row geometry are rejected. The quiet window tolerates brief missed frames within its existing 150 ms freshness/gap limits. Repeat in both directions and at several positions. Measurements require fresh, stable camera samples and an on-axis camera; robot or goal motion invalidates the method. Negative mapping relative to the expected direction indicates that the direction setting needs checking. The effective speed includes the step's response delay and is a diagnostic to validate across the full travel, rather than a value automatically applied to production settings. The final stability window does not establish a universal turret settling time.

CSV logs include receipt/capture timestamps, camera readings, commands and movement results. The exact path in the controller's robot-data `calibration-logs` directory appears in telemetry. No confirmation flag or motion limit is changed by these tests. **Turret Alignment** now also commands the documented 0.500 servo neutral despite the normal forward lock.

For an intermittent auto feed, reproduce once and press STOP to flush the CSV. The `auto` rows record each readiness or motor-command transition and sample periodically while auto is enabled. Compare the first stopped-transfer row with the preceding row, including aim, flywheel RPM, latch and transfer commands. If balls remain while the transfer is commanded on, compare its measured encoder speed and current to a successful feed. The encoder reading requires a connected transfer encoder.

After auto confirms a stable opening pose, it can hold aim through a brief orientation dropout using fresh, consistent positions of at least three tags on the same red goal. This hold expires 350 ms after the last good paired opening pose, and it does not establish initial aim or steer the turret. Freshness is still limited to 150 ms per camera frame. The stillness check keeps its original entry threshold; an already-still chassis has a small allowance for rotational vibration below 0.08 rad/s on the 200 ms mean. Driver movement and the existing immediate motion cutoffs still stop feed.

After camera and movement checks pass, use **Automatic Shot Calibration** to collect the stationary RPM/flight-time rows below. Its preview telemetry now also works before mounting confirmation. Ball exit and goal crossing still need real observation or video; flywheel RPM drops do not measure flight time.

## First reported successful shot

| Measurement | Reported value | Reference / remaining check |
| --- | --- | --- |
| Horizontal release-to-goal distance | 90 cm (35.4331 in) | Confirmed from the ball-release point to the goal opening. |
| Successful shooter settings | 3150 and 3170 RPM | 3125–3175 RPM was reported for the earlier 3150 RPM trial. Two motors drive one flywheel. The timed clips used a 3170 RPM setting. |
| Provisional flight time at 3170 RPM | 0.52 s | Median of three apparent scoring flights in `IMG_6362.mov`; see the [frame review](shot-video-review.md). |
| Reported goal height | 135 cm (53.1496 in) | Reference remains unconfirmed: Figure 9-10 places the high opening's bottom at 53.5 in (135.9 cm), close to this report. It must not automatically be treated as the opening centre. |
| Ball-center release height | 31 cm (12.2047 in) | Confirmed at the point where the ball leaves the flywheel. |
| Measured mechanism angle | 150 degrees | Confirmed as a measurement on the shooter mechanism; its reference is not yet a launch elevation above horizontal. |

The 90 cm / 3170 RPM / 0.52 s row, reported goal height (reference still unconfirmed) and confirmed ball-release height are recorded in `AutomaticShootConfig`. This single provisional row does not satisfy the solver's two-row minimum. Calibration confirmation and moving shots remain disabled. `Automatic Shot Calibration` starts at the recorded 3170 RPM setting; the regular TeleOp RPM is unchanged.

The 31 cm measurement is the ball-release height. The lens center on the current turret mount is separately confirmed at 26 cm above the floor, directly above the turret rotation axis. The camera faces along the shooter's horizontal direction and is tilted 45 degrees above a level floor, checked with a phone level after the initial approximate 30-degree report. The empirical solver uses the measured distance/RPM/flight-time table; it does not require converting the shooter's separate mechanism-angle reading into a launch angle.

## Current camera mount measurements

| Measurement | Recorded value | Configuration |
| --- | --- | --- |
| Lens optical-center height above floor | 26 cm (10.2362 in) | Entered as `GoalCameraCalibration.cameraHeightIn`. |
| Lens sideways position from turret axis | 0 cm | Confirmed directly above the rotation axis; `cameraLeftFromPivotIn = 0`. |
| Camera upward pitch | 45 degrees above horizontal | Confirmed with a phone level on 2026-11-16; replaces the earlier approximate 30 degrees; `cameraUpwardPitchDeg = 45`. |
| Camera optical roll | 0 degrees in configuration; independent check pending | Six-position pan diagnostic suggests about +2 degrees clockwise; roll support is implemented, but no fitted roll is automatically applied. |
| Lens forward/back position from turret axis | 0 cm | Confirmed directly above the rotation axis; `cameraForwardFromPivotIn = 0`. |
| Camera horizontal direction relative to shooter | Same direction | `cameraYawAtTurretZeroDeg = 0`. |
| Turret pivot from configured localization origin | 2.784 mm rearward, 0.100 mm left | CAD-derived; `pivotForwardIn = -2.784 / 25.4`, `pivotLeftIn = 0.100 / 25.4`. |

The turret pivot was measured from the full assembly's STEP geometry. It is about 2.784 mm behind the wheel/chassis centre and centred laterally. With the existing Pinpoint pod offsets (`forwardPodY = 123.6 mm`, `strafePodX = 0`), the pivot is 2.784 mm rearward and 0.100 mm left of the tracked origin. Robot forward is CAD −Y and robot left is CAD +X. The export contains two drive-wheel cores on one side; symmetric chassis wheel mounts establish the lateral centre. The [measurement report](robot-cad-measurements.json) records the source hash, analytic axes, assembly transforms and limitations. CAD tolerance is 0.02 mm; numerical precision does not establish physical build accuracy.

The camera and shooter configurations now contain this pivot offset. The shooter model still assumes ball release at the pivot horizontally; the actual flywheel exit offset has not been established. `mountingConfirmed` remains false until the completed camera transform is checked against measured range and opening height on the robot. The superseded CAD camera position was excluded. Shot-table, flight-time, turret-response and motion calibration remain incomplete.

If the intended aim point is at the reported 135 cm, release at 31 cm over 90 cm horizontally gives a rise of 104 cm and line-of-sight angle of about 49.13 degrees. This calculation does not establish the opening-centre height. The launch angle must be steeper than that in an ideal projectile model because gravity bends the path downward. No launch-angle conversion from the mechanism's 150-degree reading has been assumed.

## Live camera and pan calibration record

The Control Hub initially failed to enumerate the Limelight (`-71` USB errors), then recovered with the same cable. USB Ethernet and raw `/results` are now working through the Hub. After the camera restarted on pipeline 0, switching back to pipeline 3 restored Red 34–37 detections. Restarting the diagnostic OpMode restored SDK polling. Thirty-one exact camera timestamps matched raw and SDK geometry within CSV rounding; no SDK pose conversion discrepancy was found.

The operator confirmed that a nominal left step physically turns the turret left. The CAD gear train independently confirms the existing `20/13` ratio: `(100/30) × (60/130)`. The six-position pan data also measured about **449 degrees of turret rotation per full servo-position unit**. With the verified gear train, this corresponds to an effective servo travel of about **292 degrees**, replacing the old 349-degree assumption. The [mapping report](turret-pan-mapping.json) records the local interval, confidence and limits. The mechanical trim and angular travel limits were rescaled together to preserve their existing servo positions. This is a local angle-scale calibration, not a new physical zero or full-travel certification; loaded response timing still needs validation.

Six stationary pan positions provided 360 frames. The [offline fit](camera-pan-fit.json) estimated about 43.6 degrees pitch and +2.1 degrees clockwise roll; a row-direction crosscheck estimated about 43.0 degrees pitch. The fit remains diagnostic because its position-bootstrap uncertainty exceeds the collection threshold. The operator then independently measured **45 degrees upward with a phone level**; that physical pitch is now configured. The subsequently installed vision-aim test returned from a deliberate offset and held approximately **0.7 degrees opening-bearing error** in its saved log. See [aiming test samples](calibration/vision-aim-test.csv). Roll remains zero pending an independent check. `mountingConfirmed` remains false because range/aim-point references have not yet been reconciled and verified at multiple positions.

Reproduce the diagnostic (Python 3 and NumPy):

```sh
python3 tools/fit_camera_pan.py left5=docs/calibration/camera-pan/left5.jsonl left15=docs/calibration/camera-pan/left15.jsonl right15=docs/calibration/camera-pan/right15.jsonl right10=docs/calibration/camera-pan/right10.jsonl left10=docs/calibration/camera-pan/left10.jsonl centre=docs/calibration/camera-pan/centre.jsonl --output docs/camera-pan-fit.json
python3 tools/tests/test_camera_pan_fit.py
```

The local [response trace](turret-response-measurements.json) recorded two accepted small steps settling after approximately 0.55 s and 0.36 s. Both overshot before settling. A larger step temporarily lost tag observations for 0.34 s, so its timing result was rejected instead of interpolating through missing vision. The held-RB test applies 75% of the reported error in each correction, within the configured turret travel and servo limits. It waits for a fresh image captured at least 0.30 s after the last command for large corrections in the same direction, or 0.55 s for small corrections and direction changes. It holds within 1°. These trials do not certify a full-travel speed model or moving shots.

The rotating-camera path also checks the upward CELL orientation against the official 30-degree floor angle. It requires the tag normal to point upward at the expected tilt, the tag-Y direction to slope downward, and the tag row to remain approximately horizontal on a level chassis. This rejects the ambiguous mirrored planar pose and the wrong CELL orientation. It applies to the measured rotating-camera path; legacy fixed-camera processing retains its existing behavior. Replaying the 360 pan frames accepted a consistent opening in all frames after this prior, versus 218 before it. See the [replay evidence](cell-pose-filter-replay.json). The three-tag movement reference is computed independently of this opening filter and never grants shot permission.

## Driver controls

| Control | Automatic TeleOp behavior |
| --- | --- |
| Share | Pause/resume automatic shooting; resume also clears a manual intake stop. |
| Left bumper or left trigger | Pause automatic shooting. Press Share to resume. |
| D-pad up | Pause automatic shooting. Press Share to resume. |
| Right trigger | Existing intake toggle. During a shot it cancels feeding and latches a manual stop; press Share to resume automatic shooting. |
| Right bumper | Toggle turret tracking. Feeding requires tracking to be enabled. |

Read **Automatic shooting** telemetry for the reason a shot is waiting. Both motors driving the flywheel must read within tolerance of the target RPM, the turret must have time to arrive, a recent alliance-goal observation and odometry must exist, and a ball must be detected. Losing readiness holds the remaining queue and closes the gate. Stopping the feeder cannot recall a released ball, and a ball already beyond the latch may still exit; measure feed-to-exit transit to establish that stopping limit.

## Measurements to collect

CAD reference: [Simplic1ty, supplied robot Part Studio](https://cad.onshape.com/documents/628efb6cccddaf33263c38f5/w/38c90fe1c623bf93d820df88/e/8982f0eddd304945331e6ac5), with the [full robot assembly](https://cad.onshape.com/documents/628efb6cccddaf33263c38f5/w/38c90fe1c623bf93d820df88/e/2ed8916bdee5c99f2bc79430) available in the same document. The full assembly was opened in view-only mode and includes a component named `Limelight 3A Smart Camera 3122-0002-0001 <1>` on the sloped front panel. The team confirmed that the physical camera mount changed after this CAD. Its modeled lens position therefore cannot populate the current turret-camera calibration. The turret axis, chassis symmetry and odometry pod axes were measured from an exact STEP export of the full assembly; the outdated camera component was excluded. Current camera values come from the team's physical measurements above. The confirmed 31 cm measurement remains the ball-release height.

1. **Verify the turret-mounted camera.** Your Limelight rotates with the turret. `GoalCameraCalibration` now contains the reported lens measurements and CAD-derived turret pivot. Check its estimated distance and opening height against tape measurements at several positions and turret angles, including image orientation. Forward and left are positive; linear fields are inches and angle fields are degrees. Leave `mountingConfirmed = false` until the completed transform is checked. The old chassis-mounted camera constants are not a calibration for this mounting. The official tag size and row spacing match `GoalVisionCalibration`; verify the tag-to-aim-point transform and pipeline 3 in Limelight. Red tags **34–37** are confirmed; the same cluster remains selected when the robot crosses midfield.
2. **Verify launcher geometry.** The release height and CAD-derived pivot offset are recorded. Establish the actual fixed launch angle above horizontal and the ball-release position relative to the turret axis. The solver uses the empirical shot table below; launch angle and release height help verify that the table describes the same physical setup. It assumes the release point is at the turret pivot horizontally. Report any appreciable barrel offset from that pivot so the model can be extended.
3. **Collect successful stationary shots.** Use the same ball type, fixed launch angle and goal opening height. Measure horizontal distance from the ball-release point to the opening. At several distances across the usable range, find an RPM that repeatedly scores and record the setting and observed motor speeds. There is one speed target per distance for the shared flywheel. Use at least two distances, with additional rows wherever the required RPM changes appreciably.
4. **Measure flight and command response timing.** Film successful shots at a known high frame rate. `flightTimeSec` is from the ball leaving the flywheels to crossing the goal opening: frame difference divided by frames/second. Measure the effective turret/flywheel command-to-response horizon **while continuously tracking** and enter it as `commandLatencySec`. A zero horizon means the commanded angle and RPM respond instantly, so the solver uses the robot's current state. Keep this value unmeasured (`NaN`) until response has been characterized; enable moving shots only after validating that effective horizon in actual moving shots. Separately measure transfer-feed-to-exit transit with the latch already open, including subsequent queued balls, to establish how long an in-transit ball can still emerge after feeding stops. This feeder transit is not a solver configuration value: adding it on every tracking update would predict ahead again for balls already in transit. Latch opening has its own `OuttakeConstants.latchOpenSettleSec`.
5. **Measure turret response.** Verify direction, mechanical aiming trim, gearing, servo mapping and safe travel limits in `OuttakeConstants`. Measure loaded sweeps at different angles. Set `turretDegreesPerSec` to a conservative rate the turret can actually sustain and `turretSettleSec` to the extra time it needs to finish settling. Optional analog angle feedback is supported through `TurretAngleFeedbackConfig`. Set the configured hardware name, measure `zeroVoltage` with the physical shooter pointing robot-forward, and measure `degreesPerVolt` including gearing and direction. Positive angles are counterclockwise viewed from above. Set `minimumVoltage` to the lowest valid reading, then enable feedback and restart the OpMode. Defaults keep feedback disabled with an empty hardware name and unmeasured calibration values. Invalid measurements block feeding. Without feedback, readiness uses the calibrated travel estimate; the camera's capture-time angle is trusted only after the turret is quiet and settled, so rapid sweeps or continuous turret motion can block observations and feeding. With measured feedback, capture-angle history can continue during motion, while firing still requires the measured angle to meet aiming and settling limits.
6. **Validate odometry and motion.** Check measured forward/sideways travel and turns against the field. After stationary shots work, test moving toward, away from and sideways to the goal, then turning. Set speed, turn-rate and acceleration limits to the region where shots remain reliable. The solver assumes constant velocity over the effective command-response horizon and ball flight; abrupt motion can invalidate that prediction. Keep `motionAllowed = false` until the continuous response horizon and motion limits have been validated.

For collection, select **Automatic Shot Calibration**. Before START, choose Red with D-pad left or Blue with D-pad right. Triangle/Cross adjusts the selected RPM by ±50; left trigger toggles the flywheel, left bumper manually shoots/cancels, and right trigger runs/stops intake. The mode shows commanded and actual RPM for both shooter motors, estimated robot-center distance and opening height, and records a shooter-log session. Use a tape measurement from the release point for the table distance. Driver Station STOP ends collection and restores the previous normal shooter RPM.

The [video review](shot-video-review.md) records the 90 cm timed clips and the separate successful 25° turret shot after a 66 cm move to the right. For a second row, record that position's measured release-to-opening distance, successful RPM setting and flight time. Use official FTC game balls for both trials.

Fill this template with measurements; keep all three arrays in the same row order:

| Horizontal distance (in) | RPM setting | Observed motor RPM range | Release-to-opening flight time (s) | Goal opening height (in) | Successful / attempted shots |
| --- | --- | --- | --- | --- | --- |
| | | | | | |
| | | | | | |
| | | | | | |

Use one verified common RPM per distance for `rpm`. Distances must increase strictly; RPM and time must be positive. The solver interpolates between rows and refuses shots outside the calibrated effective range. Robot motion can make the required effective range differ from the measured geometric distance.

## Configuration inputs

| Fields | What to enter or verify |
| --- | --- |
| `GoalCameraCalibration.cameraOnTurret`, `mountingConfirmed` | Keep turret mounting enabled for your robot; confirm only after measuring and checking the mounting transform. |
| `GoalCameraCalibration.cameraYawAtTurretZeroDeg`, `cameraUpwardPitchDeg`, `cameraClockwiseRollDeg`, `cameraHeightIn` | Lens viewing yaw at turret zero, upward pitch, clockwise optical roll and height above the floor. Roll is viewed looking forward from the camera. |
| `GoalCameraCalibration.cameraForwardFromPivotIn`, `cameraLeftFromPivotIn`, `pivotForwardIn`, `pivotLeftIn` | Lens position relative to the rotating turret pivot, plus the pivot position relative to the localization origin. |
| `distanceInches`, `rpm`, `flightTimeSec` | Matching arrays from successful stationary shots; at least two rows. Distance is horizontal, time is release-to-opening, RPM is actual flywheel RPM. |
| `calibrationGoalHeightInches`, `goalHeightToleranceInches` | Intended aim-point height for the table and the height variation that still scores reliably. The recorded 135 cm reference is not yet confirmed as the opening centre. A tipped goal outside this tolerance blocks shooting; a separate height-aware calibration/model is needed for a wider variation. |
| `calibrationReleaseHeightInches` | Confirmed fixed release height of 31 cm, recorded as context for this empirical shot table. It is not a camera-height setting or a ballistic angle calculation. |
| `commandLatencySec` | Measured effective turret/flywheel command-to-response horizon while continuously tracking. Zero represents an instantaneous current-state solution; leave `NaN` until measured. Feeder transit is excluded. |
| `shooterForwardInches`, `shooterLeftInches` | Turret pivot/release offset from localization origin; forward and left are positive. |
| `maximumRpm` | Highest permitted RPM validated for this launcher. Every table RPM must be at or below it. |
| `maxRobotSpeedInchesPerSec`, `maxAngularSpeedRadPerSec` | Validated translation and absolute chassis turn-rate bounds. Both must be finite and positive, including for stationary-only operation. |
| `maxAccelerationInchesPerSec2` | Validated translational acceleration bound; required when moving shots are enabled. |
| `turretDegreesPerSec`, `turretSettleSec` | Measured conservative turret travel rate when no angle feedback is connected, plus extra settling time. Settling time is required with feedback too. |
| `TurretAngleFeedbackConfig.enabled`, `hardwareName`, `zeroVoltage`, `degreesPerVolt`, `minimumVoltage` | Optional analog turret-angle sensor: disabled by default, name empty, zero/slope unmeasured (`NaN`), minimum voltage 0. Physical zero points robot-forward; positive angles are counterclockwise and slope includes gearing. Measure the calibration before enabling, then restart the OpMode. |
| `aimToleranceDeg`, `rpmToleranceFraction`, `readyHoldSec` | Allowed angle error, allowed fractional error for each motor relative to the target RPM, and how long readiness must remain satisfied before feeding. Validate the provided defaults on the robot. |
| `maxPoseAgeSec`, `maxVisionAgeSec` | Maximum odometry/velocity age and accepted alliance-observation age. Vision age includes camera latency; validate these against actual capture rate and telemetry. |
| `calibrationConfirmed`, `motionAllowed` | Confirm the populated stationary calibration first; enable moving shots only after validating motion limits. |

## Current vision assumptions to confirm

Your red goal uses tags **34–37**, and the automatic red mode keeps this cluster selected across midfield. The existing BIOBUZZ geometry uses Limelight **pipeline 3** and **3.25-inch** tags. Official manual section 9.9/Figure 9-15 confirms that size and the **13-inch outer-tag centre span**; both already match the code. The tag-to-aim-point geometry and actual mounting transform still need validation. Confirm the blue goal IDs before enabling automatic blue shooting.

Live inspection on 2026-11-16: the attached Limelight was found at `172.29.0.1`, with its configuration interface on port 5801 and direct video on port 5800. At the end of inspection, pipeline 3 was running AprilTag Classic 36h11, marker size 82.55 mm, with Full 3D Targeting enabled and zero point-of-interest offsets. These are observed settings; the physical printed marker size still needs verification. The interface reported target ID 36. The team confirmed this is the intended Red goal and corrected its IDs to 34–37; the automatic red and calibration modes now keep that cluster selected. The stream initially appeared inverted with Upside-Down orientation; verify the current image orientation on the physical turret before confirming the transform.

Only accepted observations from the selected cluster refresh automatic-shot visibility. Automatic TeleOps accept one relevant 3D tag, confirmed across consistent camera frames; regular modes retain the existing two-tag requirement. Turret-camera processing uses the camera capture-time angle, rather than the latest commanded angle. Unknown or stale angle history blocks that observation. Saved goal coordinates or unrelated tags alone do not permit automatic feeding.

The moving-camera path uses calibrated analog feedback when enabled; otherwise it relies on a conservative modeled angle and waits during fast turret motion. Validate a bounded range of driving and turning speeds before enabling moving shots. Feedback improves angle knowledge; it does not establish shooting accuracy at arbitrary speed or acceleration.

## Software checks

Run host-side numerical, vision and controller regression checks from the repository root:

```sh
./tools/test-automatic-shooting.sh
```

Compile the robot code with JDK 17 selected through `JAVA_HOME`:

```sh
./gradlew :TeamCode:compileDebugJavaWithJavac
```

Reproduce the CAD measurement from the same STEP export (Python 3 and NumPy):

```sh
python3 tools/measure_step_mounts.py /path/to/Simplic1ty.step --output docs/robot-cad-measurements.json
```

The extractor verifies this export's SHA-256 before resolving its assembly and feature IDs; a changed assembly export needs renewed feature and unit checks.

These checks verify software behavior. Scoring accuracy, physical turret arrival and the usable motion envelope require the field measurements above.
