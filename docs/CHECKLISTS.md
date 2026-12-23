# Checklists

## A. First bring-up (tonight / first thing at the event)

Do these **in order**. Don't move to the next step until the current one passes, and fix it with
the constant named next to the check. All constants are in `RobotConstants.java`.

**Config:** on the Control Hub, name the devices exactly:
`frontLeft frontRight backLeft backRight pinpoint flywheel intake transfer turret limelight`
(the Pinpoint is an I2C device "goBILDA Pinpoint Odometry Computer"; the Limelight is an Ethernet device).

| # | OpMode | Pass when | If not |
|---|---|---|---|
| 1 | Any OpMode, INIT | Every status line says `OK` | `FAILED ... not in config` → fix the name in the config |
| 2 | Test 1a: Drive Motors | A/B/X/Y each spin the **named** wheel and roll the robot **forward** | Wrong wheel → cable/port or names swapped. Backward → flip `*_REVERSED` |
| 3 | Test 1a (sticks) | Left stick up = straight forward, stick left = strafe left, right stick right = turn right (clockwise) | Strafe backwards → one side's wheels swapped front/back |
| 4 | Test 1b: Pinpoint | Status `READY`. Push forward 24" → X +24. Push left → Y up. Turn CCW → heading up | Flip `PINPOINT_X/Y_REVERSED`. Not READY → I2C cable/port |
| 5 | TeleOp | Field-centric: after Options, stick up always drives away from you, even after turning | Says `ROBOT (Pinpoint not ready!)` → step 4 |
| 6 | Auto: Leave (Timed) | Robot clearly leaves the start tile | Change `AUTO_TIMED_SECONDS` / `AUTO_TIMED_POWER` |
| 7 | Auto: Leave (Pinpoint) | Goes ~24" forward, straight, and stops | Drifts sideways → pod directions (step 4) |
| 8 | Test 2a: Flywheel | Launches OUT. Hold LB: peak 5000-6000 rpm. Presets reach READY within ~1.5 s | Backward → `FLYWHEEL_REVERSED`. Reads 0 while spinning → encoder cable |
| 9 | Test 2b: Intake + Transfer | RT pulls balls in. RB pushes toward the flywheel. LT spits a NECTAR out | Flip `INTAKE_REVERSED` / `TRANSFER_REVERSED` |
| 10 | Test 2a + hand-feed | Find the RPM that scores from each of your 2-3 spots | Write them into `RPM_CLOSE/MID/FAR` and `RPM_AUTO` |
| 11 | TeleOp shooting | Hold RB: feeds only when READY, rumble on ready. LB force-feeds | Feeds too early or late → `FEED_TOLERANCE` |
| 12 | Test 3: Turret | X = **~30° LEFT**. (Check this BEFORE dpad left/right) | Right → `TURRET_REVERSED`. Only ~15° → Axon is in 180° mode: reprogram it to 355°, or set `TurretMath.SERVO_RANGE_DEG = 180` (some unit tests assume 355 and will then fail). Until fixed, ±85° commanded is only ~±43° real |
| 13 | Test 3 | A + dpad up/down trims to exactly forward | Copy "Zero offset" into `TURRET_ZERO_OFFSET_DEG`, then **redeploy and recheck**: the live trim is lost when the app restarts |
| 14 | Test 3 | dpad left/right: reaches ±85° **without pulling wires**, smooth | Wires tight → lower `TURRET_SOFT_LIMIT_DEG`. Overshoots → lower `TURRET_MAX_DEG_PER_SEC` |
| 15 | Test 4a: HIVE Vision | Tags 30-45 listed. Upward CELL reads `UP`, downward reads `down`. Aim tx follows the upward CELL. Turn a tag upside down in front of the camera: `UP` must change to `down` | Always `UP` → turn on Full 3D in the pipeline. No tags → pipeline / camera tilt / exposure |
| 16 | Test 4b: Turret Tracking | HIVE near center, robot still, LB on: settles `ON TARGET` in ~1 s | "TURNED AWAY" → Back flips the sign. Copy into `TRACK_SIGN`, then **redeploy and recheck** (the live flip is lost on restart) |
| 17 | Auto Red/Blue: Track + Shoot + Leave | Aims, shoots preloads, leaves | Fall back to `Auto: Shoot + Leave` |

After a step passes and the constant is changed: **commit and tag** (`git tag bringup-step-N`).

## B. Before every match (pit → queue)

- [ ] Battery above 12.5 V, strapped down, connectors seated
- [ ] Control Hub + Driver Station connected; correct team / Wi-Fi
- [ ] Correct branch deployed (check the OpMode list)
- [ ] INIT TeleOp in the pit: every subsystem `OK`
- [ ] Flywheel encoder cable seated (most likely cable to come loose)
- [ ] Limelight Ethernet + power seated; LED on
- [ ] Turret wires slack at ±85°
- [ ] Choose the auto **for your alliance and partner**: Track+Shoot (best) → Shoot+Leave → Leave (Pinpoint) → Leave (Timed) (safest)
- [ ] `AUTO_START_DELAY_S` set if your partner needs to go first
- [ ] Preloads ≤ 4 total (G407)
- [ ] Robot placed **still** before pressing INIT on a Pinpoint auto (it calibrates the IMU)
- [ ] Turret facing roughly forward by hand (the Axon jumps to center on its first command at START)
- [ ] TeleOp preselected (autos do this). **Don't press INIT on TeleOp until the transition ends** (G403)
- [ ] Drivers: Options = reset heading (robot facing away from you), Back = field/robot toggle, gamepad 2 LB = force shoot

## C. After every match

- [ ] What went wrong? Write it in the change log in `COMP_DAY.md`, not from memory later
- [ ] Note any `FAILED` / `!!` lines seen on telemetry
- [ ] Check cables: flywheel encoder, Pinpoint I2C, Limelight Ethernet, turret servo
- [ ] Fix ONE thing, test it with its Test OpMode, tag the build

## D. Symptom → cause → fix

### Drive
| Symptom | Likely cause | Fix |
|---|---|---|
| Robot spins or arcs when pushing forward | One motor reversed | Test 1a, flip that `*_REVERSED` |
| Strafes diagonally | Wheel ports swapped front/back, or a roller worn | Test 1a: does each button spin the named wheel? |
| Field-centric goes the wrong way | Heading not reset, or heading sign backward | Options with robot facing away. Test 1b: CCW must increase heading |
| `ROBOT (Pinpoint not ready!)` | Pinpoint not READY | Test 1b status; reseat I2C. Drive in robot-centric meanwhile |
| Heading drifts over the match | IMU calibrated while moving | Keep the robot still at auto INIT; Options to re-zero |
| Sluggish / laggy | Loop time high | Check "Loop" ms (should be < 30). Limelight unplugged can slow things |

### Flywheel / feeding
| Symptom | Likely cause | Fix |
|---|---|---|
| `!! FLYWHEEL ENCODER READS 0` | Encoder cable out / wrong port | Reseat it. Meanwhile use LB force shoot |
| RB held, says `waiting for flywheel` forever | Never within 7% of target | Test 2a: does actual reach target? Preset above real max → lower it. Raise `FLYWHEEL_P` |
| RPM swings up and down at a steady target | P too high | Lower `FLYWHEEL_P` |
| Long pause between shots | Slow recovery | Raise `FLYWHEEL_P` a little, or raise `FEED_TOLERANCE` to 0.10 |
| Shots short/long | Wrong preset | Dpad trim live, then copy into the constant |
| Inconsistent shots | Battery low, or fed before READY | Fresh battery; use RB not LB |
| Balls jam at the transfer while intaking | Indexer pushes into a stopped transfer | Lower `INTAKE_POWER`; check mechanism |
| 5th ball picked up | No ball counter | Driver counts; LT spits it out (G407) |

### Turret
| Symptom | Likely cause | Fix |
|---|---|---|
| Turret jumps at START | Normal: Axon's first command goes to its center | Place it forward by hand before the match |
| Turret moves in INIT | Must never happen (G403) | Report it: something calls setTargetAngle in init |
| Turns ~½ of what's commanded | Axon in 180° mode | Reprogram to 355°, or set `TurretMath.SERVO_RANGE_DEG = 180` |
| Doesn't face forward at 0 | Zero offset | Test 3 trim → `TURRET_ZERO_OFFSET_DEG` |
| Pulls wires | Soft limit too large | Lower `TURRET_SOFT_LIMIT_DEG` |
| `AT LIMIT: turn the robot` | Target past ±85° | Driver turns the robot |

### Tracking (layer 4)
| Symptom | Likely cause | Fix |
|---|---|---|
| `TRACKING TURNED AWAY ... stopped` | Wrong `TRACK_SIGN` (or `TURRET_REVERSED`) | Test 3 step 12 first, then Back in Test 4b; copy the sign |
| `Hive not in view` | HIVE > ~25° from the turret, wrong pipeline, camera tilt | Aim roughly with the stick first; Test 4a |
| Locks onto the downward CELL | Full 3D off in the pipeline, or roll filter wrong at this mount | Test 4a: check UP/down labels with an upside-down tag |
| Hunts back and forth | Gain too high | Lower `TRACK_GAIN` |
| Jitters when on target | Deadband too small | Raise `TRACK_DEADBAND_DEG` |
| Overshoots after a big move | Servo lag | Raise `TURRET_SERVO_LAG_MS` |
| Tags flicker while turning | Motion blur | Lower exposure in the Limelight web UI |
| Shots miss left/right while ON TARGET | Camera vs shooter offset | Move the crosshair in the Limelight UI |
| Tracking makes things worse | Anything | Use plain `TeleOp` / `Auto: Shoot + Leave`. Tracking is optional |

### Autonomous
| Symptom | Likely cause | Fix |
|---|---|---|
| Robot doesn't move | Drive `FAILED`, or Pinpoint auto timed out | Check the init screen; use Leave (Timed) |
| Shoots but doesn't leave | Ran out of 30 s, or Pinpoint target already reached | Shorter `AUTO_FEED_TIME_S`; check direction |
| Stops partway, log says `Pinpoint lost while leaving` | Pinpoint cable came loose | Reseat I2C; use Leave (Timed) until fixed |
| Hits partner | Same path | `AUTO_START_DELAY_S`, or change `AUTO_LEAVE_LEFT_IN` |
| Twitches in the 8 s transition | TeleOp INIT pressed early | Wait until the transition is over (G403) |
