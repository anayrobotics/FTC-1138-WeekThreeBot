# Competition Day Guide (WeekThreeBot)

All of this code is **untested on the robot**. It's built so that when something breaks you can
(1) see *what* broke on telemetry, (2) test that one part alone, and (3) fall back to code that
doesn't contain the broken part at all.

## The layers (branches)

Each branch is the one before it **plus one thing**. If a layer misbehaves, deploy the layer below:
that code literally doesn't contain the broken feature.

| Branch | Adds | Comp OpModes | Test OpModes |
|---|---|---|---|
| `1-drive` | Mecanum drive, Pinpoint, field/robot-centric | `TeleOp`, `Auto: Leave (Timed)`, `Auto: Leave (Pinpoint)` | `Test 1a: Drive Motors`, `Test 1b: Pinpoint` |
| `2-shooter` | Flywheel, intake/indexer, transfer, gated + force shoot | + `Auto: Shoot + Leave` | + `Test 2a: Flywheel`, `Test 2b: Intake + Transfer` |
| `3-turret-manual` | Turret servo: manual stick + center button | (turret holds forward in `Auto: Shoot + Leave`; unpowered in the Leave autos) | + `Test 3: Turret` |
| `4-turret-tracking` | Limelight HIVE tracking (MainBot2027 logic) | + `TeleOp Red/Blue (tracking)`, `Auto Red/Blue: Track + Shoot + Leave` | + `Test 4a: HIVE Vision`, `Test 4b: Turret Tracking` |

`main` = `4-turret-tracking` (everything).

Even on `main` you don't need to switch branches for most failures:
- Tracking bad? Run plain **`TeleOp`** (no tracking) or **`Auto: Shoot + Leave`** (no vision).
- Pinpoint bad? Drive switches itself to robot-centric. Use **`Auto: Leave (Timed)`**.
- Flywheel encoder dead? Hold **gamepad 2 left bumper** (force shoot).
- A device missing or unplugged? Only that subsystem turns off; the init screen says which one and why.

Switch branches only when a layer **crashes** or does something unsafe even when you don't use it.

## Switching / deploying a branch

```bash
git status
```
Commit or stash any changes first (`git stash`). Then:
```bash
git checkout 3-turret-manual
```
Build and Run from Android Studio with the Control Hub connected. **Check the OpMode list on the
Driver Station matches the branch** (e.g. no "TeleOp Red (tracking)" on layer 3).

When something works, mark it so you can always get back:
```bash
git tag good-before-match-3
```
Back to it later: `git checkout good-before-match-3`.

## Rules for changing code at the event

1. **One change at a time.** Change one constant, deploy, test with the matching Test OpMode, then write it in the log below.
2. **Test OpMode first, then TeleOp.** If the Test OpMode fails, TeleOp will too, and the test has fewer things that can go wrong.
3. **Almost every fix is in `RobotConstants.java`.** Directions, names, RPMs and limits are all there, grouped by layer.
4. **Never edit code while in queue.** If there's no time to test, deploy the last tagged good build or drop a layer.
5. **Don't update the SDK, Driver Station or Control Hub firmware at the event.**
6. **Read the init screen every match.** Every subsystem shows `OK` or `FAILED <reason>`.

## Why the code is structured this way (debuggability)

- **Isolation:** each subsystem class owns its hardware and knows nothing about the others. Feeder doesn't know about the flywheel, and drive doesn't know about the Pinpoint. The OpMode connects them, so one subsystem's bug stays in that subsystem.
- **No crash on a missing device:** `Robot` builds each subsystem in its own try/catch. A missing config name gives `FAILED MissingDevice: 'turret' (ServoImplEx) not in config` instead of an OpMode crash.
- **One Test OpMode per subsystem,** using the same classes and constants as competition code. If the test passes, the subsystem is fine and the bug is in how the OpMode combines things.
- **Pure logic is unit-tested off the robot:** `TurretMath`, `TurretController`, `HiveAim` and `AngleHistory` (from MainBot2027) have JUnit tests. Run them on the laptop with no robot (below).
- **Telemetry says what's happening:** drive mode, flywheel actual/target/READY, feeder state (`waiting for flywheel` / `FEEDING` / `FORCE`), turret goal/model, tracking state, loop time.
- **Fallbacks:** timed auto with no sensors, robot-centric drive with no Pinpoint, force shoot with no flywheel encoder, manual turret with no camera.
- **No motion in init (G403):** the turret servo gets its first command at START.

Unit tests on the laptop:
```bash
./gradlew :TeamCode:testDebugUnitTest
```

## Change log (fill in at the event)

| Time | Branch | What changed | Tested with | Result |
|---|---|---|---|---|
| | | | | |
