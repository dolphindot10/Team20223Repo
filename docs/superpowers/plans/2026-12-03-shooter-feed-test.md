# Shooter Feed Test Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** A new test OpMode that does everything `TeleOp_ShooterSpotTest` does, plus spins the spindexer, sets the transfer for pollen or nectar, and feeds a ball only after the driver confirms it is in place. Battery voltage is saved with every shot.

**Architecture:** `TeleOp_ShooterFeedTest extends TeleOp_ShooterSpotTest`, so the working shooter code is reused. The old OpMode gets small `protected` methods the new one overrides. The transfer servo joins `ShooterTestSubsystem`; the spindexer uses the existing `SpindexerSubsystem`.

**Tech Stack:** Java, FTC SDK 12.

**Spec (Vish, 2026-12-03):**
- Record the battery in the table. Show a warning if `transfer_motor` is missing. No button list.
- Spin the spindexer. Transfer changes for pollen or nectar. Default is nectar, and it goes back to nectar after each shot.
- Driver picks the next ball, spins the spindexer, confirms the ball is in place, then feeds it. Transfer power is 35%.
- Build on top of the working shooter test.

**CAD facts (looked at, not changed):**
- Transfer: 1 motor with 2 in soft wheels, and 1 goBILDA dual-mode servo (2000-0025-0001) on a rack that fits it to the ball size.
- Spindexer ("Main Spin Boi"): 4 pockets, 2 servos, 3 REV Color Sensor V3. The config has no colour sensors, so the driver confirms by eye.

## Global Constraints

- No commits. Vish commits with GitHub Desktop.
- Nothing moves in INIT. Both flywheel motors stay FORWARD.
- Transfer power: `0.35`.
- New servo name: `transferServo`, type Servo. Not `transferServo1`, because the real `TransferSubsystem` moves that one in INIT.
- Comments short, lowercase, casual. Test numbers go in `TestConstants`.
- Laptop tests live in the scratchpad `spot/` folder. Run: `bash <full path>/spot/run.sh <TestClass...>`.

## Buttons (new ones only, the rest stay the same)

| Button | Does |
|---|---|
| square / triangle | next ball is pollen / nectar, moves the transfer and wheel gap to fit |
| left stick left/right | spin the spindexer while held |
| left stick up/down | adjust the transfer gap for this ball |
| create (left of the touchpad) | ball is in place: yes / no |
| hold R2 | feed at 35%. release = shot done, back to nectar |
| cross / circle | save the last pollen / nectar **shot** |

## Review Focus

1. Rows saved before this change have 6 columns. They must still load, with battery `none`, and not be lost on the next save. (Task 1)
2. After a pollen shot the robot is back in nectar mode. Saving pollen must still save that shot's own RPM, hood, gap, spot and battery. (Task 3)
3. Pressing square or triangle, or spinning the spindexer, while R2 is feeding must do nothing. (Task 3)
4. Spinning the spindexer or picking another ball after confirming must cancel the confirm. (Task 3)
5. R2 already held when the ball is confirmed must not feed until R2 is pressed again. (Task 3)

---

### Task 1: Battery in the table

**Files (under `testing/`):** Modify `ShotLog.java`, `TeleOp_ShooterSpotTest.java`. Modify `docs/LUT/Shooter_LUT_Data.xlsx`. Test: `ShotLogTest.java`, `TeleOpTest.java`, `Fake.java`.

**Interfaces:**
- Produces: `boolean ShotLog.save(boolean nectar, int spot, double distance, double rpm, double hood, double mover, double volts)`; `protected double volts()` in `TeleOp_ShooterSpotTest`, the lowest reading above 0 from `hardwareMap.getAll(VoltageSensor.class)`, NaN if none.

- [ ] **Step 1: Write failing tests.** `Fake.getAll` returns matching devices; `getVoltage` returns the public field `volts`. Update existing `save` calls and expected rows for the new column.
  - `save(false, 2, 31.4, 2800, 0.515, 0.5, 12.64)` then `get(false, 2)` is `pollen,C,31.4,2800,0.515,0.500,12.6`
  - a file row `pollen,B,23.2,2600,0.500,0.500` loads as `pollen,B,23.2,2600,0.500,0.500,none`, and is still there after saving spot A
  - screen shows `Battery: 12.6 V` in INIT and loop, and the table row ends `gap 0.502   12.6 V`
  - INIT without `transfer_motor` shows `transfer_motor NOT IN CONFIG, R2 wont feed`
- [ ] **Step 2: Run `ShotLogTest TeleOpTest`.** Expected: FAIL (compile error on the 7-value `save`).
- [ ] **Step 3: Implement.** Header becomes `ball,spot,distance_in,rpm,hood,mover,battery_v`. NaN saves as `none`. Add `boolean hasTransfer()` to `ShooterTestSubsystem`.
- [ ] **Step 4: Run all four test classes.** Expected: 0 failed.
- [ ] **Step 5: Add a "Battery (V)" column after the wheel gap on both sheet tabs.** First check that nobody has typed data in. If they have, add the column without touching their cells. Expected: the Constants formulas still point at the same columns.

### Task 2: Transfer servo and 35% power

**Files (under `testing/`):** Modify `ShooterTestSubsystem.java`, `TestConstants.java`. Test: `SubsystemTest.java`, `TeleOpTest.java`.

**Interfaces:**
- Produces: `void nudgeTransfer(double step)`, `double getTransfer()`, `boolean hasTransferServo()`. `setNectar(boolean)` now also moves the transfer servo to that ball's spot if it is known.
- Constants: `TRANSFER_SERVO_NAME = "transferServo"`, `TRANSFER_POLLEN_POS = Double.NaN`, `TRANSFER_NECTAR_POS = Double.NaN` (NaN = not found yet), `TRANSFER_STEP = 0.002`, `FEED_POWER = 0.35`.

- [ ] **Step 1: Write failing tests.**
  - `init` does not move `transferServo`
  - first `nudgeTransfer` goes to `0.5`, later ones step and clamp to 0 to 1
  - nudge in pollen to `0.4`, nectar to `0.6`; `setNectar(false)` sends `0.4`, `setNectar(true)` sends `0.6`
  - no servo in the config: no crash, `getTransfer()` is NaN
  - `feed(true)` sends `0.35`
- [ ] **Step 2: Run `SubsystemTest TeleOpTest`.** Expected: FAIL (no `nudgeTransfer`).
- [ ] **Step 3: Implement**, the same way the mover remembers a spot per ball.
- [ ] **Step 4: Run all four test classes.** Expected: 0 failed.

### Task 3: TeleOp_ShooterFeedTest

**Files (under `testing/`):** Create `TeleOp_ShooterFeedTest.java`. Modify `TeleOp_ShooterSpotTest.java`. Test: create `FeedTest.java`.

**Interfaces:**
- Consumes: Task 1 `volts()` and `save`, Task 2 `nudgeTransfer`, existing `SpindexerSubsystem.spin(double)`, `stop()`, `isConnected()`.
- Produces in `TeleOp_ShooterSpotTest`, with its behaviour unchanged: `protected void feedControls()` (R2 feeds), `protected void save(boolean nectar)`, `protected void write(boolean nectar, int spot, double rpm, double hood, double mover, double volts)` (the not-moved checks and the file save), `protected void showExtra()` (empty), `boolean feeding = false` (while true, square and triangle are ignored).

- [ ] **Step 1: Write failing tests in `FeedTest`.**
  - after START the screen shows `NECTAR`
  - left stick right at full sends both spindexer servos `0.5`; letting go sends `0`
  - R2 without confirming: transfer stays `0`, screen says `press create when the ball is in place`
  - confirmed but flywheel off: transfer stays `0`, screen says `turn the flywheel on first`
  - pick pollen, press create, hold R2: transfer gets `0.35`
  - release R2: transfer gets `0`, screen shows `NECTAR` and `BALL: not in place`, transfer servo is at the nectar spot
  - then cross saves the pollen shot with the RPM, hood, wheel gap, spot and volts from when R2 was pressed, even if RPM and spot changed after
  - cross with no pollen shot yet: `NOT saved, shoot a POLLEN first`
  - one test each for Review Focus 3, 4 and 5
  - spindexer missing from the config: no crash, screen says `Spindexer: NOT IN CONFIG`
  - `stop()` sends `0` to the flywheel, transfer and spindexer
- [ ] **Step 2: Run `FeedTest`.** Expected: FAIL (class not found).
- [ ] **Step 3: Implement.** The larger stick direction wins, so a diagonal push does one thing. Stick values under `0.2` count as 0. Spindexer power is stick x times `Constants.SPINDEXER_POWER`.
- [ ] **Step 4: Run all five test classes.** Expected: 0 failed, and `TeleOpTest` passes without changes in this task.
