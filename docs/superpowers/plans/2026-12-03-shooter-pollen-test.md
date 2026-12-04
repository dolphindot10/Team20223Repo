# Shooter Pollen Test Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** A pollen only version of `TeleOp_ShooterFeedTest` with everything else the same.

**Architecture:** `TeleOp_ShooterPollenTest extends TeleOp_ShooterFeedTest` and sets one flag, `pollenOnly`. The two older OpModes check that flag.

**Spec (Vish, 2026-12-03):** "make a Pollen only Opmode with everything too"

## Global Constraints

- No commits. Nothing moves in INIT. The two older OpModes must behave exactly as before.
- Same save file and same config names.

## Review Focus

1. Triangle (nectar mode) and circle (save nectar) must do nothing.
2. After a shot it stays in pollen, with the pollen gaps.
3. Pollen gaps set once must be enough for every shot that run.

### Task 1: Pollen only OpMode

**Files (under `testing/`):** Create `TeleOp_ShooterPollenTest.java`. Modify `TeleOp_ShooterSpotTest.java` (flag, buttons, INIT table), `TeleOp_ShooterFeedTest.java` (default ball). Test: create `PollenTest.java`.

**Interfaces:** Produces `boolean pollenOnly = false` in `TeleOp_ShooterSpotTest`.

- [ ] **Step 1: Write failing tests:** INIT shows the pollen table and not the nectar one. START shows `MODE: POLLEN`. Triangle keeps `MODE: POLLEN`. Two shots in a row feed at `0.35` with the gaps set once. After a shot the screen says `shot done` and not `nectar`. Cross saves the shot. Circle does not change the SAVE message.
- [ ] **Step 2: Run `PollenTest`.** Expected: FAIL.
- [ ] **Step 3: Implement.**
- [ ] **Step 4: Run all six test classes.** Expected: 0 failed.
