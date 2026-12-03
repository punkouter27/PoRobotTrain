# PoRobotTrain — Product Requirements Document

Status: draft for owner review · 2026-11-30 · implementation-agnostic (no frameworks, storage or architecture here)

> **2026-12-03 owner decision:** PoRobotTrain no longer trains or evaluates brains. All training and the certified
> evaluation run in PoPunkouterSoftware (`docs/unite/tools/unite_train.py`, `unite_eval.py`); this app observes,
> diagnoses and deploys the finished brains. Training stories below are fulfilled there, not in this app.

## 1. Executive summary and vision

**Problem.** Owning a Unitree R1 does not tell you how to give it new behaviours, or whether it is healthy enough to
try them. Trying an untested behaviour on the physical robot is risky, and there is no single place to check the
robot, teach it something, watch the result in simulation and in real life side by side, and then let it run free.

**Solution.** One operator app where the **virtual robot** (left) and the **real robot** (right) are shown side by
side, with the real robot's live joint positions mirrored on screen. The owner works through a safe ladder:

1. **Diagnose** the real robot.
2. **Prove the basics** with simple hand-written (heuristic) behaviours.
3. **Stand behaviours**: train simple behaviours made for the robot on its stand (for example, the head follows a
   ball), check them on the virtual robot, then on the real robot on its stand, then sign them off.
4. **World behaviours**: full UNITE behaviours trained for the real world. They are proven the same way, then the
   owner takes the robot off the stand, copies the behaviour onto it and triggers it from the app. The same
   behaviour file also plays in the owner's other UNITE-framework apps.

### Two kinds of behaviour

| | **Stand behaviour** | **World behaviour** |
|---|---|---|
| Made for | the R1 hanging on its stand | the R1 free on the ground |
| Examples | head follows a ball, look around, nod | whole-body skills: balance, walk, gestures while standing |
| Powers on the real robot | only the joints it needs (head first) | the whole body, off the stand only |
| Training | short (minutes) | long (hours), across the full range of real-world conditions |
| Can leave the stand | never | yes, after it is stand-proven |
| Runs in other UNITE apps | no (marked not portable) | yes (marked portable) |
| Plays in the web 3D viewer | yes, on the stand model | yes, in any environment |

A behaviour's kind is fixed when it is created and shown everywhere it appears. A stand behaviour cannot be relabelled
as a world behaviour; it has to be retrained as one.

The web app's **3D viewer** (three.js on WebGPU) plays the same ONNX behaviours on the R1 model, for showing and
exploring them. It never touches the real robot.

**Value.** Safety first: nothing reaches the real robot unless it has passed on the virtual robot, on the real robot on
its stand, and the owner's own check. It also teaches: anyone can see what a behaviour does in simulation and in real
life at the same moment.

## 2. Personas

| Persona | Who | Goals | Pain points | Motivation |
|---|---|---|---|---|
| **Owner-operator** (primary) | Owns the R1; runs every session; the only person who moves the real robot | Keep the robot healthy; add behaviours safely; eventually run them off the stand | Fear of damaging the robot; opaque robot state; long trial-and-error | A capable robot that does new things without breaking |
| **Curious learner** (secondary) | Interested in how you give an R1 behaviours; may watch over the owner's shoulder or use the app with only the virtual robot | Understand the path from "an idea" to "the robot does it" | Robotics tooling is expert-only | Seeing the same behaviour in simulation and in real life |
| **Scene viewer** (tertiary) | Watches behaviours in the 3D scene player | See behaviours in nice-looking, varied environments | — | Showcase and exploration |

## 3. Epics and prioritised user stories

Priority: **P0** = MVP (stand stage), **P1** = next version (off-stand), **P2** = later.

### Epic A — See both robots (P0)

- **A1** As an owner, I want the virtual robot on the left and the real robot on the right, so that I can compare them at a glance.
  - The real-robot side shows the physical robot's live joint positions, refreshed often enough to look smooth.
  - A clear badge always says whether the real robot is connected or not.
  - With no real robot connected, the right side says so plainly and the virtual side still works fully.
- **A2** As an owner, I want to see when the two robots disagree, so that I notice problems early.
  - Joints that differ beyond a tolerance, are near a limit, or run hot are highlighted on the real-robot side.

### Epic B — Stop (P0)

- **B1** As an owner, I want a big red STOP button on the real-robot side, so that I can halt the physical robot instantly.
  - It lives on the real-robot side only (there is no separate app-wide stop button); it is visible there in every
    state (idle, running, checking, copying) and on every screen that shows the real robot.
  - One press (or one key) is enough; no confirmation.
  - On the stand: the robot stops the behaviour and goes to a safe, soft (damped) state.
  - Off the stand: the robot stops the behaviour, holds its posture, then lowers itself safely; it never drops limp.
  - The app always confirms whether the stop reached the robot; if not, it tells the owner to use the hardware stop on the remote.
- **B2** As an owner, I want the stop to also cancel anything queued for the real robot (a pending run, a copy in progress), so that nothing restarts on its own.
- **B3** As an owner, I want the virtual side to have its own ordinary Cancel / Stop controls for training and simulation runs, so that the red STOP means only "the physical robot".

### Epic C — Diagnostics (P0)

- **C1** As an owner, I want a diagnostics run that checks connection, battery, motor temperatures, joint ranges and sensors, so that I know the robot is fit before moving it.
  - Each check is pass / warn / fail with a plain-language reason.
  - Diagnostics are read-only: nothing moves.
  - The result is saved with a date so I can compare sessions.
- **C2** As an owner, I want the next stages to stay locked until diagnostics pass, so that I can't skip the check by accident.

### Epic D — Heuristic behaviours (P0)

- **D1** As an owner, I want a few simple hand-written behaviours (for example, look left/right, nod), so that I can prove the robot moves as commanded.
  - Each runs on the virtual robot first, then on the real robot on the stand.
  - Only the joints the behaviour needs are powered; everything else stays soft.
  - The app records whether the real robot followed the virtual robot within tolerance.
- **D2** As an owner, I want the training stage to stay locked until at least one heuristic behaviour has passed on the real robot.

### Epic E — Train stand behaviours (P0)

- **E1** As an owner, I want to pick a simple stand behaviour (for example, the head follows a ball) and train it, so that the robot learns it instead of being hand-coded.
  - It is created as a **stand behaviour** and labelled "stand only · not portable".
  - Training happens in simulation; the app shows progress and an estimated time left; training can be cancelled.
  - A failed or cancelled training never replaces the current good version.
- **E2** As an owner, I want each trained behaviour to pass three gates in order, so that only proven behaviours move forward:
  1. **Virtual pass**: it meets its score on the virtual robot.
  2. **Physical pass**: on the real robot on its stand, the real joints follow the virtual robot within tolerance.
  3. **Owner verification**: I watch it and mark it **stand-proven**.
  - Each gate records who, when and the result; failing a gate sends it back without deleting it.
- **E3** As a learner, I want to see a trained behaviour run on both robots side by side, so that I understand what training produced.

### Epic F — Behaviour library (P0)

- **F1** As an owner, I want a library of all behaviours with their kind (heuristic / stand / world), version, gate status, where they are allowed to run (virtual only / stand / off-stand) and whether they are portable to other UNITE apps, so that I always know what is safe to use.
- **F3** As an owner, I want to filter the library by stand vs world behaviours, so that the two families never get mixed up.
- **F2** As an owner, I want old behaviours to keep working without being changed, so that past results stay reproducible.

### Epic G — World behaviours (P1)

- **G0** As an owner, I want to train a world behaviour across the full range of real-world conditions, so that it works off the stand and in my other UNITE apps.
  - Training shows progress and may take hours; it earns "portable" only if it passes every real-world condition check.
  - It must still pass the three gates; on the stand, the real robot is only asked to do the safe part of it (the joints that can move while hanging).
- **G1** As an owner, I want to copy a stand-proven world behaviour onto the robot, so that it can run without the stand.
  - Only stand-proven **world** behaviours can be copied for off-stand use; stand behaviours never can.
  - The robot confirms it received exactly the file that was proven.
- **G2** As an owner, I want to trigger a copied behaviour from the real-robot side of the app after I take the robot off the stand, so that I stay in control.
  - Before starting, the app asks me to confirm the robot is off the stand and the area is clear.
  - The red STOP is visible the whole time.
- **G3** As an owner, I want to use a portable world behaviour's file in my other UNITE-framework apps unchanged, so that one training serves every app.
- **G4** (P2) Trigger behaviours from the robot's own remote.

### Epic H — 3D scene player (P1)

- **H1** As a scene viewer, I want to play proven behaviours on the high-fidelity rigged R1 in several environments (flat ground, bumpy ground and others), so that I can see how they hold up.
- **H2** The scene player only plays behaviours; it never trains and never connects to the real robot.

## 4. Core workflows and state machines

### 4.1 Session ladder

```
Connect ──► Diagnostics ──pass──► Heuristics ──one passes on real──► Train on stand ──► Library ──► (P1) Off-stand
               │ fail                                                                           
               └──► fix and re-run          (each stage unlocks the next; the virtual side is always usable)
```

### 4.2 Behaviour lifecycle

```
Draft ─train─► Trained ─virtual pass─► Virtual-passed ─physical pass (on stand)─► Physical-passed
   ▲              │ fail                    │ fail                                     │
   └──────────────┴─────────────────────────┴──────── back to Virtual-passed ◄── owner rejects ┤
                                                                                       ▼ owner verifies
                                                                                 Stand-proven
                                                                                       │ (P1, off-stand kinds only)
                                                                                 Copied to robot ─► Running off-stand
```

Retraining makes a new version. Making a not-yet-proven version active over a stand-proven one needs an explicit
confirm (it has to be active for its stand run); the proven version stays in the history to switch back to.

### 4.3 Real-robot session states

```
Disconnected ⇄ Connected (watching only) ─► Ready (diagnostics passed) ─► Running ─► Stopped (safe) ─► Ready
                                                                     any state ── STOP ──► Stopped (safe)
                                                                     link lost while Running ──► Stopped (safe)
```

## 5. Scope

**In scope: MVP (stand stage)**
- Side-by-side virtual and real robot, with a live joint mirror and a connection badge
- Red STOP on the real-robot side (only there)
- Read-only diagnostics, with saved results
- Simple heuristic behaviours on the virtual robot and on the real robot on its stand
- Training **stand behaviours** (head follows a ball first), with the three-gate promotion
- Behaviour library with versions, gate status and the stand / world split
- Full use without a real robot (virtual-only mode)

**Next version (P1)**
- Training **world behaviours** (long, full real-world range, portable)
- Copying stand-proven world behaviours to the robot; triggering them off the stand from the app
- Using portable world behaviours in the owner's other UNITE apps
- The 3D scene player with selectable environments

**Out of scope / later**
- Triggering behaviours from the robot's remote (P2)
- "Explain what the brain sees and decides" views
- Multiple users, sign-in, remote (internet) control
- Building new 3D scenes
- Changing or upgrading old behaviours

## 6. Business rules and invariants

1. **Nothing physical moves unless the owner starts it.** Diagnostics and mirroring are read-only.
2. **Order is enforced.** Diagnostics, then heuristics, then training. A behaviour runs on the real robot only after it passed on the virtual robot.
3. **Three gates to stand-proven:** virtual pass, then physical pass on the stand, then owner verification. All three are required, in order.
4. **Only stand-proven world behaviours leave the stand.** Stand behaviours never do, and are never offered to other apps.
4a. **A behaviour's kind (stand / world) is fixed at creation.** Changing kind means training a new behaviour.
4b. **Only portable world behaviours go to other UNITE apps,** and only after passing every real-world condition check.
5. **Only the joints a behaviour needs are powered** on the real robot; all others stay soft.
6. **STOP always wins.** It is available in every state, needs no confirmation, and leads to a safe state (soft on the stand; hold-then-lower off the stand). A lost connection during a run is treated as STOP.
7. **What runs is exactly what was proven.** The robot refuses a behaviour whose content differs from the proven version.
8. **A failed training or gate never replaces a good version.**
9. **Old behaviours are kept as they are,** still runnable, never upgraded or promoted.
10. **One shared behaviour format.** Every new trained behaviour, stand or world, uses the one shared UNITE format, so the app, the robot and the scene player can all play it; "portable" is a separate earned mark.
11. **The scene player is simulation only.**
12. **Wording:** user-facing text says "virtual robot" and "real robot".

**Edge cases:** real robot disconnects mid-run (stop); diagnostics pass but a joint overheats during a run (stop, then
warn); the owner rejects a behaviour at verification (back to virtual-passed, with a note: it needs a new stand run); the robot already has an older
copy (show which version is on the robot); training runs for hours and the app is closed (training continues; the
result appears in the library).
