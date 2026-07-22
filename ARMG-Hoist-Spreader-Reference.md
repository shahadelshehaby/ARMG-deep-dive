# ARMG Hoist (Z-Axis) & Spreader — Engineering Reference

**Scope:** ABB-automated Rail-Mounted Gantry (ARMG) cranes, DP World Jebel Ali (Terminals 2/3/4)
**Axis covered:** Hoist / vertical lift-lower (Z-axis) **and** the Spreader — combined in one document since they are mechanically joined via the headblock/rope connection. Gantry (X) and Trolley (Y) are covered in separate documents; content here is hoist/spreader-specific, with shared infrastructure (common DC bus, PLC/communication architecture) mentioned only where genuinely relevant.
**Status:** Living document — built from a DP World Forsa internship presentation/report plus supplementary engineering research. Sections will be extended as more source material becomes available.
**Confidence key:**
- 🟢 **Confirmed** — stated directly in the internship report/presentation, or in a named ABB/vendor source
- 🟡 **Representative** — from a named comparable installation/vendor (e.g. Bromma, ABB patents), used to bound expectations
- 🔴 **Estimate** — general industry/engineering value, no primary datasheet located
- ⚪ **Unverified** — appears in source material but could not be independently confirmed

---

## Table of Contents

1. [System Overview](#1-system-overview)
2. [Hoist Mechanical Components](#2-hoist-mechanical-components)
3. [Spreader Mechanical Components](#3-spreader-mechanical-components)
4. [Closed-Loop Control — Full Signal Path](#4-closed-loop-control--full-signal-path)
5. [Electrical Power Path](#5-electrical-power-path)
6. [PLC Control System & Logic](#6-plc-control-system--logic)
7. [Drives (VFDs)](#7-drives-vfds)
8. [Motors](#8-motors)
9. [Gearboxes / Drum & Rope Reeving System](#9-gearboxes--drum--rope-reeving-system)
10. [Feedback / Sensors](#10-feedback--sensors)
11. [Braking Systems](#11-braking-systems)
12. [End-Stop Protection & Safety Limits](#12-end-stop-protection--safety-limits)
13. [Spreader Attitude Control (Trim / List / Skew)](#13-spreader-attitude-control-trim--list--skew)
14. [Communication & Control Stacks](#14-communication--control-stacks)
15. [Glossary](#15-glossary)
16. [Source Confidence Log](#16-source-confidence-log)

---

## 1. System Overview

The **hoist** is the **Z-axis** motion: vertical lift/lower of the spreader and container. The **spreader** is the tool suspended from the hoist ropes via the headblock that grips the container. They are treated together here because attitude correction (trim/list) is physically achieved through the hoist's rope geometry, not a separate mechanism.

| Axis | Common name | Motion | Covered in this doc |
|---|---|---|---|
| X | Gantry / long travel | Entire crane rolls along ground rails | ❌ Separate doc |
| Y | Trolley / cross travel | Trolley + spreader move laterally | ❌ Separate doc |
| **Z** | **Hoist** | **Spreader + container raised/lowered vertically** | ✅ **Yes** |
| — | **Spreader** | **Container-gripping tool suspended from the hoist** | ✅ **Yes** |

The hoist is the **final-approach axis** of a pick/place cycle: gantry and trolley position the crane over the target row/bay, then the hoist performs the controlled descent, while the spreader's attitude-control loop (LPS, [§13](#13-spreader-attitude-control-trim--list--skew)) keeps the box level and square for a soft landing.

### 1.1 Quick specs

| Parameter | Value | Confidence |
|---|---|---|
| Hoist motors | 2 (one per drum end) | 🟢 (internship report) |
| Motor rating | ~400 kW each | 🟢 (internship report) |
| Drive control | Separate inverters per motor, master/follower load-sharing | 🟢 report / 🟡 mechanism detail |
| Travel range | 0–22 m | 🟢 (internship report) |
| Hoist speed (industry-typical range) | ~50–120 m/min, load-dependent (empty ≫ loaded) | 🔴 |
| Axis angular tolerance | ±0.5 mrad | 🟢 (internship report) |
| Spreader trim/list tolerance | ≈±5 mrad | 🟢 (internship report) |
| Micro-motion fine positioning | ±200 mm each axis (new-build) | 🟢 (internship report) |
| Twistlocks | 4, each with a lock sensor | 🟢 (internship report) |
| Thruster brakes (hoist) | 2 | 🟢 (internship report) |
| Spreader actuation | All-electric (telescope, twistlocks, flippers) | 🟢 (internship report) |
| Attitude sensor | ABB LPS (camera + infrared markers) | 🟢 (internship report + ABB patents) |

---

## 2. Hoist Mechanical Components

### 2.1 Component breakdown

| Component | Function | Detail | Confidence |
|---|---|---|---|
| Hoist drum | Stores/guides rope, converts rotation to rope payout | Grooved cylindrical drum; groove pitch ≈1.05–1.20 × rope diameter; commonly a **double rope-system drum** (one system per headblock side) enabling differential payout for trim | 🔴 |
| Wire rope | Suspends the headblock/spreader | Rotation-resistant / low-rotation multi-strand construction (keeps spreader from spinning); typically ~30–40 mm diameter | 🔴 |
| Reeving system | Multiplies mechanical advantage, distributes load across falls | Commonly **8-fall arrangement** (two rope systems × 4 falls each) | 🔴 |
| Sheaves (headblock) | Redirect rope falls into the headblock's 4 suspension points | Two pairs of cable sheaves at a distance from each other longitudinally | 🟡 (patent-sourced) |

### 2.2 Key dimensional relationships

| Relationship | Formula | Confidence |
|---|---|---|
| Drum/sheave-to-rope diameter ratio (ISO 4308) | D/d ≈ 22–25 for heavy (M6–M8) container-hoist duty | 🔴 |
| Rope bending diameter | `D = (D/d) × d` | 🟢 (formula) |
| Minimum rope diameter (ISO 4308) | `d_min = C·√S` (S = max single-fall tension, C = duty-class selection factor) | 🟢 (formula) |
| Design/safety factor Zp (rope breaking force ÷ static tension) | ~5–9 for hoist duty (FEM/ISO range 3.55–9.0 across M1–M8) | 🔴 |
| Tension per fall | `S = W_total / (n_falls · η)` | 🟢 (formula) |
| Load lift per drum revolution | `πD_drum / n_falls` | 🟢 (formula) |
| Rope speed vs load speed | `rope speed = n_falls × load speed` | 🟢 (formula) |

### 2.3 Worked example (illustrative — not measured on these cranes)

| Step | Calculation | Result |
|---|---|---|
| Total suspended weight | Container + spreader + headblock | ~50 t (assumed) |
| Tension per fall (8 falls, η=0.95) | `500,000 N / (8 × 0.95)` | **≈65.8 kN per fall** |
| → drives | ISO 4308 minimum rope diameter selection | (see §2.2 formula) |

> **Why this matters:** the fall count and per-fall tension set the rope diameter, which sets the drum/sheave diameter (via D/d), which sets the gearbox torque requirement ([§9](#9-gearboxes--drum--rope-reeving-system)) — everything downstream traces back to this reeving arithmetic.

---

## 3. Spreader Mechanical Components

### 3.1 Component breakdown

| Component | Function | Detail | Confidence |
|---|---|---|---|
| Telescopic beam | Adjusts spreader length for different container sizes | Box-section telescoping arms; 20'→40' in ~22 s (Bromma YSX-class reference) | 🟡 |
| **Twistlocks (4)** | Rotating locking heads engage corner castings to secure the container; each has a lock sensor | 90° rotation to lock; electric motor drives rotation via gearbox + rods (typ. ~0.37 kW × 2 motors, Bromma reference) | 🟢 report / 🟡 mechanism |
| Landing / guide pins | Short pins that locate corner castings and steady the box during first contact | Landed-pin sensors confirm seating before further lowering ("soft landing" reference, distinct from hoist height encoder) | 🟢 (internship report) |
| Flippers / side guides | Hinged guides that fold down to center the spreader over the container; positions monitored | Electrically actuated on new-build ABB cranes; inductive position sensors | 🟢 report / 🟡 actuation detail |
| Headblock & rope connection | Links spreader to hoist ropes via the sheave/drum system | Structural frame carrying hoist-rope sheaves; connects to spreader via twistlock-type connectors (allows spreader change-out) | 🟢 (internship report) |
| Micro-motion / fine positioning | Small electric actuators for ±200 mm lateral/longitudinal adjustment; also used for skew/trim correction | New-build feature — see [§13](#13-spreader-attitude-control-trim--list--skew) | 🟢 (internship report) |
| Drop/umbilical cable & reeler | Supplies power/control signals from trolley to spreader; auto pays out/retracts with hoist | Tension/limit sensors interlock the hoist to stop on snag, slack, or over-travel | 🟢 (internship report) |

### 3.2 Actuation type — all-electric

| Aspect | Detail | Confidence |
|---|---|---|
| Telescope power | ~3.0 kW (Bromma YSX-class reference) | 🟡 |
| Twistlock power | 2 × ~0.37 kW (Bromma reference) | 🟡 |
| Energy vs hydraulic | Approx. 1/10 the power consumption of a comparable hydraulic spreader (Bromma) | 🟡 |
| Maintenance benefit | No hydraulic power pack, hoses, or cylinders — eliminates oil leaks and pressure-switch upkeep | 🟢 (internship report, contrast note) |

> **Retrofit contrast (brief, not the focus of this doc):** retrofit cranes typically use hydraulic actuation (power pack, hoses, cylinders) for telescope/flippers/twistlocks. ABB new-build spreaders use all-electric actuation throughout — the subject of this document.

---

## 4. Closed-Loop Control — Full Signal Path

This section traces **one complete hoist control cycle**, start to finish, with the spreader attitude loop running in parallel.

```mermaid
flowchart TD
    A["TOS: issues job"] --> B["XCC: block/bay/row + target height"]
    B --> C["PLC (§6): height error e = h_target − h_actual"]
    C --> D["PLC: shapes load-dependent motion profile (§4.2)"]
    D --> E["PLC → Hoist Drives: speed reference over PROFINET (§14)"]
    E --> F["ACS880 master/follower (§7): DTC converts to torque, accounts for gravity load"]
    F --> G["Motors + Gearbox + Drum (§8, §9): rope payout/reel-in"]
    G --> H["Physical motion: spreader + container rise/lower"]
    H --> I["Motor incremental encoder (§10): closes drive's inner speed loop"]
    H --> J["Drum absolute encoder (§10): reports h_actual in metres"]
    J --> C
    H --> K["LPS camera + IR markers (§13): parallel attitude loop, trim/list/skew"]
    K --> L["PLC: differential payout / micro-motion corrections"]
    D --> M["Overhoist / slack-rope / overspeed (§11, §12): can override at any point"]
    M --> N["Category-1 stop: drive ramps to zero, thruster brakes set (§11)"]
```

### 4.1 Step-by-step

| Step | Actor | Action | Output | Detail in |
|---|---|---|---|---|
| 1 | TOS → XCC | Job resolved to block/bay/row + target height | `h_target` | — |
| 2 | PLC | Computes height error `e_h = h_target − h_actual` (h_actual from drum absolute encoder) | Error signal | [§6](#6-plc-control-system--logic) |
| 3 | PLC | Shapes jerk-limited motion profile, applying **load-dependent speed limits** (empty faster, loaded slower, field-weakening torque reserve) | Speed reference profile | [§4.2](#42-load-dependent-speed-profile) |
| 4 | PLC → Drives | Sends speed reference over PROFINET to the master hoist drive; follower shares torque over the D2D link | Speed reference | [§14](#14-communication--control-stacks) |
| 5 | ACS880 (DTC) | Converts speed reference to torque reference, accounting for the gravity load torque `T_load = W·R_drum/(n_falls·i·η)` plus inertia | Torque command | [§7](#7-drives-vfds) |
| 6 | Motors → Gearbox → Drum | Torque multiplied by gear ratio; drum pays out/reels in rope | Physical motion | [§8](#8-motors), [§9](#9-gearboxes--drum--rope-reeving-system) |
| 7 | Motor incremental encoder | Reports real-time motor-shaft speed, closes the drive's inner loop locally | Speed feedback (fast, local) | [§10](#10-feedback--sensors) |
| 8 | Drum absolute encoder | Reports `h_actual` (metres) back to PLC — immune to gearbox backlash/rope-stretch ambiguity | `h_actual` (feeds back into Step 2) | [§10](#10-feedback--sensors) |
| 9 | LPS (parallel loop) | Continuously measures trim/list/skew/offset; PLC issues differential-payout and micro-motion corrections | Attitude correction | [§13](#13-spreader-attitude-control-trim--list--skew) |
| 10 | Overhoist / slack-rope / overspeed | Independently monitors; can override the speed reference at any point | Safe stop | [§11](#11-braking-systems), [§12](#12-end-stop-protection--safety-limits) |
| 11 | PLC → Drive → Brake | As `h_actual` converges on `h_target`, PLC commands ramp-to-zero (Category-1 stop); torque memory captures holding torque; thruster brakes set | Load held in position | [§11](#11-braking-systems) |

### 4.2 Load-dependent speed profile

| Condition | Behavior | Why |
|---|---|---|
| Empty spreader | Higher hoist speed (industry typical: ~2–2.5× loaded speed) | Field-weakening torque headroom available with no load |
| Rated load | Lower, capped hoist speed | Keeps torque in reserve within the field-weakening region |
| **ABB function name** | "Load Speed Control" — maximizes hoist speed for a given load while ensuring sufficient motor torque | 🟡 (ABB documentation) |
| **Smooth lifting** | Drive takes up rope slack under torque control *before* accelerating the load — avoids snatch loading | 🟡 (ABB documentation) |

---

## 5. Electrical Power Path

### 5.1 Chain overview

```mermaid
flowchart LR
    A["Incoming AC"] --> B["Transformer"]
    B --> C["ISU / AFE\n(active rectifier)"]
    C --> D["Common DC bus\n(shared: gantry / trolley / hoist)"]
    D --> E["Hoist Drive 1\n(master)"]
    D --> F["Hoist Drive 2\n(follower)"]
    E --> G["Motor 1\n(~400 kW)"]
    F --> H["Motor 2\n(~400 kW)"]
    G --> I["Gearbox + Drum"]
    H --> I
    I --> J["Rope reeving → Headblock → Spreader"]
```

### 5.2 Stage-by-stage detail

| Stage | Function | Confidence |
|---|---|---|
| Transformer → ISU/AFE | Same active-rectifier front end used across the crane's motions ([see gantry/trolley docs]) | 🟢 |
| **Common DC bus** | Shared across gantry, trolley, and hoist inverters | 🟢 |
| Hoist inverters (2) | One per motor, master/follower load-sharing (**not** independent operation — see [§7](#7-drives-vfds)) | 🟢 report / 🟡 mechanism |

### 5.3 Why the shared DC bus matters for hoist specifically

Regenerative energy from **controlled lowering** (the load overhauling the motor, Q4 quadrant — see [§8.2](#82-four-quadrant-operation)) feeds directly onto the common DC bus and can power a **simultaneously accelerating gantry or trolley motion** before any surplus is returned to the grid via the ISU/AFE. This is the same shared-bus principle described in the gantry and trolley docs, but the hoist is the axis most likely to be *generating* substantial regenerative power, since it moves the full suspended weight against gravity. 🟡

---

## 6. PLC Control System & Logic

| Item | Detail | Confidence |
|---|---|---|
| Motion/coordination PLC | ABB AC500 | 🟢 (consistent with gantry/trolley docs) |
| Safety PLC | ABB AC500-S, SIL 3 / PL e | 🟢 |
| **XCC (External Crane Controller)** | Receives block/bay/row position from TOS, coordinates gantry/trolley/hoist movements via the PLC; standalone system connected via Westermo switch to PLC over UDP | 🟢 (internship report) |
| Hoist-specific logic | Height-error computation, load-dependent speed profile shaping, coordination with LPS attitude loop, overhoist/slack-rope interlocks | 🟢 (internship report) |

---

## 7. Drives (VFDs)

### 7.1 Platform & arrangement

| Item | Detail | Confidence |
|---|---|---|
| Product family | ABB ACS880, Crane Control Program | 🟢 (consistent with gantry/trolley docs) |
| Motor count | 2 (one per drum end) | 🟢 (internship report) |
| Drive arrangement | **Separate inverters for independent, high-power control** | 🟢 (internship report — verbatim) |
| What this means mechanically | Each ~400 kW motor gets its own full-capacity inverter, but the two are coordinated as **master/follower over ABB's drive-to-drive (D2D) link** — not truly independent, since both drums are mechanically coupled through the rope/headblock/load | 🟡 (interpretation, consistent with ABB crane-drive practice) |

### 7.2 Four-quadrant operation

| Quadrant | Condition | Motor behavior |
|---|---|---|
| Q1 | Motoring / lift (loaded up) | Torque and speed both positive; draws power |
| Q2 | Regenerating during lift-deceleration | Braking a rising load; energy returns to DC bus |
| Q4 | Regenerating during controlled lowering (overhauling load) | Gravity drives the load down; motor acts as generator holding speed; `T_ovh = W·R_drum/(n_falls·i·η)` |
| Q3 | Power-lowering (light load / empty spreader) | Friction exceeds gravity; motor must actively drive the load down |

### 7.3 DTC on the hoist — the safety-critical distinction

| Statement | Detail | Confidence |
|---|---|---|
| DTC gives full torque at zero speed, with or without encoder feedback | General DTC capability | 🟢 |
| **ABB recommendation for hoist/crane/winch duty** | "It is recommended that a feedback device is used in crane, winch or lift control situations" | 🟢 (ABB documentation) |
| Why this differs from gantry/trolley | Gantry/trolley travel can use sensorless DTC (even ABB's sensorless anti-sway); a **loaded hoist holding at zero speed** needs the encoder for reliable zero-speed torque and safe brake hand-over | 🟡 |

### 7.4 Brake hand-over safety chain (DTC functions)

| Function | Role |
|---|---|
| **Torque Proving** | Confirms drive+motor can produce torque and the brake isn't slipping *before* the brake opens |
| **Torque Memory** | Re-applies the exact holding torque on brake release — no load drop or jerk |
| **Brake Matching / Speed Matching** | Continuously compares speed reference to actual shaft speed after the brake closes; if the brake slips, the drive restarts to hold the load electrically |

### 7.5 Regenerative braking during lowering

Per ABB, the regenerative front end returns energy "without an external dynamic braking resistor" — this energy is available to the shared DC bus ([§5.3](#53-why-the-shared-dc-bus-matters-for-hoist-specifically)). 🟢

---

## 8. Motors

### 8.1 Type & rating

| Parameter | Value | Confidence |
|---|---|---|
| Motor type | Three-phase squirrel-cage induction motor | 🟡 |
| Rated power | **~400 kW each** (2 motors, one per drum end) | 🟢 (internship report) |
| Poles / speed | 4-pole (~1490 rpm loaded) or 6-pole — typical for this class | 🔴 |
| Cooling | Force-ventilated (separately-driven blower) — needed because low-speed, high-torque, 4-quadrant duty generates heat with little self-cooling airflow | 🔴 |
| Duty classification | IEC 60034-1 intermittent-periodic (S3/S4/S5), high starts-per-hour, rated for **4-quadrant operation** | 🔴 |

### 8.2 Four-quadrant operation

See [§7.2](#72-four-quadrant-operation) table — motors must both motor (lift) and generate (controlled lowering), unlike gantry/trolley travel motors which primarily motor in both directions.

### 8.3 Operating equations

| Concept | Equation |
|---|---|
| Synchronous speed | `n_s = 120·f / p` |
| Slip | `s = (n_s − n) / n_s` |
| Rotor frequency | `f_r = s · f` |
| Air-gap torque | `T ≈ (3/ω_s)·(V²·(R_r/s)) / [(R_s+R_r/s)² + (X_s+X_r)²]` |

### 8.4 Worked lifting example (illustrative)

| Step | Calculation | Result |
|---|---|---|
| Load assumption | 40 t combined container + spreader | — |
| Hoisting speed assumption | 1.5 m/s (90 m/min) | — |
| Useful power | `P = m·g·v = 40,000 × 9.81 × 1.5` | **589 kW** |
| At drivetrain efficiency ~0.9 | `589 / 0.9` | **≈654 kW at motor shafts** |
| Installed capacity | 2 × 400 kW = 800 kW | Leaves field-weakening headroom for faster empty-hoist speed |
| Per-motor rated torque (400 kW / 1490 rpm) | `T = P/ω` | **≈2.56 kNm** |

---

## 9. Gearboxes / Drum & Rope Reeving System

### 9.1 Gearbox type & why it differs from gantry/trolley

| Parameter | Value | Confidence |
|---|---|---|
| Gearbox type | Helical or helical-planetary speed reducer | 🔴 |
| Gear ratio | Roughly **20–35:1** (high-torque, low-output-speed) | 🔴 |
| Why different from travel gearboxes | Hoist gearboxes see **much higher torque, lower output speed**, and — critically — must **statically hold a suspended load**, which gantry/trolley travel gearboxes never need to do | 🟢 (principle) |

### 9.2 Torque multiplication

| Relationship | Equation |
|---|---|
| Output torque | `T_drum = T_motor × i × η_gear` |
| Worked example (illustrative) | Half of a 50 t load through one drum's 4 falls ≈ 125 kNm at the drum; with 2×400 kW motors (~5.1 kNm combined at 1490 rpm), required ratio `i ≈ 125,000/(5,100×0.96) ≈ 25.5:1` |

### 9.3 Drum, rope & reeving (cross-reference)

See [§2.2](#22-key-dimensional-relationships)–[2.3](#23-worked-example-illustrative--not-measured-on-these-cranes) for the D/d ratio, rope selection, and fall-tension equations that determine the load this gearbox/drum assembly must handle.

---

## 10. Feedback / Sensors

### 10.1 Two feedback devices, two purposes

| Sensor | Mounted at | Role | Confidence |
|---|---|---|---|
| **Incremental encoder** | Motor shaft | Motor rotational speed — closes the drive's fast inner speed loop | 🟢 (internship report) |
| **Absolute encoder** | Drum axis | **Height value in metres** of the attached load (spreader) — immune to gearbox backlash/rope-stretch ambiguity | 🟢 (internship report) |

### 10.2 Key equations

| Purpose | Equation |
|---|---|
| Motor speed from pulses | `n = (pulses/s)/(PPR) × 60` rpm |
| Load height from drum rotation | `h = θ_drum × D_drum/(2·n_falls)` |
| Height gained per drum revolution | `πD_drum / n_falls` |

### 10.3 Additional sensing

| Sensor | Role | Confidence |
|---|---|---|
| Load weighing (motor torque/current or rope-tension) | Overload protection, TOS-manifest verification, feeds Load Speed Control ([§4.2](#42-load-dependent-speed-profile)) | 🟡 |
| Slack-rope detection | Prevents hoisting from a slack condition; also monitored via umbilical reeler tension sensors | 🟢 (internship report, umbilical portion) |

---

## 11. Braking Systems

### 11.1 Why hoist braking is uniquely safety-critical

Unlike a horizontal axis, a **failed hoist brake means the load free-falls.** Braking is therefore fail-safe (spring-applied, power-released) and redundant by design.

### 11.2 Two independent layers

| Brake type | Design | Count | Stop category | Confidence |
|---|---|---|---|---|
| **Thruster (service) brakes** | Spring-applied, electro-hydraulically released drum/disc brakes on motor shafts; thruster motor drives an impeller that hydraulically compresses the release piston against the spring; spring re-applies automatically on power loss | **2** (hoist) | **Category 1** — drive ramps to zero, then brake sets | 🟢 (internship report) |
| **Emergency brakes** | Independent hydraulic/mechanical units acting directly on the hoist drum | — | **Category 0** — immediate, on overspeed or power loss | 🟢 (internship report) |

### 11.3 Required holding torque

| Relationship | Equation |
|---|---|
| Holding torque at motor shaft | `T_brake ≥ SF × W·R_drum / (n_falls · i_gear · η_gear)` |
| Typical safety factor (SF) | 1.5–1.75 (FEM/DIN hoist practice) — often sized so **either single brake alone can hold** | 🔴 |
| Worked example (illustrative, continuing §9.2) | ~125 kNm at drum → ~5.1 kNm at motor shaft → each of 2 brakes sized ~1.6× ≈ 8.2 kNm equivalent | 🔴 |

### 11.4 IEC 60204-1 stop categories — implications for a loaded hoist

| Category | Description | Suitability for loaded hoist |
|---|---|---|
| **Category 0** | Immediate power removal (STO) | Fastest, but applies mechanical shock/snatch to ropes and structure on a heavy load — reserved for genuine emergencies |
| **Category 1** | Controlled deceleration, then brake sets, then power removed | **Preferred normal stop** for a loaded hoist — avoids shock loading |
| Category 2 | Controlled stop, power maintained | Generally not used as an e-stop for suspended loads — holding on drive power alone without a set brake is unsafe on power loss |

### 11.5 Overspeed protection

| Component | Detail | Confidence |
|---|---|---|
| Safe Speed Monitor | ABB SSM with FSO-21 safety module + FSE-31 safe encoder interface, SIL 3/PL e | 🟡 (ABB documentation) |
| Role | Trips the Category-0 emergency brakes to prevent runaway/free-fall — the single most important hoist-specific protection | 🟡 |

---

## 12. End-Stop Protection & Safety Limits

| Protection | Mechanism | Confidence |
|---|---|---|
| **Overhoist / overwind** | Prevents headblock/spreader crashing into the trolley at top of travel; layered: soft limit (drum absolute encoder) → hardware slowdown limit switch → safety-rated overtravel switch → mechanical stop | 🔴 |
| **Over-lower / slack-rope** | Prevents rope unspooling past the last dead-wraps (drums retain ≥2–3 dead turns); slack-rope switches and torque monitoring interlock the hoist | 🔴 |
| **Software / soft limits** | Derived from the absolute-encoder height; enforce stack-height and travel-envelope limits, feed Safely-Limited-Speed zones near travel ends | 🔴 |
| **Umbilical reeler interlock** | Tension/limit sensors on the drop cable stop the hoist on snag, slack, or over-travel | 🟢 (internship report) |

---

## 13. Spreader Attitude Control (Trim / List / Skew)

### 13.1 The TLS angles

| Angle | Definition | Tolerance | Corrected by |
|---|---|---|---|
| **Trim** | Tilt, fore-aft, kept near zero to prevent hard landings | ≈±5 mrad | Differential rope payout between drum ends |
| **List** | Tilt across the trolley span, balances corner loads | ≈±5 mrad | Differential rope length/tension (list actuator / micro-motion) |
| **Skew** | Plan-view rotation to align with container/chassis | Small angular limit | Micro-motion actuators |

### 13.2 Load Position Sensor (LPS) — hardware

| Component | Location | Confirmed? |
|---|---|---|
| LPS camera (infrared receiver) | Mounted on the **trolley** | 🟢 (internship report; designated **LPSX11** in a terminal-operator patent) |
| LPS markers (infrared transmitters) | Mounted on the **spreader headblock** | 🟢 report; marker **LMH100** confirmed in patent literature |
| Marker fixture / opto-sync / EI-sync (LMF100, LPS203, LRT100 per internship figure) | Camera assembly components | ⚪ **Unverified** — could not be confirmed in ABB literature; possibly post-2011 Konecranes-era part numbers (Konecranes acquired ABB's crane-systems business in Nov 2011) |
| Camera assembly contents | Camera, Ethernet switch, opto-sync module, EI-sync module, optical connections, power supply | 🟢 (internship report) |

### 13.3 Working principle

| Step | Description |
|---|---|
| 1 | Camera tracks the known geometric pattern of the IR markers on the headblock |
| 2 | A balanced spreader produces a known/expected pattern |
| 3 | Changes in the pattern's **size** → distance/height (cross-checked against drum absolute encoder) |
| 4 | Changes in pattern **lateral shift** → X/Y offset (sway) |
| 5 | Changes in pattern **in-plane rotation** → skew |
| 6 | Changes in pattern **keystone/vertical-offset distortion** → trim and list |
| 7 | LPS calculates trim, list, skew, offsets → streams to PLC for closed-loop corrections |

### 13.4 Geometric equations (photogrammetry)

| Purpose | Equation |
|---|---|
| Distance from marker separation | `Z ≈ f·L/p` (f = focal length, L = known marker separation, p = pixel separation in image) |
| Trim/list angle from differential height | `θ ≈ arctan(Δ/L)` |
| Skew | From in-plane marker-line rotation angle |

### 13.5 Correction control loop

| Channel | Correction mechanism | Equation |
|---|---|---|
| Trim | Differential rope payout between drum ends | `θ_trim ≈ (h_A − h_B)/L_container`; command `Δpayout = L·θ_error` |
| List | Differential rope length/tension (list actuator) | `θ_list ≈ Δ_side/W_container` |
| Skew | Micro-motion actuators, moving suspension corners in opposition | From LPS marker-line rotation |
| Lateral offset / sway | Gross error → trolley move; fine error (±200 mm) → micro-motion actuators | — |
| Control law | Proportional (or PI): `command = K_p · e(LPS)`, with anti-windup and actuator-limit checking; trim/list run at **lower gain** than skew to avoid exciting pendulum motion | 🟡 |

### 13.6 Accuracy

| Metric | Value | Confidence |
|---|---|---|
| Design intent | "Millimetric precision" at close range near landing | 🟢 (internship report) |
| Related ABB reference-marker patent | Coordinate accuracy "3 cm or less" even at 60 m crane height | 🟡 |
| Comparable industry systems | ~5 cm container-corner precision, ~200 ms (≈5 Hz) update interval | 🔴 |

---

## 14. Communication & Control Stacks

### 14.1 Hoist drive control

| Protocol | Role | Confidence |
|---|---|---|
| **PROFINET** | Control/diagnostics between AC500 PLC and ACS880 hoist drives | 🟢 (consistent with gantry/trolley docs) |
| **PROFIsafe** | Safety functions (STO, SS1, Safe Limited Speed, Safe Speed Monitor) between AC500-S and drives | 🟢 |
| Drive-to-drive (D2D) link | Carries master/follower torque-sharing between the 2 hoist drives | 🟡 |

### 14.2 Spreader command path

| Element | Detail | Confidence |
|---|---|---|
| **Drop/umbilical cable + motorized reeler** | Carries power **and** control/communication signals from trolley to spreader; auto pays out/retracts with hoist | 🟢 (internship report) |
| Interlock | Tension/limit sensors stop the hoist on snag, slack, or over-travel | 🟢 (internship report) |
| Spreader control interface | Likely SCS/CANopen-class (Bromma-consistent industry practice) | 🟡 |

### 14.3 LPS data path

| Hop | Detail |
|---|---|
| Camera → Ethernet switch (in camera assembly) → image-processing PC → PLC | Via the Westermo industrial switch, shared with CMS/XCC/other sensor systems |

### 14.4 Shared infrastructure (brief)

The hoist shares the **common DC bus** with gantry and trolley (see [§5.3](#53-why-the-shared-dc-bus-matters-for-hoist-specifically)), and the **AC500/AC500-S PLC + PROFINET/PROFIsafe** architecture is common across all three motions — detailed fully in the gantry and trolley reference documents.

---

## 15. Glossary

| Term | Meaning |
|---|---|
| ARMG | Automated Rail-Mounted Gantry crane |
| TOS | Terminal Operating System |
| XCC | eXternal Crane Controller — translates TOS work orders into crane movement commands |
| LPS | Load Position Sensor — optical (camera + IR marker) spreader attitude sensor |
| TPS | Target Position Sensor — 3D LiDAR for obstacle/stack-height scanning (adjacent system, not this doc's focus) |
| CMS | Crane Management System — diagnostics/HMI computer |
| PLC | Programmable Logic Controller |
| VFD | Variable Frequency Drive |
| ISU / AFE | IGBT Supply Unit / Active Front End (regenerative rectifier) |
| DTC | Direct Torque Control (ABB's proprietary motor control method) |
| STO | Safe Torque Off |
| SS1 | Safe Stop 1 |
| SSM | Safe Speed Monitor |
| TLS | Trim / List / Skew (spreader attitude) |
| D2D | Drive-to-Drive link (master/follower coordination) |
| PPR | Pulses Per Revolution (encoder) |
| ISO 4308 | Standard for wire rope and drum/sheave diameter selection in lifting equipment |
| IEC 60204-1 | Standard defining stop categories (0/1/2) for machinery |
| IEC 60034-1 | Standard defining motor duty classifications (S1–S9) |

---

## 16. Source Confidence Log

| Category | Status |
|---|---|
| Hoist: 2 motors (one per drum end), ~400 kW each, separate inverters, 0–22 m travel | 🟢 Confirmed — internship report |
| Feedback: incremental encoder (motor shaft, speed) + absolute encoder (drum axis, height in metres) | 🟢 Confirmed — internship report |
| Braking: thruster brakes (hoist = 2), emergency brakes on drum, Cat-1/Cat-0 stop logic | 🟢 Confirmed — internship report |
| Spreader: twistlocks (4, lock sensor each), landing pins, flippers, headblock, micro-motion (±200 mm), drop cable/reeler | 🟢 Confirmed — internship report |
| Spreader all-electric actuation (new-build) | 🟢 Confirmed — internship report |
| LPS: camera on trolley, IR markers on headblock, working principle | 🟢 Confirmed — internship report + ABB patents (US8267264B2, EP2102089B1, EP1894881B1) |
| LPS marker LMH100, camera LPSX11 | 🟡 Representative — confirmed in a terminal-operator patent (CN112758820A), not an ABB primary source |
| LPS components LMF100, LPS203, LRT100 (per internship figure) | ⚪ **Unverified** — not locatable in ABB literature; possibly Konecranes-era nomenclature post-2011 acquisition |
| ACS880 + Crane Control Program, DTC principle, torque proving/memory/matching | 🟢 Confirmed — ABB documentation (consistent with gantry/trolley docs) |
| ABB recommendation for encoder feedback on hoist/crane/winch duty | 🟢 Confirmed — ABB documentation |
| Hoist speed range, rope/drum dimensions, gear ratio, motor poles/cooling, brake safety factor | 🔴 Estimate — general industry/engineering inference, no primary OEM datasheet located |
| Bromma spreader power figures (telescope ~3 kW, twistlock 2×0.37 kW, "1/10 energy vs hydraulic") | 🟡 Representative — Bromma YSX-class product literature, not confirmed as the exact Jebel Ali spreader model |
| Konecranes acquisition of ABB's crane-systems business (Nov 2011) | 🟢 Confirmed — public record, offered as context for the LPS part-number gap |

**Not covered / explicitly excluded from this document:** gantry (X-axis) and trolley (Y-axis) content except where genuinely shared infrastructure; retrofit hydraulic spreader actuation (mentioned only as a brief contrast note); adjacent sensor systems (TPS, CPS, SPS, VAS) beyond a glossary mention, as they are not the hoist/spreader's primary attitude sensor.

---

## Changelog

| Date | Change |
|---|---|
| Initial | Sections 1–14 drafted for combined hoist (Z-axis) and spreader subsystem, ABB-only, table-driven GitHub reference format; confirmed LPS hardware (camera on trolley, IR markers on headblock) against ABB patent literature and flagged unverified component nomenclature (LMF100/LPS203/LRT100) |

*(Add future entries here as new information is incorporated.)*
