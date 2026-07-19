# ARMG Gantry (X-Axis) — Engineering Reference

**Scope:** ABB-automated Rail-Mounted Gantry (ARMG) cranes, DP World Jebel Ali (Terminals 2/3/4)  
**Axis covered:** Gantry / long-travel (X-axis) only — trolley (Y) and hoist (Z) are out of scope for this document  
**Status:** Living document — built from a DP World Forsa internship presentation/report plus supplementary engineering research. Sections will be extended as more source material becomes available.  
**Confidence key:** Every value below is tagged:
- 🟢 **Confirmed** — stated in a named source for this crane class/vendor
- 🟡 **Representative** — from a named comparable ABB-automated crane installation, used to bound expectations
- 🔴 **Estimate** — general industry/engineering value, no primary datasheet located

---

## Table of Contents

1. [System Overview](#1-system-overview)
2. [Structural & Mechanical Components](#2-structural--mechanical-components)
3. [Rail & Track System](#3-rail--track-system)
4. [Closed-Loop Control — Full Signal Path](#4-closed-loop-control--full-signal-path)
5. [Electrical Power Path](#5-electrical-power-path)
6. [PLC Control System & Logic](#6-plc-control-system--logic)
7. [Drives (VFDs)](#7-drives-vfds)
8. [Motors](#8-motors)
9. [Gearboxes](#9-gearboxes)
10. [Feedback / Sensors](#10-feedback--sensors)
11. [Braking Systems](#11-braking-systems)
12. [Anti-Collision System](#12-anti-collision-system)
13. [Communication & Control Stacks](#13-communication--control-stacks)
14. [Skew Control](#14-skew-control)
15. [Glossary](#15-glossary)
16. [Source Confidence Log](#16-source-confidence-log)

---

## 1. System Overview

The **gantry axis** is one of three orthogonal motions on an RMG crane:

| Axis | Common name | Motion | Covered in this doc |
|---|---|---|---|
| X | Gantry / long travel | Entire crane rolls along fixed ground rails, down the length of the yard block | ✅ Yes |
| Y | Trolley / cross travel | Trolley + spreader move laterally across the bridge girder | ❌ Separate doc |
| Z | Hoist | Spreader raised/lowered vertically | ❌ Separate doc |

The gantry is the only axis that repositions the crane's **entire mass** — typically **200–350 t** 🔴 — over distances of hundreds of metres per block.

### 1.1 Quick specs

| Parameter | Value | Confidence |
|---|---|---|
| Gantry travel speed (general ARMG range) | 40–150 m/min | 🔴 |
| Gantry travel speed (fastest named ABB-automated comparable) | up to ~270 m/min | 🟡 |
| Gantry acceleration | ~0.2–0.5 m/s² | 🔴 |
| Crane self-weight (this class) | 200–350 t | 🔴 |
| Axis angular tolerance | ±0.5 mrad | 🟢 (internship report) |
| Spreader trim/list/skew tolerance (during picks/sets) | ±5 mrad | 🟢 (internship report) |
| Gantry positioning accuracy (encoder + rail-mark fusion) | ±10–20 mm | 🔴 |
| Drive groups | 2 (land-side, water-side) | 🟢 (internship report) |
| Motors per side / total | 6 / ~12 | 🟢 (internship report) |
| Motor rating | ~32–37 kW each | 🟡 |

---

## 2. Structural & Mechanical Components

### 2.1 Component breakdown

| Component | Function | Typical detail | Confidence |
|---|---|---|---|
| Portal legs | Vertical steel structure carrying the bridge girder down to the running gear | Steel frame, welded/bolted box or lattice section | 🔴 |
| Sill beam / end truck | Horizontal beam at the base of each leg, distributes load to the bogies | — | 🔴 |
| Bogie | Equalizer frame carrying 2–4 wheels, evens out wheel load across rail irregularities | Roughly half the wheels per corner are driven, half idle | 🔴 |
| Wheel | Rolls on the rail, provides traction (driven) or just support/guidance (idle) | Double-flanged steel wheel, **~500–800 mm diameter** | 🔴 |
| Bridge/girder connection | Structural joint linking the portal legs to the bridge that carries the trolley | — | 🔴 |

### 2.2 Wheel arrangement

| Item | Typical value | Confidence |
|---|---|---|
| Corners per crane | 4 | 🟢 (standard RMG geometry) |
| Wheels per corner (this crane class) | 2–4 | 🔴 |
| Driven vs idle wheels | Roughly 50% driven / 50% idle | 🔴 |
| Per-wheel load (kN) | Not published — project-specific (span, stack height, wind load) | ⚪ Data gap |

> **Note:** Exact wheel counts, diameters, and per-wheel loads for the specific Jebel Ali cranes are not publicly documented. Values above bound the expected range for this crane class.

---

## 3. Rail & Track System

| Component | Detail | Confidence |
|---|---|---|
| Rail profile standard | DIN 536 "A" series | 🔴 |
| Typical profile for container-gantry duty | A100 / A120 | 🔴 |
| Rail steel grade | 700 / 900A / 1100 (harder grades for heavier wheel loads) | 🔴 |
| Foundation | Steel sole/base plates → elastic rubber pads → reinforced-concrete beam | 🔴 |
| Rail fixing | Rail clips/clamps — allow thermal expansion, resist lateral creep | 🔴 |
| Rail joints | Fishplates / joint bars | 🔴 |
| Track gauge (span) | 30–40+ m typical for ABB-automated ARMGs; named comparable uses 28.1 m | 🟡 |
| Rail sweepers | Mounted ahead of leading wheels, clear debris | 🔴 |
| Position reference | Rail also carries the coded position marks read by the positioning system — see [§10](#10-feedback--sensors) | 🔴 |

---

## 4. Closed-Loop Control — Full Signal Path

This section traces **one complete control cycle**, start to finish, before later sections detail each component. Every step below links forward to the section with full technical depth.

```mermaid
flowchart TD
    A["TOS: issues move order"] --> B["ECS / ACCS: computes target position x_target"]
    B --> C["Crane PLC (§6): position error e = x_target − x_actual"]
    C --> D["PLC: shapes motion profile, computes deceleration point"]
    D --> E["PLC → Drives: speed reference sent over PROFINET (§13)"]
    E --> F["ACS880 Drive (§7): DTC converts speed ref → torque reference"]
    F --> G["Motor + Gearbox (§8, §9): torque delivered to wheel"]
    G --> H["Physical motion: gantry travels along rail"]
    H --> I["Incremental encoder (§10): closes drive's inner speed loop"]
    H --> J["Absolute encoder + rail marks (§10): reports x_actual"]
    J --> C
    H --> K["LiDAR + Safety PLC (§12): can override speed/stop at any point"]
    D --> L["Approaching target: PLC ramps to zero (Cat-1 stop, §11)"]
    L --> M["Thruster brakes set (§11): gantry held"]
```

### 4.1 Step-by-step

| Step | Actor | Action | Output | Detail in |
|---|---|---|---|---|
| 1 | TOS | Issues container move order | Target bay | — |
| 2 | ECS/ACCS | Translates order into a coordinate | `x_target` | — |
| 3 | Crane PLC | Computes position error `e(t) = x_target − x_actual` | Error signal | [§6](#6-plc-control-system--logic) |
| 4 | Crane PLC | Shapes trapezoidal/S-curve motion profile; pre-computes deceleration start point `Pb = Pm − D₂` where `D₂ = v²/(2a)` | Speed reference profile | [§6](#6-plc-control-system--logic) |
| 5 | PLC → Drive | Outer position loop `u(t) = Kp·e(t) + Ki·∫e·dt + Kd·de/dt` sends a speed reference over PROFINET | Speed reference | [§13](#13-communication--control-stacks) |
| 6 | ACS880 Drive | DTC converts speed reference into torque reference; estimates stator flux/torque from DC-bus voltage + phase currents (no encoder needed at this inner loop) | Torque command | [§7](#7-drives-vfds) |
| 7 | Motor → Gearbox → Wheel | Torque multiplied by gear ratio `i` and efficiency `η`; tractive effort applied to rail | Physical motion | [§8](#8-motors), [§9](#9-gearboxes) |
| 8 | Incremental encoder | Reports real-time motor-shaft speed, closes the drive's own inner loop locally | Speed feedback (fast, local) | [§10](#10-feedback--sensors) |
| 9 | Absolute encoder + rail marks | Reports fused, drift-corrected true position back to PLC over PROFINET | `x_actual` (feeds back into Step 3) | [§10](#10-feedback--sensors) |
| 10 | LiDAR + Safety PLC | Independently monitors travel path; can override the Step 5 speed reference at any point in the cycle | Safe Limited Speed / Safe Stop | [§12](#12-anti-collision-system) |
| 11 | PLC → Drive → Brake | As `x_actual` converges on `x_target` inside the pre-computed deceleration window, PLC commands ramp-to-zero (Category-1 stop); once zero speed is confirmed, thruster brakes set | Gantry held in position | [§11](#11-braking-systems) |

### 4.2 Loop timing characteristics

| Loop | Approximate bandwidth | Closed by | Notes |
|---|---|---|---|
| Inner torque/flux loop (DTC) | Fastest — same time-level as IGBT switching | ACS880 drive, internally | No PWM modulator; hysteresis-band control |
| Motor-shaft speed loop | Fast | Incremental encoder → drive | Local to the drive, doesn't wait on the PLC |
| Outer position loop | Slower (PLC scan cycle) | Absolute encoder + rail marks → PLC | This is the loop that `x_target`/`x_actual` belongs to |
| Safety override | Independent, asynchronous | LiDAR + Safety PLC | Can interrupt the position loop at any point |

---

## 5. Electrical Power Path

### 5.1 Chain overview

```mermaid
flowchart LR
    A["Incoming AC"] --> B["Transformer"]
    B --> C["AFE / ISU\n(active rectifier)"]
    C --> D["Common DC bus"]
    D --> E["Inverter drives\n(land-side / water-side)"]
    E --> F["Motors"]
    F --> G["Gearboxes"]
    G --> H["Wheels & rail"]
```

### 5.2 Stage-by-stage detail

| Stage | Function | Typical value | Confidence |
|---|---|---|---|
| Incoming AC | Crane's electrical supply | — | — |
| Transformer | Steps incoming supply down to drive-compatible voltage | ABB ACS880 range: 400 V (380–480 V) or 690 V (525–690 V) | 🟡 |
| AFE (Active Front End) / ISU (IGBT Supply Unit) | Regenerative, IGBT-based controlled rectifier — actively switches to rectify AC→DC at near-unity power factor, low harmonics; allows **bidirectional** power flow (unlike a passive diode bridge) | THD typically <3–5% (meets IEEE-519) | 🟡 |
| Common DC bus | Shared bus feeding all inverter modules on this axis | ~540 V DC (400 V line) / ~930 V DC (690 V line), diode-style estimate; regenerative supply can boost toward `√2 × U_ac` (~977 V @ 690 V) | 🔴 (formula 🟢) |
| Inverter drives | IGBT-based, converts DC bus back to variable-voltage/variable-frequency AC | See [§7](#7-drives-vfds) for DTC detail | 🟢 |

### 5.3 Key relationships

| Relationship | Formula |
|---|---|
| DC bus voltage from AC line (diode-style) | `U_dc ≈ 1.35 × U_ac` |
| DC bus voltage, regenerative boost ceiling | `U_dc → √2 × U_ac` |

**Why a common DC bus matters for the gantry:** regenerated braking energy from one motor group (e.g. the land-side group decelerating) can be consumed directly by another group (e.g. the water-side group still accelerating) instead of being dissipated — this is standard ABB multidrive architecture. 🟢

---

## 6. PLC Control System & Logic

### 6.1 Software/control layers

| Layer | Role | Platform |
|---|---|---|
| TOS (Terminal Operating System) | Issues the work order (container, bay) | — |
| ECS / ACCS (Equipment/Automatic Crane Control System) | Plans the move, computes target coordinates | — |
| **Crane PLC — motion/coordination** | TOS integration, target-position computation, sequencing (approach → decelerate → creep → stop → brake-set) | ABB **AC500** (with AC800M-class controllers; **AC 800PEC** option for microsecond-level task cycles) |
| **Crane PLC — safety** | Safe Torque Off (STO), E-stop, overspeed monitoring, anti-collision zone interlocks | ABB **AC500-S** |
| ACS880 drive firmware | Closes fast torque/flux loop internally via DTC | ABB ACS880, **Crane Control Program (+N5050)** |
| Motor → gearbox → wheel | Physical actuation | — |

### 6.2 Why the PLC is split in two

| Design choice | Reason |
|---|---|
| Separate motion PLC and safety PLC (AC500 vs AC500-S) | A fault in motion logic cannot mask a fault in safety logic, and vice versa |
| ACS880 crane program can absorb some relay logic in-drive | Simplifies wiring on basic cranes — but an automated ARMG still needs the coordinating PLC for TOS integration, absolute-position fusion ([§10](#10-feedback--sensors)), and safety-zone logic |

---

## 7. Drives (VFDs)

### 7.1 Platform

| Item | Detail | Confidence |
|---|---|---|
| Product family | ABB **ACS880** | 🟢 |
| Crane-specific firmware | Crane Control Program, option **+N5050** | 🟢 |
| Deployment | Multidrive inverter modules on the shared DC bus ([§5](#5-electrical-power-path)) | 🟢 |
| Operating mode | Standalone **or lead/follower** — gantry uses lead/follower between land-side and water-side groups | 🟢 |

### 7.2 How 2 drive groups command ~12 motors

| Aspect | Explanation |
|---|---|
| Grouping | Each side (land/water) has its own inverter section feeding ~6 paralleled 32–37 kW induction motors |
| Load sharing within a group | DTC controls the *aggregate* stator flux/torque of the group, not individual motors — motors share load through their natural slip-torque relationship: a motor running slightly ahead sees slip (and torque) drop; a lagging motor's torque rises. Load balances mechanically through the common rail, no per-motor closed loop needed |
| Cross-side coordination | Lead/follower relationship between land-side and water-side groups — the same mechanism used for skew correction ([§14](#14-skew-control)) |

### 7.3 Direct Torque Control (DTC) — why ABB uses it here

| DTC feature | Benefit for gantry duty |
|---|---|
| Estimates stator flux + torque directly from DC-bus voltage and 2 phase currents (no shaft encoder needed at this inner loop) | Fast, robust control without extra wiring dependency |
| Switches IGBTs to hold flux/torque within hysteresis bands (no fixed PWM carrier) | Torque control runs at the same time-level as power-switch control — very fast response |
| Full rated torque at zero speed | Prevents roll-back when releasing the brake on an inclined or wind-loaded gantry |
| Torque Proving | Drive verifies it can hold the load *before* the brake is commanded open |
| Torque Memory | Bumpless brake open/close — no jerk on the load |
| Fast response vs. open-loop V/Hz drives | Enables precise low-speed inching when spotting a bay, and smooth ramped Category-1 stops |

### 7.4 Reference equations

| Regime | Equation |
|---|---|
| Below base speed (constant-flux law, background reference) | `V/f = constant` |
| DTC flux regulation | Regulates `|ψ_s|` (stator flux magnitude) directly |
| DTC torque computation | `T = (3/2)(P/2)·(ψ_s × i_s)` |

### 7.5 Built-in safety functions (ACS880)

| Function | Purpose |
|---|---|
| Safe Torque Off (STO) | Removes torque-producing energy from the motor |
| Safe Speed Monitor | Monitors against overspeed |
| Safe Direction | Ensures motion only in commanded direction |
| Fast Stop | Rapid controlled stop on demand |

---

## 8. Motors

### 8.1 Type & rationale

| Question | Answer |
|---|---|
| Motor type | Three-phase **squirrel-cage (asynchronous) induction motor** |
| Why induction, not synchronous/PMSM? | Brushless and rugged in humid/dusty port environment; inexpensive to deploy ~12 per gantry; paired with DTC, delivers very high starting torque for a high-inertia load (200–350 t crane) with no physical commutator |

### 8.2 Construction

| Component | Detail |
|---|---|
| Stator | Laminated core, three-phase distributed windings |
| Rotor | Cast aluminium or copper squirrel-cage bars, shorted by end rings, laminated stack |
| Air gap | Small, uniform |
| Bearings | Rolling-element |
| Cooling | Self-ventilated TEFC (IC411) with shaft-mounted fan, or forced ventilation (IC416) on higher-duty units |
| Insulation class | F or H |
| Enclosure rating | IP54 / IP55 (outdoor port duty) |

### 8.3 Operating theory

| Concept | Equation | Notes |
|---|---|---|
| Synchronous speed | `N_s = 120·f / P` | 4-pole @ 50 Hz → 1500 rpm; 6-pole → 1000 rpm |
| Slip | `s = (N_s − N_r) / N_s` | Typically 2–5% at full load; relative motion between rotating field and rotor induces rotor current → torque |
| Torque | `T = (3·V²·(R₂/s)) / [ω_s·((R₁+R₂/s)² + (X₁+X₂)²)]` | Roughly proportional to slip up to breakdown point. Under DTC, the drive holds whatever slip yields the demanded torque |

### 8.4 Typical crane-duty specification

| Parameter | Typical value | Confidence |
|---|---|---|
| Rated power | ~32–37 kW | 🟡 (named comparable: 37 kW) |
| Rated voltage | ~400 V or 690 V | 🟡 |
| Poles / speed | 4-pole (~1475 rpm) or 6-pole (~985 rpm) | 🔴 |
| Duty classification | IEC 60034-1 **S4 or S5** (intermittent periodic, with starting; S5 adds electric braking — matches crane-travel operation) | 🔴 |
| Insulation class | F | 🔴 |
| Frame size | ~IEC 200/225 | 🔴 |
| Starts per hour | Up to 600 | 🔴 |

---

## 9. Gearboxes

| Parameter | Detail | Confidence |
|---|---|---|
| Type | Helical-bevel gear units (right-angle layout suits horizontal motor → horizontal wheel axle) | 🟡 (named comparable: SEW-EURODRIVE KAZ107, 37 kW) |
| Reduction ratio range | ~115:1 to 375:1 (combined helical/planetary-stage travel drives, this power class) | 🔴 |
| Mounting | Shaft-mounted — hollow output shaft over wheel axle + torque arm, eliminates separate coupling | 🔴 |
| Torque multiplication | `T_out = T_in · i · η` (η ≈ 0.97/stage) | 🟢 (formula) |
| Service factor | 1.5–2.5 (absorbs crane shock loading) | 🔴 |
| Lubrication | Splash/bath, synthetic (PAO) or mineral gear oil | 🔴 |

---

## 10. Feedback / Sensors

### 10.1 Two-tier position sensing

| Sensor | Mounted at | Role | Detail |
|---|---|---|---|
| **Incremental encoder** | Motor shaft | Fast local speed feedback, closes drive's own inner loop | Optical disc, quadrature A/B pulses (~1024–5000 PPR), Z-index once/rev |
| **Absolute encoder** | Wheel/gearbox output axle | True position, survives power loss | Single- or multi-turn; protocols: SSI (Gray code, up to 25-bit multi-turn, RS-422), EnDat 2.2, Hiperface/Hiperface DSL (2-wire, SIL3-capable) |
| **Along-rail coded marks** | Fixed to rail | Absolute, drift-free position reference over full block length | Barcode plates / RFID transponders / magnetic-inductive linear scale; comparable systems cover up to 1,700 m at ~0.1 mm resolution |

### 10.2 Key equations

| Purpose | Equation |
|---|---|
| Incremental position from pulses | `Δθ = (pulses)/(PPR × 4) × 360°` (×4 for quadrature edge-counting) |
| Speed from pulse frequency | `n = (pulse frequency)/PPR × 60` rpm |
| Gantry linear position from encoder | `x = (encoder revolutions) × (π·D)/i` (D = wheel diameter, i = gear ratio) |

### 10.3 Sensor fusion logic

| Condition | Action |
|---|---|
| Encoder-derived position agrees with rail mark within tolerance (commonly ±20 mm) | Encoder value trusted, used continuously between marks |
| Disagreement beyond tolerance | Position recalibrated against the rail mark |
| **Result** | Net gantry positioning accuracy ≈ **±10–20 mm** 🔴; axis tolerance ±0.5 mrad 🟢 (internship report) |

---

## 11. Braking Systems

### 11.1 Two independent layers

| Brake type | Design | Fail-safe behavior | Stop category |
|---|---|---|---|
| **Thruster (service/holding) brake** | Spring-applied, electro-hydraulically released drum/disc; one per gantry motor (~12 total). Small 3-phase thruster motor drives a hydraulic pump, pressure extends piston to *release* brake against spring | On power loss, spring re-applies brake automatically | **Category 1** (IEC 60204-1) — DTC ramps speed to zero first, brake sets only after |
| **Emergency brake** | Independent hydraulic/mechanical path | Triggered by overspeed, power loss, or E-stop | **Category 0** — immediate power removal, uncontrolled; combined with ACS880's Safe Torque Off ([§7](#7-drives-vfds)) |

### 11.2 Stop categories (IEC 60204-1)

| Category | Description |
|---|---|
| 0 | Immediate removal of power (uncontrolled coast/brake) |
| 1 | Controlled deceleration, power removed only once stopped |
| 2 | Controlled stop with power retained |

### 11.3 Energy at stop

| Quantity | Equation | Where it goes |
|---|---|---|
| Kinetic energy to dissipate | `E = ½·m·v²` (plus wind/gradient contribution) | Regenerated to DC bus ([§5](#5-electrical-power-path)) for most of it; thruster brakes absorb the rest; hydraulic end buffers absorb any residual at travel extremes |

---

## 12. Anti-Collision System

| Component | Detail |
|---|---|
| Sensor type | LiDAR / laser safety scanners, time-of-flight |
| Mounting | 4 gantry corners |
| Working principle | `d = (c · Δt)/2` — c = speed of light, Δt = round-trip time; near-infrared ~905 nm typical |
| Detection zones | Multiple zones, commonly: **warning zone** (slow-down) and **stop zone** |
| Detection range | Roughly 10–50+ m depending on model (internship's cited ~14 m sits within this range) |
| Integration | Reports zone-breach status to the safety PLC ([§6](#6-plc-control-system--logic)) |

### 12.1 PLC response to zone breach

| Zone breached | PLC action |
|---|---|
| Warning zone | Reduces gantry speed reference (Safe Limited Speed) |
| Stop zone | Commands safe stop — escalating from Category-1 controlled stop to Category-0 if needed |

**Protects against:** gantry-to-gantry, gantry-to-vehicle, and gantry-to-person collisions along the rail.

---

## 13. Communication & Control Stacks

### 13.1 Software layer

| Layer | Role |
|---|---|
| TOS | Issues the container move order |
| ECS/ACCS | Plans the move, computes target bay coordinates, hands off setpoints |
| Crane PLC (AC500/AC500-S, AC800M/AC800PEC) | Runs gantry motion sequencing and safety logic ([§6](#6-plc-control-system--logic)); converts target coordinates into speed/position/torque references |
| ACS880 drive firmware (+N5050) | Receives references, closes DTC torque/flux loop internally ([§7](#7-drives-vfds)) |
| Motor/gearbox/wheel | Physical actuation layer |

### 13.2 Protocol layer

| Protocol | Role | Detail |
|---|---|---|
| **PROFINET** | Industrial Ethernet backbone linking PLC, drives, remote I/O, and safety devices | Flexible star/line/ring topology; 100 Mbps–1 Gbps; RT cycle ~1–10 ms; IRT (isochronous) with sub-millisecond jitter for tighter motion sync |
| **PROFIsafe** | Safety profile layered over PROFINET | Carries STO commands, E-stop, LiDAR zone-stop, overspeed trips over the same cabling as standard I/O, at SIL/PL ratings suitable for the AC500-S safety PLC |
| Other fieldbuses (ACS880-supported) | Available but not the documented pairing for this architecture | Modbus TCP, EtherNet/IP, EtherCAT, CANopen |

### 13.3 Physical layer

| Element | Detail |
|---|---|
| Remote I/O | Ruggedised, vibration/impact-rated for outdoor port duty; distributes the PROFINET network to drive cabinets, sensor junctions, brake interlocks |
| Cabling | Shielded industrial Ethernet + instrument cabling to field devices (encoders, LiDAR, thruster-brake status contacts) |
| Remote-operation link | Safety-classified communication link enabling the full drive/PLC/safety stack to be operated in real time from a control room away from the yard |

---

## 14. Skew Control

**Definition:** Skew = land-side and water-side of the gantry drifting out of square (unequal load, wind, rail irregularity) — risking wheel-flange binding and, worst case, derailment.

### 14.1 Correction mechanism (ABB, fully electronic)

| Element | Detail |
|---|---|
| Primary correction | Lead/follower drive pair ([§4](#4-closed-loop-control--full-signal-path), [§7](#7-drives-vfds)) continuously trims speed of each rail side to null the measured skew angle |
| Skew detection | Difference between land-side and water-side absolute position feedback ([§10](#10-feedback--sensors)) |
| Skew equation | `θ_skew ≈ (x_LS − x_WS) / span` |
| Control loop | PI/PID loop (same structure as the position loop in [§4](#4-closed-loop-control--full-signal-path)) drives `θ_skew → 0` in real time |
| Fine trim | Micro-motion control — additional small motors on the headblock/trolley assembly for fine trim, skew, and horizontal load positioning |

### 14.2 Achieved precision

| Target | Value | Confidence |
|---|---|---|
| Axis tolerance | ±0.5 mrad | 🟢 (internship report) |
| Spreader trim/list/skew (during picks/sets) | ±5 mrad | 🟢 (internship report) |

---

## 15. Glossary

| Term | Meaning |
|---|---|
| ARMG | Automated Rail-Mounted Gantry crane |
| TOS | Terminal Operating System |
| ECS / ACCS | Equipment/Automatic Crane Control System |
| PLC | Programmable Logic Controller |
| VFD | Variable Frequency Drive |
| AFE | Active Front End (regenerative rectifier) |
| ISU | IGBT Supply Unit (ABB term, functionally same role as AFE) |
| DTC | Direct Torque Control (ABB's proprietary motor control method) |
| STO | Safe Torque Off |
| PPR | Pulses Per Revolution (encoder) |
| SSI | Synchronous Serial Interface (absolute encoder protocol) |
| PROFINET | Industrial Ethernet protocol |
| PROFIsafe | Safety profile over PROFINET/PROFIBUS |
| LiDAR | Light Detection and Ranging (time-of-flight distance sensor) |
| IEC 60204-1 | Standard defining stop categories (0/1/2) for machinery |
| IEC 60034-1 | Standard defining motor duty classifications (S1–S9) |

---

## 16. Source Confidence Log

| Category | Status |
|---|---|
| ABB automation scope at Jebel Ali (50 ARMGs T3, 12 ARMGs T2, 35 ASCs T4) | 🟢 Confirmed |
| ACS880 + Crane Control Program (+N5050), DTC | 🟢 Confirmed |
| AC500 / AC500-S PLC platform | 🟢 Confirmed |
| PROFINET / PROFIsafe pairing | 🟢 Confirmed |
| Motor rating (~32–37 kW), gearbox type (helical-bevel), gantry top speed (~270 m/min) | 🟡 Representative — from named comparable ABB-automated installation (Künz/ABB, Maasvlakte II), not confirmed for Jebel Ali specifically |
| Gantry acceleration, exact wheel counts/diameters, per-wheel loads, DC-bus voltage, positioning accuracy | 🔴 Estimate — general industry/engineering values, no primary datasheet located |
| Axis tolerance ±0.5 mrad, skew/trim/list ±5 mrad | 🟢 Confirmed — stated directly in the internship report |

**Not covered / explicitly excluded from this document:** retrofit (non-ABB, e.g. Siemens-origin) crane variants and hydraulic skew-correction mechanisms are intentionally excluded — this reference covers ABB-automated units only.

---

## Changelog

| Date | Change |
|---|---|
| Initial | Sections 1–3 (structure, rail) and 4–14 (control, power, drives, motors, gearboxes, sensors, brakes, anti-collision, communication, skew) drafted and reorganized into ABB-only, table-driven reference format |

*(Add future entries here as new information is incorporated.)*
