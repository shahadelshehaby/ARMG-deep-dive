# ARMG Trolley (Y-Axis) — Engineering Reference

**Scope:** ABB-automated Rail-Mounted Gantry (ARMG) cranes, DP World Jebel Ali (Terminals 2/3/4)
**Axis covered:** Trolley / cross-travel (Y-axis) only — gantry (X) and hoist/spreader (Z) are covered in separate documents. Content here is trolley-specific; shared infrastructure (e.g. the common DC bus) is mentioned only where genuinely relevant.
**Status:** Living document — built from a DP World Forsa internship presentation/report plus supplementary engineering research. Sections will be extended as more source material becomes available.
**Confidence key:** Every value below is tagged:
- 🟢 **Confirmed** — stated in a named source for this crane class/vendor
- 🟡 **Representative** — from a named comparable ABB-automated/industry installation, used to bound expectations
- 🔴 **Estimate** — general industry/engineering value, no primary datasheet located
- ⚪ **Data gap** — not published anywhere located

---

## Table of Contents

1. [System Overview](#1-system-overview)
2. [Structural & Mechanical Components](#2-structural--mechanical-components)
3. [Bridge Girder Track System](#3-bridge-girder-track-system)
4. [Closed-Loop Control — Full Signal Path](#4-closed-loop-control--full-signal-path)
5. [Electrical Power Path](#5-electrical-power-path)
6. [PLC Control System & Logic](#6-plc-control-system--logic)
7. [Drives (VFDs)](#7-drives-vfds)
8. [Motors](#8-motors)
9. [Gearboxes / Drive Wheels & Pinions](#9-gearboxes--drive-wheels--pinions)
10. [Feedback / Sensors](#10-feedback--sensors)
11. [Braking Systems](#11-braking-systems)
12. [End-Stop Protection & Safety Limits](#12-end-stop-protection--safety-limits)
13. [Communication & Control Stacks](#13-communication--control-stacks)
14. [Glossary](#14-glossary)
15. [Source Confidence Log](#15-source-confidence-log)

---

## 1. System Overview

The **trolley** is the **Y-axis / cross-travel** motion of the crane: it carries the hoist machinery, headblock and spreader **laterally across the bridge girder**, perpendicular to gantry travel (X) and orthogonal to hoist (Z).

| Axis | Common name | Motion | Covered in this doc |
|---|---|---|---|
| X | Gantry / long travel | Entire crane rolls along ground rails | ❌ Separate doc |
| **Y** | **Trolley / cross travel** | **Trolley + spreader move laterally across the bridge girder** | ✅ **Yes** |
| Z | Hoist | Spreader raised/lowered vertically | ❌ Separate doc |

The trolley is the **row-selecting axis**: during a pick/place cycle, gantry travels to the target bay while the trolley traverses to the target row — ideally as a coordinated move — then fine-positions over the stack before the hoist lowers the spreader. Unlike the gantry, the trolley **always carries the full suspended load** through the hoist ropes, so pendulum dynamics (not crane self-inertia) dominate its control behavior.

### 1.1 Quick specs

| Parameter | Value | Confidence |
|---|---|---|
| Trolley traverse speed (standard industry reference) | ~70 m/min (~1.17 m/s) | 🔴 |
| Trolley traverse speed (broader industry range) | 50–150 m/min | 🔴 |
| Travel range / rail span | ~20–55 m (Kalmar RMG reference range) | 🟡 |
| Acceleration/deceleration | ~0.3–0.5 m/s² (jerk-limited, load-swing constrained) | 🔴 |
| Drive groups | 2 (Trolley-1: land-side pair, Trolley-2: water-side pair) | 🟢 (internship report) |
| Motors per group / total | 2 / 4 | 🟢 (internship report) |
| Motor rating | ~32 kW each (industry corroboration: 25–40 kW class) | 🟡 |
| Drive type | Friction wheel-on-rail (**not** rack-and-pinion) | 🟢 |
| Position feedback | SICK/Stegmann **POMUX KH53** absolute linear encoder | 🟡 |
| Brake count (typical) | ~4 (one per motor) | 🔴 |

---

## 2. Structural & Mechanical Components

### 2.1 Component breakdown

| Component | Function | Typical detail | Confidence |
|---|---|---|---|
| Trolley carriage/frame | Welded structural-steel frame; top-running carriage riding on rails atop the bridge girders | Mounting points for drive wheels, geared motors, hoist machinery, electrical equipment | 🔴 |
| Drive wheels | Roll on the girder rail, provide traction | Forged steel, heat-treated (typ. 58–62 HRC tread), **double-flanged**, ~500–630 mm diameter | 🟡 |
| Drive type | Converts motor torque into carriage traction | **Friction wheel-on-rail via geared motors** — confirmed standard for container ARMG/ASC trolleys; rack-and-pinion is **not** used on this crane class | 🟢 |
| Headblock/spreader suspension point | Spreader hangs from headblock on hoist ropes reeved from trolley-mounted hoist machinery | Full suspended load transmits through the trolley structure into the girders | 🔴 |
| Cable/hose management | Carries 3-phase power + PROFINET communication from the fixed bridge panel to the moving trolley | Festoon system (flat cable on C-rail, or wire-rope festoon) or drag chain/cable carrier — rated for continuous flexing | 🔴 |

> **Why not rack-and-pinion?** Rack-and-pinion eliminates wheel slip but is mechanically heavier and less common on container-yard trolleys. Instead, this crane class relies on friction drive **plus** an absolute position sensor (POMUX, [§10](#10-feedback--sensors)) to correct for any wheel slip in software — cheaper and lighter than a mechanical no-slip solution.

### 2.2 Wheel arrangement

| Item | Typical value | Confidence |
|---|---|---|
| Wheel type | Forged steel, double-flanged, heat-treated | 🟡 |
| Wheel diameter | ~500–630 mm | 🔴 |
| Tread hardness | 58–62 HRC (Konecranes heavy-duty crane reference) | 🟡 |
| Per-wheel load | Not published — project-specific | ⚪ Data gap |

---

## 3. Bridge Girder Track System

| Component | Detail | Confidence |
|---|---|---|
| Track location | Rail mounted along the top of the bridge girder | 🔴 |
| Duty class vs gantry rail | **Lighter-duty** than gantry ground rails (which carry the entire crane's weight) | 🔴 |
| Track length | Slightly exceeds trolley travel range, with hydraulic buffers at each end ([§12](#12-end-stop-protection--safety-limits)) | 🔴 |
| Alignment criterion | Girder camber/rail parallelism typically held to ~span/1000 to avoid "rail gnawing" (flange-to-rail grinding from misalignment) | 🔴 |

---

## 4. Closed-Loop Control — Full Signal Path

This section traces **one complete control cycle** for a trolley move, start to finish, before later sections detail each component.

```mermaid
flowchart TD
    A["TOS: issues job"] --> B["ECS: resolves target row → Y_target"]
    B --> C["AC500 PLC (§6): position error e = Y_target − Y_actual"]
    C --> D["PLC: shapes jerk-limited motion profile, computes deceleration point"]
    D --> E["PLC → ACS880 Trolley-1/2: speed reference over PROFINET (§13)"]
    E --> F["ACS880 Drive (§7): DTC converts speed ref → torque reference"]
    F --> G["Motor + Gearbox (§8, §9): torque delivered to drive wheel"]
    G --> H["Physical motion: trolley traverses girder rail"]
    H --> I["Motor incremental encoder (§10): closes drive's inner speed loop"]
    H --> J["POMUX absolute linear encoder (§10): reports Y_actual"]
    J --> C
    H --> K["Limit switches + safety PLC (§12): can override at any point"]
    D --> L["Approaching target: PLC ramps to zero (Cat-1 stop, §11)"]
    L --> M["Thruster brakes set (§11): trolley held"]
```

### 4.1 Step-by-step

| Step | Actor | Action | Output | Detail in |
|---|---|---|---|---|
| 1 | TOS | Issues job (which container, which yard slot) | Target row | [§13](#13-communication--control-stacks) |
| 2 | ECS | Resolves job into a trolley coordinate | `Y_target` | — |
| 3 | AC500 PLC | Computes position error `e(t) = Y_target − Y_actual` | Error signal | [§6](#6-plc-control-system--logic) |
| 4 | AC500 PLC | Shapes jerk-limited trapezoidal/S-curve motion profile; computes stopping distance `d_decel = v²/(2a)` and begins ramp-down when remaining distance ≤ `d_decel` | Speed reference profile | [§6](#6-plc-control-system--logic) |
| 5 | PLC → Drive | Outer position/velocity loop `u(t) = Kp·e(t) + Ki·∫e·dt + Kd·de/dt` sends a speed reference over PROFINET to the ACS880 master (Trolley-1) | Speed reference | [§13](#13-communication--control-stacks) |
| 6 | ACS880 Drive | Master/follower link (Trolley-1 ↔ Trolley-2) keeps both motor pairs synchronized; DTC converts speed reference into torque reference | Torque command | [§7](#7-drives-vfds) |
| 7 | Motor → Gearbox → Wheel | Torque multiplied by gear ratio `i` and efficiency `η`; tractive effort applied to girder rail | Physical motion | [§8](#8-motors), [§9](#9-gearboxes--drive-wheels--pinions) |
| 8 | Motor incremental encoder | Reports real-time motor-shaft speed, closes the drive's own inner loop locally | Speed feedback (fast, local) | [§10](#10-feedback--sensors) |
| 9 | **POMUX absolute linear encoder** | Reports true, slip-immune trolley position back to PLC over SSI/PROFIBUS/PROFINET | `Y_actual` (feeds back into Step 3) | [§10](#10-feedback--sensors) |
| 10 | Limit switches + safety PLC | Independently monitors travel range; can override the Step 5 speed reference at any point | Soft-limit slowdown / hard stop | [§12](#12-end-stop-protection--safety-limits) |
| 11 | PLC → Drive → Brake | As `Y_actual` converges on `Y_target`, PLC commands ramp-to-zero (Category-1 stop); once zero speed confirmed, thruster brakes set | Trolley held in position | [§11](#11-braking-systems) |

### 4.2 Loop timing characteristics

| Loop | Approximate bandwidth | Closed by | Notes |
|---|---|---|---|
| Inner torque/flux loop (DTC) | Fastest — same time-level as IGBT switching | ACS880 drive, internally | No shaft encoder required at this inner loop |
| Motor-shaft speed loop | Fast | Incremental encoder → drive | Local to the drive, doesn't wait on the PLC |
| Outer position loop | Slower (PLC scan cycle) | POMUX absolute encoder → PLC | `Y_target`/`Y_actual` belongs to this loop; POMUX position-forming time ~0.8 ms (SSI) |
| Safety override | Independent, asynchronous | Limit switches + AC500-S safety PLC | Can interrupt the position loop at any point |

---

## 5. Electrical Power Path

### 5.1 Chain overview

```mermaid
flowchart LR
    A["Incoming AC"] --> B["Transformer"]
    B --> C["ISU / AFE\n(active rectifier)"]
    C --> D["Common DC bus\n(shared: gantry / trolley / hoist)"]
    D --> E["Trolley-1 / Trolley-2\ninverter drives"]
    E --> F["4x Motors"]
    F --> G["Gearboxes"]
    G --> H["Drive wheels on\ngirder rail"]
```

### 5.2 Stage-by-stage detail

| Stage | Function | Typical value | Confidence |
|---|---|---|---|
| Transformer | Steps incoming supply down to drive-compatible voltage | ABB ACS880 range: 400 V (380–480 V) or 690 V (525–690 V) | 🟡 |
| ISU (IGBT Supply Unit) / AFE | Fully controlled, regenerative, low-harmonic active rectifier — near-unity power factor, THD typically <3% nominal; can boost DC voltage to hold full motor voltage even with a sagging supply | — | 🟢 |
| **Common DC bus** | Shared backbone feeding **gantry, trolley, and hoist** inverters together | ~540 V DC (400 V line) / ~930 V DC (690 V line), diode-style estimate; active/boosted front end regulates slightly higher | 🔴 (formula 🟢) |
| Trolley inverter drives (Trolley-1, Trolley-2) | IGBT-based, converts DC bus back to variable-voltage/variable-frequency AC for the 4 motors | See [§7](#7-drives-vfds) for DTC detail | 🟢 |

### 5.3 Why the shared bus matters for trolley specifically

Because the DC bus is common across all three motions, energy regenerated during **trolley deceleration** (motor acting as generator, negative slip) is fed onto the bus and can **directly power a simultaneously accelerating hoist or gantry drive** — reducing grid draw. Per ABB, in the ISU's regenerative mode "current flows from the DC bus through the IGBTs to the supply network"; any surplus not consumed elsewhere is returned to the grid or dumped via a braking chopper/resistor. 🟢

---

## 6. PLC Control System & Logic

### 6.1 Platform

| Item | Detail | Confidence |
|---|---|---|
| Motion/coordination PLC | ABB **AC500** | 🟢 |
| Safety PLC | ABB **AC500-S** (SM560-S series), **SIL 3 / PL e** — "not a stand-alone PLC," runs alongside the AC500 CPU + safety I/O, can act as PROFIsafe F-Device and F-Host simultaneously | 🟢 |
| Communication to drives | PROFINET (motion) / PROFIsafe (safety) — see [§13](#13-communication--control-stacks) | 🟢 |

### 6.2 What differs from gantry logic

| Aspect | Trolley-specific behavior |
|---|---|
| Travel range | Much shorter than gantry (tens of metres vs. hundreds) |
| Load dynamics | Trolley **always** carries the full suspended load via hoist ropes/headblock — pendulum/sway behavior dominates over crane self-inertia |
| Control emphasis | Precise short-move positioning, tight coordination with hoist height and gantry position |
| Interlocks | Trolley position interlocked with hoist height and gantry position to prevent spreader/load collision with portal legs, sill beams, or cantilever end-stops |
| Soft vs hard limits | Soft limits from POMUX position slow the trolley before hard limit switches → buffers ([§12](#12-end-stop-protection--safety-limits)) |

---

## 7. Drives (VFDs)

### 7.1 Platform

| Item | Detail | Confidence |
|---|---|---|
| Product family | ABB **ACS880** | 🟢 |
| Crane-specific firmware | Crane Control Program (option +N50xx family) | 🟢 |
| Arrangement | 2 drives (**Trolley-1**: land-side pair, **Trolley-2**: water-side pair) controlling 4 motors total | 🟢 (internship report) |
| Operating mode | **Master/follower via ABB drive-to-drive (D2D) link** — same topology concept as gantry lead/follower, keeping the trolley carriage square on the girder | 🟡 |

### 7.2 Direct Torque Control (DTC) for trolley duty

| DTC feature | Why it matters for trolley specifically |
|---|---|
| Full torque at zero speed, **with or without shaft encoder feedback** | Smooth start/stop with a **fully suspended load** — prevents jerk that would induce load sway |
| **Torque Proving** | Verifies the drive/motor can produce torque and the mechanical brake isn't slipping, *before* the brake is released to start a move |
| **Torque Memory** | Stores torque at brake-set for bumpless restart — no load jerk on brake release |
| **Speed Matching / Brake Matching** | Detects brake slip and re-energizes the drive to hold the load electrically if the brake underperforms |
| Regenerative capability | Avoids need for external dynamic braking resistors — energy goes to the shared DC bus ([§5](#5-electrical-power-path)) |

### 7.3 Core DTC mechanism

> "The switching of the output semiconductors is controlled to achieve the required stator flux and motor torque… Motor control requires measurement of the DC voltage and two motor phase currents. Stator flux is calculated by integrating the motor voltage in vector space. Motor torque is calculated as a cross product of the stator flux and the rotor current… **Actual motor shaft speed is not needed for the motor control.**" — ABB ACS880 firmware manual 🟢

| Concept | Equation |
|---|---|
| Torque (DTC) | `T = (3/2)·p·(ψ_s × i_s)` ≈ `T ∝ |ψ_s|·|i_s|·sin δ` (δ = load angle between stator flux and current vectors) |
| Switching trigger | Only when torque or flux exceed their hysteresis bands |

### 7.4 V/Hz envelope

Trolley operation is normally **below base speed** — the constant-torque region, where the drive holds ~constant V/Hz (constant flux → constant available torque). Field weakening (above base speed, torque falling ~1/f) is not typically needed for trolley cross-travel duty.

---

## 8. Motors

### 8.1 Type & rating

| Parameter | Value | Confidence |
|---|---|---|
| Motor type | Three-phase **squirrel-cage induction motor**, totally enclosed | 🟢 |
| Rated power | ~32 kW each (internship report); industry corroboration puts trolley motors in a **~25–40 kW class** — one named source (Wölfer Motoren) states "2 to 4 motors, each with an output of 25 kilowatts" for RMG trolley | 🟡 |
| Insulation class | F (typical) | 🔴 |
| Enclosure rating | IP55 (outdoor port duty) | 🔴 |

### 8.2 Duty cycle — trolley vs gantry

Trolley motors see a **high-cycle, short-move, frequently-reversing duty while carrying a suspended load** — different from gantry's longer, less-frequent runs.

| Parameter | Value | Confidence |
|---|---|---|
| IEC 60034-1 duty classification | **S3** (intermittent periodic) or **S4** (intermittent periodic with starting — better represents trolley's frequent-start reversing duty) | 🔴 |
| Cyclic Duration Factor | `CDF = t_run / t_cycle × 100%` | 🟢 (formula) |

### 8.3 Operating theory

| Concept | Equation | Notes |
|---|---|---|
| Synchronous speed | `n_s = 120·f / p` (rpm) | — |
| Slip | `s = (n_s − n_r) / n_s` | — |
| Torque (small-slip approximation) | `T ∝ s · V²` | Torque falls with the **square** of applied voltage — the basis for VFD voltage/frequency control |
| Regeneration | During deceleration the trolley overhauls the motor, slip goes negative, machine regenerates onto the DC bus | See [§5.3](#53-why-the-shared-bus-matters-for-trolley-specifically) |

---

## 9. Gearboxes / Drive Wheels & Pinions

### 9.1 Gearbox type — confirmed NOT rack-and-pinion

| Question | Answer | Confidence |
|---|---|---|
| Is trolley drive rack-and-pinion? | **No.** Confirmed against SEW-Eurodrive, Chamolgear and crane-OEM/patent literature — container ARMG/ASC trolleys use conventional **friction wheel-on-rail** drive | 🟢 |
| Gearbox type actually used | **Helical or bevel-helical**, typically **3–4 stage** (SEW-Eurodrive: "3- and 4-stage X series bevel-helical gear units" for crane trolleys) | 🟡 |
| When is planetary used instead? | Reserved for ultra-heavy travel/hoist duty, not typical trolley cross-travel | 🔴 |

### 9.2 Specifications

| Parameter | Typical value | Confidence |
|---|---|---|
| Gear ratio | ~10:1 to ~40:1 for moderate-speed travel drives; multi-stage bevel-helical up to ~70:1 | 🔴 |
| Gear efficiency | ~0.95–0.97 per helical stage | 🔴 |
| Mounting | Shaft-mounted onto the drive wheel axle | 🔴 |

### 9.3 Key equations

| Purpose | Equation |
|---|---|
| Torque multiplication | `T_out = T_motor · i · η` |
| Tractive force at wheel | `F_tractive = T_out / r_wheel` |
| Trolley speed from motor rpm | `v = (n_motor / i) · (π · D_wheel) / 60` |

### 9.4 Why friction drive + absolute encoder, not rack-and-pinion

Traction depends on wheel/rail adhesion, so slip is possible under friction drive. Rather than eliminating slip mechanically (rack-and-pinion), this crane class relies on:
1. DTC's precise torque/slip control at the motor ([§7](#7-drives-vfds)), and
2. The **POMUX absolute encoder** ([§10](#10-feedback--sensors)) correcting any accumulated wheel-slip position error in software.

---

## 10. Feedback / Sensors

### 10.1 Primary absolute position — POMUX KH53

| Parameter | Detail | Confidence |
|---|---|---|
| Manufacturer / product | **SICK/Stegmann POMUX KH53** — non-contact absolute linear encoder | 🟡 |
| Working principle | **Magnetoresistive read head** passes over aluminium measuring elements embedded with permanent magnets at unique spacing, encoding absolute position; head reads ≥3 magnets at all times | 🟡 |
| Read-head-to-element gap | Up to 55 mm tolerance | 🟡 |
| Reproducibility | 0.3 mm (at 25 mm gap) / up to 1 mm (at wider gap) | 🟡 |
| System resolution | 0.1 mm | 🟡 |
| Position tolerance | ±10 mm (25 mm gap) / ±20 mm (55 mm gap) | 🟡 |
| Max measuring length | Up to 1,700 m | 🟡 |
| Max travel speed | Up to 6.6 m/s | 🟡 |
| Interface | SSI or PROFIBUS-DP (24-bit) | 🟡 |
| Position-forming time | 0.8 ms (SSI) | 🟡 |
| Enclosure | IP66 | 🟡 |
| Reference run required? | **No** — truly absolute on power-up | 🟡 |

> **Why POMUX matters:** because trolley drive is friction-based (not rack-and-pinion, [§9](#9-gearboxes--drive-wheels--pinions)), wheel encoders alone can drift from slip. POMUX gives a position reference that is **immune to wheel slip** — the trolley's equivalent of the gantry's rail-mark system, but implemented via a different, purpose-built linear-encoder technology.

### 10.2 Secondary feedback — motor incremental encoders

| Parameter | Detail |
|---|---|
| Role | Motor shaft speed and fine interpolated position, feeds the drive's inner loop |
| Position from pulses | `distance per pulse = (π · D_wheel) / (i · PPR × 4)` |
| Speed from pulses | `n = (pulse_count / PPR) / Δt` |
| Sensorless capability | DTC *can* run without an encoder, but encoders improve low-speed accuracy |

### 10.3 Other sensors (context)

| Sensor | Role | Confidence |
|---|---|---|
| Laser rangefinders/scanners (some installations) | Spreader/container fine positioning, industry-cited ±50 mm class | 🔴 |
| **Note** | POMUX remains the trolley-axis position reference; fine spreader positioning sensors are a separate system, covered in the hoist/spreader document | — |

---

## 11. Braking Systems

### 11.1 Thruster brakes

| Parameter | Detail | Confidence |
|---|---|---|
| Type | **Spring-applied, electrohydraulic-thruster-released** (ELHY/EB-type) drum/disc brake | 🟡 |
| Fail-safe behavior | Thruster builds hydraulic pressure to lift brake shoes off the drum (released) when powered; **spring re-applies automatically on power loss** | 🟢 (principle) |
| Typical count | ~4 (one per motor) | 🔴 |
| Role | Service/holding brake — set only at/near zero speed to hold position | 🔴 |

### 11.2 Braking sequence

| Step | Actor | Action |
|---|---|---|
| 1 | Drive (DTC) | Normal stops use **regenerative electrical braking** to the DC bus first |
| 2 | Drive | Mechanical brake set only once at/near zero speed |
| 3 | ACS880 brake logic | Coordinated with **Torque Memory** ([§7.2](#72-direct-torque-control-dtc-for-trolley-duty)) to avoid load roll-back |

### 11.3 Stop categories (IEC 60204-1) — trolley-specific consideration

| Category | Description | Preferred for trolley? |
|---|---|---|
| **Category 1** | Controlled deceleration under drive power, then brake + STO | ✅ **Generally preferred** — because the trolley carries a suspended load, a controlled ramp limits mechanical shock and load swing |
| **Category 0** | Immediate power removal (STO), brakes set | Fastest arrest, but induces mechanical shock/pendulation on the suspended load — used for genuine emergency stop, per risk assessment |

| Relationship | Equation |
|---|---|
| Stopping distance | `d = v² / (2a)` |
| Brake torque requirement | `T_brake ≥ J_eq · (dω/dt) + load torque referred to the shaft` |

---

## 12. End-Stop Protection & Safety Limits

### 12.1 Layered defence-in-depth

| Layer | Mechanism | Trigger |
|---|---|---|
| 1 — Soft limit | POMUX absolute position → PLC | Slows/stops trolley **before** reaching the mechanical limit |
| 2 — Hard limit switch | Electrical interlock to safety PLC | Forces a stop if soft limit is somehow exceeded |
| 3 — Hydraulic buffer | Mechanical energy absorption at each end of the girder track | Last-resort absorption of residual kinetic energy `E = ½·m·v²` if travel is overrun |

This mirrors gantry end-stop practice, scaled to the trolley's shorter travel range.

---

## 13. Communication & Control Stacks

### 13.1 Software layer

| Layer | Role |
|---|---|
| TOS | Issues the container move job (yard slot) — Jebel Ali's TOS was **CyberLogitec OPUS** originally, replaced by DP World's **in-house "ZODIAC"** TOS (reported 2021), integrating ~18 internal systems including crane automation |
| ECS | Resolves the job into the trolley's target row coordinate `Y_target` |
| AC500 PLC | Runs trolley motion sequencing and interlocks ([§6](#6-plc-control-system--logic)) |
| ACS880 drive firmware (Crane Control Program) | Receives speed/torque references, closes the DTC loop internally ([§7](#7-drives-vfds)) |
| Motor/gearbox/wheel | Physical actuation layer |

### 13.2 Protocol layer

| Protocol | Role |
|---|---|
| **PROFINET** | Control/diagnostics between AC500 PLC and ACS880 drives |
| **PROFIsafe** (over PROFINET) | Safety signals between AC500-S and drives — safe torque off, safe stop |
| Other ACS880-supported fieldbuses | Modbus TCP/RTU, EtherNet/IP, EtherCAT, PROFIBUS-DP, DeviceNet, CANopen (available, not necessarily the deployed pairing here) |
| Drive-based safety modules | FSO-12 / FSO-21 safety function modules; **FSE-31** pulse-encoder interface for a safe encoder |

### 13.3 Physical layer — trolley's distinguishing feature

| Element | Detail |
|---|---|
| **Festoon / drag-chain system** | Because the trolley **moves relative to the fixed bridge structure** (unlike gantry drives, which are comparatively stationary relative to their cabinets), power and communication cabling must run on a **continuously-flexing, drag-rated cable system** |
| Cable type | UV/weather-resistant, drag-capable flat cable (festoon) or cable carrier (drag chain) |
| Practical implication | Festoon "stack-up" or cable drag can affect trolley end-of-travel behavior and backlash — a trolley-specific physical-layer consideration not present on the gantry axis |

---

## 14. Glossary

| Term | Meaning |
|---|---|
| ARMG | Automated Rail-Mounted Gantry crane |
| ASC | Automatic Stacking Crane |
| TOS | Terminal Operating System |
| ECS | Equipment Control System |
| PLC | Programmable Logic Controller |
| VFD | Variable Frequency Drive |
| ISU | IGBT Supply Unit (ABB's active, regenerative rectifier) |
| AFE | Active Front End (functionally equivalent term) |
| DTC | Direct Torque Control (ABB's proprietary motor control method) |
| STO | Safe Torque Off |
| SS1 | Safe Stop 1 |
| PPR | Pulses Per Revolution (encoder) |
| SSI | Synchronous Serial Interface (absolute encoder protocol) |
| POMUX | SICK/Stegmann magnetoresistive absolute linear position encoder family |
| PROFINET | Industrial Ethernet protocol |
| PROFIsafe | Safety profile over PROFINET/PROFIBUS |
| CDF | Cyclic Duration Factor (motor duty cycle metric) |
| IEC 60204-1 | Standard defining stop categories (0/1/2) for machinery |
| IEC 60034-1 | Standard defining motor duty classifications (S1–S9) |

---

## 15. Source Confidence Log

| Category | Status |
|---|---|
| Trolley drive arrangement: 2 drives (Trolley-1/Trolley-2), 4 motors total | 🟢 Confirmed — internship report |
| ACS880 + Crane Control Program, DTC principle & mechanism | 🟢 Confirmed — ABB firmware manual / crane brochure |
| AC500 / AC500-S PLC platform, SIL 3 / PL e | 🟢 Confirmed — ABB documentation |
| PROFINET / PROFIsafe pairing | 🟢 Confirmed — ABB documentation |
| Rack-and-pinion NOT used; friction wheel-on-rail confirmed | 🟢 Confirmed — cross-checked against SEW-Eurodrive, Chamolgear, crane-OEM/patent literature |
| POMUX = SICK/Stegmann KH53 linear encoder, working principle | 🟡 Representative — SICK datasheet (2006-era revision + current product page); exact variant deployed at Jebel Ali not confirmed |
| Motor rating ~32 kW, gearbox type (helical/bevel-helical), trolley speed (~70 m/min), span (20–55 m) | 🟡 Representative — named comparable installations/vendors, not confirmed for the specific Jebel Ali cranes |
| Wheel diameter, per-wheel load, exact gear ratio, brake count, motor duty class (S3 vs S4) | 🔴 Estimate / ⚪ Data gap — general industry/engineering inference, no primary OEM datasheet located |
| Jebel Ali TOS: OPUS → in-house ZODIAC (2021) | 🟢 Confirmed — WorldCargo News / Riviera reporting |

**Not covered / explicitly excluded from this document:** gantry (X-axis) content except where genuinely shared infrastructure (common DC bus); hoist/spreader (Z-axis) content, including Trim/List/Skew (TLS) spreader attitude control and anti-sway — reserved for the separate hoist/spreader document.

---

## Changelog

| Date | Change |
|---|---|
| Initial | Sections 1–13 drafted for trolley (Y-axis) subsystem, ABB-only, table-driven GitHub reference format, confirming friction wheel-on-rail drive (not rack-and-pinion) and identifying POMUX KH53 as the trolley absolute position sensor |

*(Add future entries here as new information is incorporated.)*
