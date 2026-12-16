# PSDB (Power and Signal Distribution Board) — System Context

> **Branch:** `nithin` (never commit experimental/redesign changes directly to `main`)  
> **Project:** Mars Rover Prototype — Modular Power & Signal Distribution Board (`PSDB_Board`)  
> **CAD Tool:** KiCad 10.0  
> **Board Stackup Target:** Strictly **2-layer, 2 oz copper** (70 µm outer copper), FR-4, 1.6 mm nominal thickness.

---

## 1. High-Level Architecture

The PSDB is the central power distribution, E-stop safety, overvoltage/reverse-polarity protection, dual-CAN signal routing, and rail-telemetry hub for the Mars rover prototype.

### 1.1 Dual 6S Li-Ion Power Paths (22.2 V Nominal / 25.2 V Max)
| Path | Input Connector | Continuous Current | Peak Current | Switched Bus Net | Return Ground Domain |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **Motor Path** | `MOTOR_IN1` (XT90 Male) | **30 A** | **80 A** | `VCC` (via `Motor_Fuse` + `RL2`) | `GND_M` (battery neg `MOTOR_IN1-` tied directly to dual-layer stitched `GND_M` return plane) |
| **Compute / Architecture Path** | `ARCH_IN1` (XT90 Male) | **10 A** | **15 A** | `VDC` (via `Arch_Fuse` + `RL1`) | `GND_A` (battery neg) → RPP `Q1` → `GND` |

### 1.2 Grounding Architecture & Isolation (`GND_M` vs `GND`)
- Motor return (`GND_M`) and Compute/Architecture return (`GND`) remain on **separate copper return planes/paths** back to their respective battery XT90 negative terminals (`MOTOR_IN1-` tied directly to `GND_M`, and `ARCH_IN1-` via low-side RPP `Q1` to `GND`).
- **Critical Engineering Observation (Why a `0 Ω` Net-Tie `NT1` between `GND_M` and `GND` downstream of Compute RPP `Q1` is hazardous):**
  - Tying `GND_M` and `GND` together via a `0 Ω` Net-Tie (`NT1`) when Compute uses low-side RPP `Q1` creates a **parallel return path** between the 80A Motor domain and the 10A Compute domain.
  - If both battery inputs share a common supply/bench source, chassis ground, or if `MOTOR_IN1-` opens under fault/high load, **30A–80A motor return current can divert through `NT1` into the 10A Compute `GND` plane and `Q1`**, risking trace/MOSFET thermal failure and severe ground bounce on the ESP32-S3 and ADS1115s.
  - **Consequence & Design Rule:** Keep `GND_M` and `GND` **isolated on the PSDB** (omit `NT1`, or use a `≥10 kΩ` / isolated measurement scheme). Because motor-node `JST VH` CAN ports (`J21`, `J27`, `J39`, `J53`) carry `GND`, **use isolated CAN transceivers on motor-node buses** (or tie grounds only at an external upstream star point *before* `Q1`) so motor return current never bridges onto Compute `GND` off-board either. For `VMotor` ADC sensing without a `0 Ω` ground tie, use a differential/isolated divider or high-impedance Kelvin sense.

---

## 2. Touch-Safe Connector Gender Convention (Strict)

Every high-current PCB connector obeys a strict touch-safe gender rule, and **ALL XT60 and XT90 connectors on the board are vertical PCB-mount** (XT60 7.20 mm pitch, XT90 10.0 mm pitch, ≥ 5 mm housing clearance):
- **Exact Current PSDB XT60 / XT90 Connector Inventory (48 total: 2× XT90M, 3× XT60M, 43× XT60F [42 active + 1 DNP]):**
- **LIVE (sourcing voltage when unplugged) → FEMALE (recessed socket, `Anveshak_Footprints:XT60_female_vert_pcb`, `P = POS`, `N = NEG`):**
  - Motor power outputs (`VCC` / `GND_M`): **24× XT60 Female** (`W1–W6`, `WB1–WB6`, `A1–A7`, `AB1–AB2`, `Daisy1`, `Extra1`, `Microtek1`).
  - Regulated & switched compute power outputs:
    - `+5.2V`: **4× XT60 Female** (`J18`, `J19`, `J20`, `J38`)
    - `+12V`: **3× XT60 Female** (`J22`, `J23`, `J37` — Orin Nano, MikroTik router, spare)
    - `+5V`: **3× XT60 Female** (`J24`, `J25`, `J26`)
    - `+V_Random` (Extra XL4015 rail): **2× XT60 Female** (`J50`, `J51`)
    - `VDC` (Compute 24V aux): **1× XT60 Female** (`Microtek2`)
  - Off-board 300W buck input feeds (`VDC`): **3× XT60 Female** (`J12`, `J14`, `J16`).
  - External E-stop ports (`J29` = `KS_ALL`, `J30` = `KS_MOT`): **2× XT60 Female** (live 6S supply out to external NC E-stop switches).
  - Legacy RPP bypass (unpopulated DNP): **1× XT60 Female** (`J52`, `dnp yes`).
- **DEAD (receiving voltage, unenergized when unplugged) → MALE (exposed pins, `Anveshak_Footprints:XT90_male_vert_pcb` / `XT60_male_vert_pcb`):**
  - Both 6S battery inputs (`MOTOR_IN1`, `ARCH_IN1`): **2× vertical XT90 Male** (`2 = POS`, `1 = NEG`).
  - Off-board 300W buck output returns (`J13` `+5.2V`, `J15` `+12V`, `J17` `+5V`): **3× vertical XT60 Male** (`P = POS`, `N = NEG`).

---

## 3. Dual E-Stop Relay Architecture

| E-Stop | Input Connector | Relay | Behavior |
| :--- | :--- | :--- | :--- |
| **KILLALL** | `J29` (`KS_ALL`, vertical XT60 Female) | `RL1` (**LANBOO `JD2912`** 80A, 24V DC coil, 4-pin 1NO, Common Style) | Cuts power to **BOTH** Compute (`VDC`) and Motor (`VCC`) paths. Because `KS_MOT` coil supply is fed from `VDC`, opening `KS_ALL` drops `RL1` and automatically de-energizes `RL2`. |
| **MOTOR** | `J30` (`KS_MOT`, vertical XT60 Female) | `RL2` (**LANBOO `JD2912`** 80A, 24V DC coil, 4-pin 1NO, Common Style) | Cuts power to the **Motor path (`VCC`) only**; Compute (`VDC` and all regulated rails) stays alive. |

- **Relay Mechanical & Footprint Spec (`Anveshak_Footprints:JD2912_Relay_pcb`):**
  - **Part:** LANBOO `JD2912`, 80 A, 24 V DC coil, 4-pin (1NO), Common Style (flat back, no mounting tab).
  - **Body:** `26.7 × 26.7 mm` (`23.5 mm` height), 4× `6.3 × 0.8 mm` spade blades (slotted PTH pads: `6.8 × 1.3 mm` slot, `9.4 × 3.8 mm` copper).
  - **Pin Spacing:** Coil pins `86` (left) & `85` (right) are vertical blades spaced **16.8 mm** horizontally; load pins `30` (bottom, vertical blade) & `87` (top, horizontal blade) are spaced **17.9 mm** vertically.
- Both relay coils (`RL1`, `RL2`) have dedicated flyback diodes (`D3`, `D4` — **`M7`**, 1A 1000V `D_SMA`) across pins `85`–`86` for inductive kickback suppression.

---

## 4. Regulated Power Rails & Vertical Buck Stacking

All regulated rails are fed from the Compute switched bus (`VDC`):

| Rail | Target Voltage | Continuous / Peak Current | Implementation |
| :--- | :--- | :--- | :--- |
| **5.2V Rail** | `+5.2V` | 5 A cont | Off-board 300W 20A DC-DC buck module (`J12` XT60F in, `J13` XT60M out) |
| **12V Rail** | `+12V` | 6 A cont | Off-board 300W 20A DC-DC buck module (`J14` XT60F in, `J15` XT60M out) |
| **5V Rail** | `+5V` | 5 A cont | Off-board 300W 20A DC-DC buck module (`J16` XT60F in, `J17` XT60M out) |
| **Extra Rail** | `+V_Random` (Adj.) | 4 A cont / 5 A max | On-board header/pad-mounted **XL4015** buck module (`U2`, 4-pad footprint) |

### Nested Vertical Stacking & Exact Module Dimensions
- **300W 20A Buck Stack (`Anveshak_Footprints:BigBuck_Mount_pcb`):**
  - 4× M3 (`3.0 mm`) NPTH mounting holes, **39.0 mm × 53.0 mm** center-to-center spacing, **2.286 mm** copper keep-out around each hole.
  - Uses 4 per-hole `F.CrtYd` circles (no solid central courtyard rectangle) so the XL4015 nests cleanly underneath with 0 courtyard-overlap DRC errors.
- **XL4015 5A Buck (`Anveshak_Footprints:XL4015_Module_pcb`):**
  - 4× THT pads, center-to-center pitch **49.0 mm (X/long) × 20.0 mm (Y/short)**, outline **54.0 × 24.0 mm** (matched to `XL4015_Module_3d.step`).
  - Corner pinout (top view): **Pad 1 = IN+**, **Pad 2 = IN-**, **Pad 3 = OUT+**, **Pad 4 = OUT-**.
  - Positioned centered underneath the elevated 300W buck stack (between its 4 corner mounting holes) so the first spacer clears the XL4015 vertically.

---

## 5. Dual-Channel CAN Bus & Signal Distribution

- **Two independent CAN buses:** `CAN0` (`CANH`, `CANL`) and `CAN1` (`CANH2`, `CANL2`).
- **Termination:** **120 Ω bus termination resistors are integrated inside the `CAN_Module` transceiver boards themselves** — no separate on-PSDB termination resistors or jumpers are placed.
- **4× On-Board CAN Transceiver Slots** (`Anveshak_Symbols:CAN_Module_sch` / `Anveshak_Footprints:CAN_Module_pcb`, using two bottom-side 2.54 mm female headers spaced **20.0 mm** apart in X: 5-pin at `X = -10.5 mm, Y = +5.08 mm` / pads 1–5; 2-pin at `X = +9.5 mm, Y = +1.0 mm` / pads 6–7):
  - **5-pin input header (Pads 1–5):** `Pin 1 = TXD`, `Pin 2 = RXD`, `Pin 3 = +5.2V (or +5V)`, `Pin 4 = +3.3V`, `Pin 5 = GND`.
  - **2-pin CAN bus header (Pads 6–7):** `Pad 6 (Pin 1) = CANL`, `Pad 7 (Pin 2) = CANH`.
  1. `U5` (`ORIN_CAN0`, Jetson Orin Nano ↔ `CAN0`)
  2. `U6` (`ORIN_CAN1`, Jetson Orin Nano ↔ `CAN1`)
  3. `U7` (`S3_CAN0`, ESP32-S3 ↔ `CAN0`)
  4. `U4` (`S3_CAN1`, ESP32-S3 ↔ `CAN1`)
- **4× SBC CAN Ports** — `Connector_JST:JST_XH_B3B-XH-A_1x03_P2.50mm_Vertical`:
  - `J10` (`ORIN1 IN`, CAN0) & `J11` (`ORIN2 IN`, CAN1): **3.3V logic TX, RX, GND** to Orin's on-board transceivers (no 3.3V power pin; Orin powered via 12V).
  - `J28` (`RPI 0`, CAN0) & `J9` (`RPI 1`, CAN1): **Differential CANH, CANL, GND** to RPi CAN HAT (no 3.3V power pin; RPi powered via 5V).
- **4× Motor-Node CAN Distribution Ports** — `Connector_JST:JST_VH_B4P-VH_1x04_P3.96mm_Vertical`:
  - 2 ports on `CAN0` (`J21`, `J39`) and 2 ports on `CAN1` (`J27`, `J53`).
  - **Strict Pinout Order:** `Pin 1 = +5V`, `Pin 2 = GND`, `Pin 3 = CANH`, `Pin 4 = CANL`.

---

## 6. Telemetry, Monitoring & Replaceable Modules

- **Replaceable Module Rule:** All dev boards and plug-in modules (**ESP32-S3-DevKitC**, **dual ADS1115**, **CAN transceivers**) are mounted on **female pin headers (`PinSocket_2.54mm`)** so damaged boards can be swapped in the field without desoldering.
- **Microcontroller:** `U1` — `ESP32-S3-DevkitC-1` (`Anveshak_Symbols:ESP32-S3-DevkitC-1_sch` / `Anveshak_Footprints:ESP32-S3-DevkitC-1_pcb`, 44-pin `2×22`, 2.54 mm pitch) on female headers, powered from OVP-protected `+5.2V`. Its **on-board 3.3 V regulator supplies `+3.3V` to all on-board 3.3 V systems** (both ADS1115s, all 4 CAN transceivers, and the I2C temperature sensor), clamped by `D24` (`BZT52C3V6` 3.6V Zener, `D_SOD-123`).
- **Dual ADS1115 I2C ADCs** (`J1` = `ADS1`, `J2` = `ADS2` using `Anveshak_Symbols:ADS1115_module_sch` / `Anveshak_Footprints:ADS1115_module_pcb` 1×10 `2.54 mm` female header, pinout: `VDD, GND, SCL, SDA, ADDR, ALRT, A0, A1, A2, A3`):
  - Distinct I2C addresses via `ADDR` strapping: `ADS1` (`ADDR = GND` → `0x48`), `ADS2` (`ADDR = +3.3V` → `0x49`).
  - Scaled resistor dividers with `100 nF` input capacitors (`C1–C8`) and `3.6 V` Zener clamps (`D1`, `D10–D16` — `BZT52C3V6`, `D_SOD-123`) monitoring **all 6 voltage rails** (keeping ADC input ≤ 3.3V at 25.2V max). Note: `C1–C8` are kept intentionally because ADS1115 breakout modules only decouple `VDD`, not `A0–A3`; behind `10k–100k` dividers, `100 nF` suppresses PWM/motor switching noise and supplies transient charge to the ADC's switched-capacitor sampling stage:
    1. Motor Battery (`VCC` / `VMotor`)
    2. Compute Battery (`VDC` / `VArch`)
    3. `+12V` rail (`VB12`)
    4. `+5.2V` rail (`VB5.2`)
    5. `+5V` rail (`VB5`)
    6. Extra XL4015 rail (`+V_Random` / `Vextrabuck`)
- **On-Board I2C PCB Temperature Sensor (`U3`):**
  - **`LM75A`** (`SOIC-8`, address **`0x4A`**, non-conflicting with `0x48`/`0x49`) on the ESP32-S3 `SDA`/`SCL` bus, placed near the high-current motor/power zone with local `100 nF` decoupling (`C9`).

---

## 7. Protection Architecture & Local Indian Sourcing

> **BOM Sourcing Policy:** All discrete protection, power, and sensing parts carry explicit `MPN` and `Vendor_URL` fields in `PSDB_Board.kicad_sch` for direct availability from local Indian electronics stores (**Robu.in**, **ElectronicSpices**, **Evelta**, **Sharvi Electronics**), using compact SMD diodes (`D_SOD-123`, `D_SMA`, `D_SMC`) and 5×20 mm open fuse clips (`Anveshak_Footprints:Fuseholder_Clip-5x20mm_P5.08mm_Pair`).

1. **Input Fusing (Both Paths):**
   - `J31` (`Motor_Fuse`): MAXI blade fuse holder (`Keystone 3555-2`), sized for **80 A** motor peak.
   - `J32` (`Arch_Fuse`): MAXI blade fuse holder (`Keystone 3555-2`), sized for **15 A** compute peak.
2. **Low-Loss Reverse Polarity Protection (Compute/Architecture Path Only):**
   - Compute path (`Q1`): Low-side N-channel MOSFET (**`IRFB4110`**, 100V, 180A, ~3.7 mΩ typ, `TO-220-3_Vertical` THT) with Drain → `GND_A` (battery neg), Source → `GND` (system compute GND), `100 kΩ` Gate pull-up (`R29`) from `Varch24_Fused` + **10V Gate-Source Zener (`D2`, `BZT52C10`, `Diode_SMD:D_SOD-123`)**.
   - Motor path: **No active MOSFET RPP** — `MOTOR_IN1-` ties directly into the dual-layer stitched `GND_M` return plane (keyed XT90 Male battery input handles mechanical polarity protection, avoiding 80 A MOSFET thermal bottleneck on 2-layer 2 oz copper).
3. **Post-Fuse 6S VBAT TVS Diodes & No Input Bulk Capacitance:**
   - Unidirectional 1500W SMD TVS diodes (**`SMCJ28A`**, `Diode_SMD:D_SMC`, Slkor 28V `V_RWM > 25.2 V max`) placed **post-fuse** on both `Vmotor24_fused` (`D22` → `GND_M`) and `Varch24_Fused` (`D23` → `GND`).
   - **No bulk electrolytic capacitors on the 6S battery inputs (`V_Motor`, `V_Arch`, `VCC`, `VDC`):** The off-board DC-DC buck modules and motor drivers already include local bulk capacitance; omitting PSDB battery-input bulk caps prevents excessive inrush current spikes and relay contact arcing.
4. **Fault-Tolerant Buck Output Overvoltage Protection (All 4 Regulated Rails):**
   - Every regulated rail (`+5.2V`, `+12V`, `+5V`, `+V_Random`) uses a **Fused TVS Crowbar** built from **5×20 mm Eaton Bussmann fast-acting glass fuses** mounted in **2× `5.08 mm` open PCB fuse clips (`R260424`, `Anveshak_Footprints:Fuseholder_Clip-5x20mm_P5.08mm_Pair`)** and **1500 W `D_SMC` unidirectional TVS diodes** capable of surviving surge energy to clear the fuse if an untuned buck passes 25.2 V (no bare unfused shunt Zeners):
     - `+5.2V`: `F1` (**`S500-10-R`**, 10 A 250V fast) + `D18` (**`SMCJ6.0A`**, 6.0V 1500W `D_SMC`)
     - `+12V`: `F2` (**`S500-10-R`**, 10 A 250V fast) + `D19` (**`SMCJ12A`**, 12V 1500W `D_SMC`)
     - `+5V`: `F3` (**`S500-10-R`**, 10 A 250V fast) + `D20` (**`SMCJ6.0A`**, 6.0V 1500W `D_SMC`)
     - `+V_Random`: `F4` (**`S500-6.3-R`**, 6.3 A 250V fast) + `D21` (**`SMCJ15A`**, 15V 1500W `D_SMC`)
5. **Logic & Telemetry Protection:**
   - **`+3.3V` Bus Clamp (`D24`):** **`BZT52C3V6`** (`3.6 V` 500 mW Zener, `Diode_SMD:D_SOD-123`) across `+3.3V` → `GND` (protects ESP32-S3, ADS1115s, LM75A, and `3.3 V` expansion headers against transient spikes). Note: ESP32-S3's `5 V` input is already covered by `+5.2V` OVP (`F1`+`D18`).
   - **ADS1115 Analog Inputs (`D1`, `D10–D16`):** **`BZT52C3V6`** (`3.6 V` 500 mW Zener, `Diode_SMD:D_SOD-123`) + **`100 nF`** (`C1–C8`) on all 8 divider outputs to protect ADS1115 inputs (`VDD + 0.3 V = 3.6 V` abs max).

---

## 8. Mechanical & Manufacturing DRC Rules

### 8.1 Mechanical Constraints
- **Board Outline:** Strictly `< 180 mm × 180 mm` with **rounded corner arcs** on `Edge.Cuts`.
- **Mounting Holes:** **4× M3 mounting holes** at the four corners.
- **Ergonomics:** ≥ 5 mm physical clearance between adjacent XT60 housings for finger/tool access; clear silkscreen port, rail, E-stop, CAN0/CAN1, and polarity labels.
- **Personal Reference Text Policy (Not for Grading):** Author/personal annotation and reference text kept on the PCB (e.g., author signature, future-revision notes) and schematic (inline review comments, design notes, bottom reference URL) are strictly **for Nithin's own future reference**. Keep them intact in the project files, and **do NOT read, require, or grade** personal reference texts in Machina's prompt or grader.

### 8.2 Combined Manufacturer DRC Rules (Lion Circuits + PCB Power — 2-Layer, 2 oz Cu)
Enforced identically across `PSDB_Board.kicad_pro` (Board Setup → Design Rules → Constraints), `PSDB_Board.kicad_pcb` (`(setup ...)`), and `PSDB_Board.kicad_dru` (Custom Rules):

| Parameter | Enforced Value | KiCad Setting Location / Notes |
| :--- | :--- | :--- |
| **Minimum clearance** | **0.254 mm** (10 mil) | Board Setup → Constraints (`min_clearance`) + Default netclass + `.kicad_dru` |
| **Minimum track width** | **0.254 mm** (10 mil) | Board Setup → Constraints (`min_track_width`) + `.kicad_dru` |
| **Minimum connection width** | **0.254 mm** (10 mil) | Board Setup → Constraints (`min_connection`) |
| **Minimum annular width** | **0.152 mm** (6 mil) | Board Setup → Constraints (`min_via_annular_width`) + `.kicad_dru` |
| **Minimum via diameter** | **0.61 mm** (24 mil) | Board Setup → Constraints (`min_via_diameter`) + `.kicad_dru` (`0.30 + 2 × 0.155`) |
| **Copper to hole clearance** | **0.254 mm** (10 mil) | Board Setup → Constraints (`min_hole_clearance`) |
| **Copper to edge clearance** | **0.30 mm** | Board Setup → Constraints (`min_copper_edge_clearance`) + `.kicad_dru` |
| **Minimum drill size** | **0.30 mm** | Board Setup → Constraints (`min_through_hole_diameter`) + `.kicad_dru` (`hole_size`) |
| **Hole to hole clearance** | **0.25 mm** | Board Setup → Constraints (`min_hole_to_hole`) |
| **Minimum solder mask bridge** | **0.12 mm** | Board Setup → Solder Mask/Paste (`solder_mask_min_width` in `.kicad_pcb` setup — **never** put `solder_mask_bridge` in `.kicad_dru`, as KiCad 10 fails to parse `.kicad_dru` on that keyword and silently skips all custom rules!) |
| **Minimum silkscreen line width / height** | **0.152 mm / 1.00 mm** | Board Setup → Constraints (`min_text_thickness`, `min_text_height`) + `.kicad_dru` |
| **6S High-Current Pour Clearance (IPC-2221B)** | **≥ 0.50 mm** (pours) / **≥ 0.254 mm** (ADC sense traces) | `.kicad_dru` `IPC2221_6S_HV_Pour_Clearance` on high-current 6S zones (`V_Motor`, `Vmotor24_fused`, `VCC`, `V_Arch`, `Varch24_Fused`, `VDC`); IPC-2221B Table 6-1 (16–30 V) requires 0.05 mm coated / 0.10 mm uncoated / 0.25 mm leads, so `0.254 mm` on low-current 6S ADC divider traces satisfies IPC-2221B. |
| **Copper Pour Hygiene** | Remove dead/isolated copper islands; dense IPC-2152 thermal/current via stitching between `F.Cu` and `B.Cu` on high-current nets. | Zone fill defaults (`remove_islands: 1`, `min_island_area: 10.0 mm²`, `min_thickness: 0.25 mm`) |

---

## 9. Revision Log

- **Baseline (`main`):** 239.6 × 198.7 mm, 2-layer 2 oz, single compute-side RPP (`Q1`), no motor RPP, no star-ground Net-Tie, no post-fuse TVS, no buck OVP, 3 CAN transceiver slots, 3 JST VH ports (Pin 1 tied to `+5.2V`), no I2C temp sensor, `+V_Random` on JST XH, 0.2 mm DRC rules.
- **Rev 2 (`nithin` branch — in progress):**
  - Added `SYSTEM_CONTEXT.md`.
  - Configured Lion Circuits + PCB Power + IPC-2221 6S DRC rules in `PSDB_Board.kicad_pro` and `PSDB_Board.kicad_dru`.
  - Upgraded `PSDB_Board.kicad_sch` into 9 clean boxed blocks with inline review comments, Indian-store verified components (`IRFB4110` TO-220 THT RPP MOSFETs on both Compute and 2× parallel Motor paths + `1N4740A` DO-41 10V gate Zeners; 5×20 mm PCB fuse holders + `1.5KE6.8A`/`1.5KE15A`/`1.5KE18A` 1500W DO-201AD OVP TVS diodes; `1N4728A` 3.3V ADC clamp Zeners; `D24` `1N4729A` 3.6V `+3.3V` rail clamp; `LM75A` SOIC-8 temp sensor @ `0x4A`), star-ground `NetTie_2`, battery-input TVS (`D22`/`D23`) & input bulk caps intentionally omitted, 4 unified `CAN_Module_sch` slots (built-in 120 Ω termination on modules), 4th JST VH port (all 4 on `+5V`), 2× XT60F on `+V_Random`, 4× M3 mounting holes + 300W buck stack mounting symbol, upright power symbols, and 0 ERC errors.
  - Final pre-Machina cleanup: removed optional extra GPIO breakout headers (`J36`, `J46`), removed Motor-path RPP (`Q2`, `Q3`, `R30`, `R33`, `R34`, `D17`) with `MOTOR_IN1-` tied directly to dual-layer stitched `GND_M` (keeping Compute RPP `Q1`), relocated `RL1` and updated `Varch24_Fused`/`VDC`/`GND_M` planes + stitching vias (`0` schematic ERC errors).

---

## 10. Custom Library Asset Manifest (`Anveshak-Kicad-Libraries`, branch `nithin`)

| Component | Symbol (`Anveshak_Symbols`) | Footprint (`Anveshak_Footprints`) | 3D Model (`3dmodels/Anveshak.3dshapes/`) |
| :--- | :--- | :--- | :--- |
| **ESP32-S3-DevKitC-1** | `ESP32-S3-DevkitC-1_sch` | `ESP32-S3-DevkitC-1_pcb` | `ESP32-S3-DevkitC-1_3d.step` |
| **CAN Transceiver Module** | `CAN_Module_sch` | `CAN_Module_pcb` | `CAN_Module_3d.step` |
| **LANBOO JD2912 80A Relay** | `JD2912_Relay_sch` | `JD2912_Relay_pcb` | *(optional)* |
| **300W 20A Buck Mount** | `BigBuck_Mount_sch` | `BigBuck_Mount_pcb` | `BigBuck_Mount_3d.step` |
| **XL4015 5A Buck Module** | `XL4015_Module_sch` | `XL4015_Module_pcb` | `XL4015_Module_3d.step` |
| **XT60 Male Vertical** | `XT60_male_vert_sch` | `XT60_male_vert_pcb` | `XT60_male_vert_3d.step` |
| **XT60 Female Vertical** | `XT60_female_vert_sch` | `XT60_female_vert_pcb` | `XT60_female_vert_3d.step` |
| **XT90 Male Vertical** | `XT90_male_vert_sch` | `XT90_male_vert_pcb` | `XT90_male_vert_3d.step` |
| **XT90 Female Vertical** | `XT90_female_vert_sch` | `XT90_female_vert_pcb` | *(user-supplied)* |
| **MAXI Fuse Holder** | `Keystone_3555_2_FuseHolder_sch` | `Keystone_3555_2_FuseHolder_pcb` | `Keystone_3555_2_FuseHolder_3d.stp` |
| **ADS1115 16-bit ADC** | `ADS1115_module_sch` | `ADS1115_module_pcb` | `ADS1115_module_3d.step` |
| **JST VH 4-pin Motor CAN** | `Connector:Conn_01x04_Pin` | `JST_VH_B4P-VH_1x04_P3.96mm_Vertical` | `JST_VH_B4P-VH_1x04_P3.96mm_Vertical_3d.stp` |

---

## 11. AI PCB Routing Failure Modes & Machina Grader Checks

Audit of experimental programmatic/AI routing (`ce46d52`: `2,430` segments, `527` routing vias across ~60 nets) revealed six concrete failure modes where an AI passes basic KiCad DRC/connectivity checks yet produces an electrically, thermally, and manufacturably poor PCB. Machina's automated grader should explicitly catch these:

1. **Unnecessary 90° Routing, Acute Bends & Micro-Kink Stair-Stepping (Heavy Score Penalty)**
   - *Observed failure (`ce46d52`):* `31` right-angle (`85°–95°`) bends, `5` acute (`< 85°`) bends, and `697` micro-segments shorter than `0.5 mm`.
   - *AI thought process:* AI routers tend to introduce a large number of unnecessary `90°` trace bends for no engineering reason—grid/A* pathfinding steps orthogonally cell-by-cell and connects raw grid vertices directly into `PCB_TRACK` segments without collinear merging or `45°` chamfering/miter smoothing.
   - *Engineering hazard:* Unnecessary `90°` and acute corners reflect poor layout discipline, create acid-trap etching risks during fabrication and impedance discontinuities, and micro-kinks clutter Gerbers and complicate manual rework.
   - *Machina grader check (Low-Scoring Rule):* Reconstruct `(net, layer)` track polylines excluding vertices coinciding with pad/via centers (`< 0.15 mm`) or T-junctions. **Any board containing mid-trace `90°` (`85°–95°`) track bends must receive a low routing score / heavy penalty** (steep per-bend deduction or capped routing subscore), alongside strict penalties/failures for acute bends (`< 85°`) and excessive sub-`0.5 mm` collinear/jog micro-kinks.

2. **Excessive & Erratic Layer-Hopping Vias**
   - *Observed failure (`ce46d52`):* `527` routing vias on a 2-layer board with only ~60 signal/local nets (e.g., `GPIO47`: `25` vias, `TX1`: `23`, `GPIO2` & `GPIO41`: `20`, `SCL`: `18`).
   - *AI thought process:* Assigning near-zero via penalty in the router cost function causes each net to jump between `F.Cu` and `B.Cu` repeatedly to dodge individual pads/traces instead of reserving clean layer-direction corridors (e.g., primarily horizontal on `F.Cu`, vertical on `B.Cu`).
   - *Engineering hazard:* Every unnecessary via adds inductance, chews up `GND_BOT` copper continuity, increases hole count/fab risk, and makes debugging nearly impossible.
   - *Machina grader check:* Enforce a per-net routing via budget (e.g., signal/GPIO nets `<= 4–6` routing vias/net, zero back-to-back ping-pong vias separated by `< 2 mm` without an obstacle/branch).

3. **Ground Plane Fragmentation & Thin-Trace Island Bridging (`GND`)**
   - *Observed failure (`ce46d52`):* Dense `B.Cu` routing chopped `GND_BOT` into isolated islands; to satisfy KiCad's `unconnected_items` DRC, the router dropped `87` `GND` vias and bridged disconnected `GND` islands using `86` thin (`0.254–0.30 mm` / `10–12 mil`) tracks.
   - *AI thought process:* Treating `GND` like an ordinary signal net routed point-to-point after planes break, rather than routing signals minimally on `F.Cu` (or short `B.Cu` jumpers) to preserve contiguous return copper.
   - *Engineering hazard:* **Critical thermal/safety defect** — if high return current (from `VDC`/buck outputs or fault currents) flows across a `0.254–0.30 mm` bridge trace linking two `GND` islands, that thin trace acts like a fuse (`~1.5–2 A` limit) while creating severe ground bounce and EMI loop area.
   - *Machina grader check:* Run a connected-components check on the `GND` and `GND_M` copper pours alone (excluding thin `< 1.0 mm` tracks); fail if `GND` splits into disconnected islands or relies on thin traces (`< 1.0 mm`) to carry ground return continuity across power zones.

4. **Unnecessary Power-Rail Meandering / "Up-and-Down" Detours**
   - *Observed failure (`ce46d52`):* `+5V` (`F3` / `J24–J26` → `J21, J27, J39, J53`) used `85` segments spanning `X = [118.6, 290.0]`, `Y = [167.6, 219.4]` with repeated `F.Cu`/`B.Cu` hops (`76` top / `9` bottom segments) instead of a single direct `B.Cu`/`F.Cu` bus trunk behind the connectors.
   - *AI thought process:* Sequential rip-up/reroute or naive net ordering lets early GPIO lines block direct corridors, forcing later power rails to take long multi-turn detours around the perimeter.
   - *Engineering hazard:* Excess IR voltage drop, resistive heating, and coupling of switching/buck ripple across unrelated ADC/digital regions.
   - *Machina grader check:* Compare total routed copper length of power/CAN nets against their Steiner/MST Euclidean span (`detour_ratio = routed_length / mst_length`), failing egregious detours (e.g., `> 2.0×`) and verifying IPC-2152 trace width for each rail's rated current.

5. **Marginal Track-to-Plane Grazing & Poor Pad Entry**
   - *Observed failure (`ce46d52`):* Traces barely kissing zone boundaries at oblique/edge tangents rather than entering pads cleanly or terminating via solid centered overlaps/vias.
   - *AI thought process:* Accepting any geometric overlap `> 0` as "connected" in the internal graph without enforcing minimum overlap/entry width.
   - *Engineering hazard:* Under-etching during fabrication can turn a razor-thin sliver connection into an open circuit or a localized hotspot under load.
   - *Machina grader check:* Verify that every track terminating in a zone overlaps the filled zone polygon by at least `>= 0.5 × track_width` (or via a dedicated centered via/pad), and that traces exit SMD/THT pads cleanly along pad centerlines without acute-angle necking.

6. **Decoupling & Input Filter Capacitor Placement Far from IC Pins**
   - *Observed failure:* Placing `100 nF` decoupling and ADC input filter capacitors (`C1–C8`, `C9`, etc.) far from their target IC pins (`ADS1115` `VDD`/`GND`/`A0–A3`, `LM75A` `VDD`/`GND`).
   - *AI thought process:* Optimizing purely for component-packing grid alignment or grouping passives together in a separate block rather than minimizing local AC current-loop area right at each IC pin.
   - *Engineering hazard:* Long trace inductance defeats high-frequency decoupling (`> 10 MHz`), causes rail droop / ADC switched-capacitor sampling glitches, and couples motor/buck switching noise into high-impedance voltage dividers.
   - *Machina grader check:* For every decoupling/filter capacitor connected to an IC supply (`VDD`/`+3.3V`) or ADC analog input pin, measure Euclidean pad-to-pad distance to the target IC pin (and check for a short, direct return to `GND`); flag or fail placements farther than `5–8 mm` or routed through long meandering stubs.
