# PSDB_Board Fabrication & Assembly Notes

## 1. Board & Stackup Specification
- **Dimensions:** 179.00 mm × 179.00 mm (rounded corners, 4× M3 corner mounting holes)
- **Layer Count:** 2-layer rigid PCB (FR-4, Tg >= 130°C)
- **Board Thickness:** 1.60 mm nominal (1.51 mm FR-4 core + 2× 70 µm copper)
- **Copper Weight:** **2 oz (70 µm)** outer copper on both `F.Cu` and `B.Cu`
- **Solder Mask:** Green (LPI) on Top & Bottom
- **Silkscreen:** White on Top & Bottom
- **Surface Finish:** Lead-free HASL or ENIG

## 2. Combined Manufacturer Design Rules (Lion Circuits + PCB Power)
- **Min Track Width:** 0.254 mm (10 mil)
- **Min Trace / Pour Clearance:** 0.254 mm (10 mil); **>= 0.50 mm** on high-current 6S copper pours (`V_Motor`, `Vmotor24_fused`, `VCC`, `V_Arch`, `Varch24_Fused`, `VDC`)
- **Min Drill Size:** 0.30 mm (PTH & vias)
- **Min Via Annular Ring:** 0.152 mm (min via diameter **0.61 mm**; signal vias `0.70/0.35 mm`, power stitching vias `0.90/0.50 mm`)
- **Min Copper-to-Edge Clearance:** 0.30 mm
- **Min Solder Mask Bridge:** 0.12 mm
- **Min Silkscreen Width / Height:** 0.152 mm / 1.00 mm

## 3. Assembly & Component Notes
- **Replaceable Plug-In Modules:** `ESP32-S3-DevKitC-1`, `ADS1115` ×2, and `CAN_Module` ×4 must be installed via **female pin headers** (do not solder modules directly to the PCB).
- **Vertical XT60 / XT90 Touch-Safe Convention:**
  - `MOTOR_IN1`, `ARCH_IN1` = **XT90 Male vertical** (6S battery inputs).
  - Load outputs, off-board buck input feeds, and external E-stop ports (`KS_ALL`, `KS_MOT`) = **XT60 Female vertical**.
  - Off-board 300W buck output returns (`Microtek2`, `Orin_Out`, `5V_Buck_Out`) = **XT60 Male vertical**.
- **Buck Stack:** 3× off-board 300W 20A bucks stack vertically on M3 nylon standoffs above the 4-hole mounting zone, clearing the centered PCB-mounted `XL4015` module underneath.
- **Buck OVP Fuses & Clips:** 4× 5×20 mm fuse positions using `R260424` 5.08 mm PCB clips with Eaton `S500-10-R` (10 A, +5.2V / +12V / +5V) and `S500-6.3-R` (6.3 A, Extra XL4015).

## 4. Verification Summary (`kicad-cli`)
- **Schematic ERC:** 0 errors
- **PCB DRC (`--refill-zones`):** 0 errors, 0 unconnected items
- **Gerbers & Drill Package (`gerbers.zip`):** RS-274X Gerbers (`F.Cu`, `B.Cu`, `F.Mask`, `B.Mask`, `F.SilkS`, `B.SilkS`, `F.Paste`, `B.Paste`, `Edge.Cuts`) + separate Excellon PTH/NPTH drills + PDF drill map.
