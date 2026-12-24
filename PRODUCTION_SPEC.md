# Mirchi Picker v1.0 — Standardized Mass-Manufacturable Spec Sheet

Every dimension below uses **generic, standard, off-the-shelf Indian-market sizes** — zero custom CNC parts, minimal laser-cut flat plates, and fast bolt-together assembly.

---

## 1. Standard Aluminum Extrusions (Pre-Cut, Zero Drilling/Tapping)

| Part | Standard Profile | Cut Length | Standard Fasteners |
| :--- | :--- | :---: | :--- |
| **Z-Mast Column** | `4040` T-slot (EU std, 8 mm slot) | `1,300 mm` | 4× `4040` cast L-brackets + M8 T-nuts |
| **Shoulder Link `L1`** | `2040` T-slot (EU std, 6 mm slot) | `400 mm` *(350 mm C-C)* | M5 T-nuts + hex socket bolts |
| **Elbow Link `L2`** | `2020` T-slot (EU std, 6 mm slot) | `340 mm` *(300 mm C-C)* | M5 T-nuts + hex socket bolts |

---

## 2. Standard Laser-Cut Flat Plates (Single DXF Nest, `±0.1 mm`)

| Part | Material & Std Thickness | Size | Notes |
| :--- | :--- | :---: | :--- |
| **Base Plate** | `3 mm` or `4 mm` MS (powder-coated) / `6 mm` Al 5052 | `300 × 300 mm` | Cheapest rigid option; bolts to mobile base |
| **Z-Carriage Plate** | `6 mm` Al 6061/5052 | `180 × 120 mm` | **Slotted holes** on motor mounts for exact gear mesh |
| **Motor Flange Plates (`M_J1`/`M_J2`/`M_Z`)** | `6 mm` Al 5052 | `72×72 mm` / `68×68 mm` / `74×74 mm` | Standard `NEMA 23` bolt pattern (`47.14 mm` square) |
| **Wrist U-Bracket & Servo Enclosures** | `3 mm` Al 5052 (laser-cut + press-brake bend) | Std bend tabs | Fits any generic `40×20×40 mm` `35 kg·cm` servo |
| **Cutter Sandwich Plates** | `3 mm` Al 5052 (2× identical flat plates) | `72 × 76 mm` | Separated by **standard `4 mm` Al spacers** (blade slot!) |

---

## 3. Standard Off-the-Shelf Motion, Bearings & Gears

| Component | Standard Part Number / Spec | Qty | Purpose |
| :--- | :--- | :---: | :--- |
| **Z Linear Rail** | `MGN15H` (`1,200 mm` rail + block) | `1` | Takes 100% of radial & cantilever bending load |
| **Z Lead Screw** | `Tr8×16` (`1,250 mm`) + flanged brass nut | `1` | Self-locking axial lift (`16 mm/rev`, fast!) |
| **Z Top Bearing** | `KP08` pillow-block (`8 mm` bore) | `1` | Standard shelf-mounted top support |
| **Z Coupler** | `D20L25` flexible jaw coupler (`8×8 mm` or `6.35×8 mm`) | `1` | Absorbs slight shaft misalignment |
| **J1 Bearings** | `6004-2RS` (`20×42×12 mm`, deep-groove) | `2` | Dual spaced shoulder pivot (`9,400 N` rated) |
| **J2 Elbow Bearings** | `608-2RS` (`8×22×7 mm`, skateboard std!) | `2` | Cheap, everywhere, zero play |
| **J1 / J2 Spur Gears** | **Mod-1** steel/brass `16T` (×4) + `48T` (×2) | `1 set` | Exact `32 mm` (`16T–16T`) & `64 mm` (`16T–48T`) C-C |
| **J3 Yaw Gears** | **Mod-1** `12T` brass pinion + `24T` steel gear | `1 set` | Exact `30 mm` C-C underneath `L2` |
| **Dual Parallelogram Rods** | `M6` stainless threaded rod (`350 mm`) + `M6` heim joints | `2` + `4` | Cut to length from std `1 m` hardware-store rod! *(1:1 = `±68.7°` safe; optional `1.6:1` `48 mm → 30 mm` crank/horn ratio amplifies elbow range while keeping crank clear of toggle!)* |

---

## 4. Standard Fasteners & Consumables (One Generic Kit)
- **Bolts:** `M3` (rail block), `M4` (servos & solenoid), `M5` (`2020`/`2040` extrusions), `M6` (motors, gears, heim joints), `M8` (`4040` column & base).
- **Locking:** Blue **Loctite 243** + **nylock nuts** on every moving joint.
- **Blade:** Standard **`18 mm` snap-off utility blade** (held by **2× M4 thumb screws** for 15-second field swaps).
- **Hose:** Generic **`40 mm` ID flexible corrugated PU dust duct** (`2.5 m`) + **2× worm-drive hose clamps**.
- **Printed parts (PETG/TPU only):** Conical bell-mouth funnel (`40 mm` barb), dust covers, and cable clips.

---

## 5. Production Assembly Time Target
With pre-cut extrusions, one nested DXF laser-cut sheet, and standard fasteners: **~3–4 hours** bench assembly with only **Allen keys (`2.5 / 3 / 4 / 5 / 6 mm`)**, a **`10/13 mm` spanner**, and blue threadlocker.
