# SHEAR Haptic Knob — Bill of Materials

Approximate total cost: **~$50 USD** when sourced from low-cost online
marketplaces. Prices are indicative, in USD, and vary substantially by supplier
and over time — the same part can cost several times more from regional
electronics distributors than from an online marketplace. The ~$50 figure
reflects a low-cost sourcing scenario.


| # | Component | Specification | Qty | Approx. price (USD) | Notes |
|---|-----------|---------------|-----|---------------------|-------|
| 1 | ESP32 + FOC driver board | MKS DUAL FOC V3.2 Plus (SimpleFOC-compatible, onboard ESP32; one motor channel used) | 1 | ~$14 | online marketplace; higher from regional distributors |
| 2 | BLDC gimbal motor | GBM2804, 0.124 Nm peak torque, direct drive | 1 | ~$15 | online marketplace |
| 3 | Magnetic encoder | AS5600, 12-bit, I2C | 1 | ~$5 | online marketplace |
| 4 | Power | USB-C PD trigger board, 12 V output | 1 | ~$5 | online marketplace |
| 5 | Enclosure | 3D-printed (PLA); STL files in `hardware/` | 1 | material only | — |
| 6 | Misc | Wiring, connectors, fasteners | — | ~$5 | generic |
|   | **Total** |               |     | **~$50** | low-cost sourcing |

## Notes

- The MKS DUAL FOC V3.2 Plus integrates an ESP32 and a brushless-motor driver on
  a single board; only one of its two motor channels is used.
- The motor is driven gearless (direct drive) to eliminate backlash and preserve
  haptic transparency.
- The AS5600 is read over I2C by the firmware (`MagneticSensorI2C(AS5600_I2C)`),
  and motor control runs Field-Oriented Control on the open-source SimpleFOC
  library on the ESP32.
- Power is supplied via a USB-C Power Delivery (PD) trigger set to 12 V, matching
  the firmware's `voltage_power_supply = 12`.
- 3D-printable enclosure STL files are in `hardware/`.

## Replicability

All parts are commodity, off-the-shelf components and can be sourced by the
names and specifications above. Prices reflect low-cost online marketplaces at
the time of writing; regional distributors may charge more. No specific vendor
links are listed, as listings and prices change over time.
