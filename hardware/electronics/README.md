# Electronics

Wiring, pinouts and power for the hand.

**Current setup (Phase 1):** ESP32-S3-N16R8, 8x 28BYJ-48 steppers, 8x ULN2003 drivers, separate 5 V / 2 A motor supply.
**Planned:** Feetech SCS0009 smart servos on one bus via an FE-URT-1 adapter.

The authoritative pin map lives in `firmware/` (config header) and `firmware/CLAUDE.md`. Keep diagrams here in sync with it.

## Boards

- [`fingertip_tt5/`](fingertip_tt5/) — TT5 magnetic fingertip: a folded 2-layer flex PCB with 5 × MLX90393 (KiCad 10, generated from the fingertip CAD by `make.py`).
- [`fingertip_v3_wrench/`](fingertip_v3_wrench/): rigid board with 4 Hall chips for the force-only v3 prototype.
- [`hand_wiring/`](hand_wiring/): **how the wires run** from the fingertips through the fingers, palm hub and wrist to the PC (paper design).
- [`fingertip_v3_flex/`](fingertip_v3_flex/): **the full v3 sensing tip** on one flex: 8 × 11 touch grid, 4 Hall chips, accelerometer, STM32G031.
