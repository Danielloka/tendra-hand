# Magnetic fingertip: 4 magnets + 3-axis sensors under silicone

*Research note, 2026-12-04. Owner's idea: four 3-axis magnetic sensors and four magnets in each fingertip, under a silicone skin that gives grip and lets the magnets move under pressure. Goal: feel pressure and slip. This note reviews the idea against current work. It builds on `sensing.md` (2026-09-30), which already picked a magnetic fingertip as the best-value option.*

Tags: **[confirmed]** = read in a source this session; **[search]** = from a search summary, check the paper before relying on it; **[estimate]** = my own reasoning.

---

## 1. Verdict

**Good idea, and the right family of sensor.** Small magnets in a soft skin over 3-axis Hall/magnetometer chips is what several current fingertips do: Xela uSkin (24 × MLX90393 per fingertip **[search]**), ReSkin and AnySkin (5 × MLX90393 under a magnetised skin **[confirmed, sensing.md]**), and NYU's eFlesh (5 magnetometers + discrete N52 magnets in a 3D-printed TPU lattice, open source, 2025 **[confirmed]**). It measures **normal force and shear** (shear is what you need for slip), it's cheap, uses I²C, and the skin can be swapped.

"4 magnets + 4 sensors" (a 2 × 2 grid of taxels, one magnet over each chip) is a sensible size for a ~16–18 mm fingertip. It gives force, shear and a rough contact location. A 2 × 2 open-source magnetic fingertip already exists (calibrated per taxel with 3rd-order polynomials, mean R² ≈ 0.83 **[search, arXiv 2405.18582]**).

The idea works, but these points will decide whether it works well:

## 2. Things to get right

| # | Problem | Why it matters | What to do |
|---|---|---|---|
| 1 | **Steel objects and other magnets** | Pots, knives, cutlery, tools: steel near the tip bends the field and looks like pressure. Matters for the cooking/chores goal. Common-mode subtraction can't fully remove a nearby source, because the field differs from chip to chip **[search, PhantomTac 2026]**. A soft-actuator study needed ~7.5 mm distance to avoid false readings from ferrite **[search]**. | **Alternate the magnet polarity** (N-S-N-S): eFlesh reports ~100× less stray field, crosstalk < 0.2 N, and outside interference equal to < 1 mm of deformation **[confirmed, eFlesh]**. Add a 5th "reference" chip with no magnet above it (or far from the skin) to measure background. Put steel objects in the training data. Test with knives, pans and a fridge magnet. |
| 2 | **The hand's own magnets** | Thumb–index pinch brings two tips' magnets a few mm apart. Joint-angle magnets are planned too (`sensing.md` stage 2). | Alternating polarity helps here as well. Measure the pinch case on the bench. Keep joint magnets ≥ 10 mm from tip chips. |
| 3 | **Silicone crosstalk** | Silicone is incompressible, so pressing straight down also pushes the magnets sideways. This mixes the axes, and a linear calibration does badly **[search, uSkin paper]**. | Use a nonlinear calibration (polynomial or a small neural net). Structured skin with air gaps or a lattice reduces the effect **[search]**. |
| 4 | **Drift, creep, temperature** | Silicone creeps and has hysteresis, and magnet strength changes with temperature (NdFeB ≈ −0.1 %/°C **[estimate]**). eFlesh names drift as a known problem **[confirmed]**. | **Re-zero (tare) whenever the hand knows the tip is free.** It's cheap and handles most drift. |
| 5 | **Range vs Tendra's force** | V1 makes only ~3.4 N at the tip, so the skin must sense small forces (≈ 0.05–5 N). | Use a **soft** skin. That suits a weak hand: soft = sensitive + more grip. Choose the magnet size and gap so the chip doesn't saturate at the highest force. |
| 6 | **Slip speed** | Shear/normal-ratio slip (incipient slip) works at 100–400 Hz. eFlesh got 95 % slip classification on 20 unseen objects at 100 Hz **[confirmed]**, AnySkin 92 % **[confirmed]**. Vibration-based slip needs faster sampling. | Aim for 200–400 Hz per tip (ReSkin streams 5 chips at ~400 Hz **[confirmed, sensing.md]**). It's enough, because the SCS0009 servo bus is the slower part of the reflex anyway **[estimate]**. |
| 7 | **Wires and buses** | 5 tips × 4 chips = 20 chips. MLX90393 has exactly **4 I²C addresses** per part number (A0/A1 pins), so one finger = one bus. The ESP32-S3 has only 2 hardware I²C ports, and 4 wires have to cross the PIP and DIP. | One TCA9548A mux channel per finger, or a small palm MCU (already suggested in `sensing.md`). The TMAG5273 is an alternative with a programmable address and a smaller package. Use a thin flex cable or silicone wire, with the bend on the joint axis. |
| 8 | **Durability and fit** | The fingertip is the part that wears most. Silicone doesn't bond to PLA/PETG and tears at thin edges. | Make the skin a **replaceable cap** with a mechanical lock (undercut or lip), not glued. AnySkin swaps a skin in ~12 s **[confirmed, sensing.md]**. |

## 3. Design choices to make

- **Magnets in cast silicone (your idea) vs eFlesh's 3D-printed TPU lattice.** eFlesh prints TPU 95A, pauses the print, presses the magnets in, then resumes. Its fingertip version uses 4.8 × 1.6 mm N52 magnets **[search, eFlesh GitHub]**. It needs no moulds and you can tune the stiffness in CAD, which fits "everything 3D printed". Silicone grips better, and is softer, so it is more sensitive. **Recommendation: build both on the bench and compare.** The best result is likely a printed or cast core with a thin, grippy silicone outer layer.
- **Discrete magnets vs magnetised skin (ReSkin/AnySkin).** Magnetised skin needs NdFeB powder plus a pulse magnetiser. Discrete magnets are much easier to make yourself. **Use discrete magnets.**
- **Chip: MLX90393 vs TMAG5273.** MLX90393 is the proven chip in tactile research and its 4 addresses match 4 taxels. The TMAG5273 is smaller, faster (up to ~10 kSPS) and has a programmable address. **Start with MLX90393 breakouts** (most examples and code). Make a tiny custom 2 × 2 PCB later.

## 4. Suggested first experiment (bench, before touching V1 CAD)

1. A 3D-printed test block the size of a fingertip pad, with 4 × MLX90393 (breakouts or one small PCB) on an ESP32-S3 I²C bus. Use addresses 0x0C–0x0F and check the part number.
2. Four 3 × 1–2 mm N52 disc magnets with **alternating polarity**, about 2–3 mm above the chips, in Ecoflex 00-30 or Dragon Skin 10 cast in a printed mould. A second version uses an eFlesh-style TPU print.
3. Measure the max rate for all 4 chips, noise, saturation, and the field change from 0–5 N (kitchen scale, then a force gauge).
4. Interference tests: a steel spoon, a knife, a pan, a fridge magnet, and a second tip at pinch distance.
5. A first calibration (polynomial, then a small MLP), and slip tests (pull an object out of a pinch).
6. Then decide on the chip, skin material and fingertip CAD for V1.

## Sources

- eFlesh (NYU, 2025): https://arxiv.org/html/2506.09994v1 · https://github.com/notvenky/eFlesh
- Open-source 2 × 2 magnetic fingertip calibration: https://arxiv.org/html/2405.18582v1
- uSkin crosstalk (silicone incompressibility): https://arxiv.org/pdf/2310.09201.pdf · https://core.ac.uk/download/201006242.pdf
- PhantomTac (magnetic interference on tactile sensors): https://arxiv.org/pdf/2610.26174
- PanoTac (dense 3-axis fingertip, alternating polarity in groups; not read in full, PDF too large): https://arxiv.org/pdf/2611.03520
- OSMO tactile glove (mu-metal shielding, differential magnetometers): https://arxiv.org/pdf/2512.08920
- Ferrite interference distance: https://arxiv.org/pdf/2512.00907
- Earlier sources (ReSkin, AnySkin, MLX90393, TMAG5273): `sensing.md`
