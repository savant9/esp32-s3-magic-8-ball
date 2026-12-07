# ESP32-S3 Magic 8-Ball

**Open-source hardware, 3D-printable spherical enclosure, and 6-mode interactive firmware by [savant9](https://github.com/savant9).**

A self-contained, battery-powered electronic Magic 8-Ball built around the **Waveshare ESP32-S3-Touch-LCD-1.28** circular IPS display. Gravity-aware UI rotation keeps text, dice, menus, and touch gestures upright regardless of how the sphere is held, while a hidden twist-actuated internal microswitch provides zero-drain storage cutoff without external switches.

---

## Features & Interactive Modes

Flick vertically across the screen edges to trigger a 2.0-second liquid plasma warp transition between **6 interactive modes**:

1. **Magic 8-Ball (5 Answer Packs):** Shake (or double-tap) for an accelerating 3-beat heartbeat reveal using hardware true-random entropy (`esp_random()`) with non-repeating answer selection and sentiment-coded rim lighting. Includes *Classic*, *Snark*, *Workshop DIY*, *Demonic*, and *After Dark* packs, plus 5 touch-interactive particle physics themes (*Neon*, *Synthwave*, *Classic Liquid*, *Desert Sand*, and *Sparks*).
2. **Polyhedral Dice Roller (10 Dice):** Custom faceted polygon rendering for `D2` Coin, `D3`, `D4`, `D6`, `2D6`, `D8`, `D10`, `D12`, `D20`, and `D100` using true hardware random sampling, with critical/high/low callouts and persistent roll history.
3. **Concentric Polar Tilt Maze:** Procedurally generated solvable circular labyrinths (DFS + BFS path verification) across 3 difficulty tiers (*Easy* 4×8, *Medium* 5×9, *Hard* 6×10) with magnetic kill zones and clear-time tracking.
4. **Tempest Vector Arcade:** 12-lane perspective vector tube shooter across 5 web geometries with 360° tilt aiming, auto/tap firing, and shake-activated Superzapper.
5. **Stir the Pot:** Pure-white interactive canvas where finger strokes emit self-healing color ribbons (5 palettes) that swirl around touch movement and fade back over 5 seconds (or wipe clean on shake).
6. **Pudgy Buddy:** 28-vertex pressurized spring-mass jelly character with area-preserving squish physics, tilt flow, shake hopping, blinking, and finger-tracking googly eyes.

---

## Controls & Gestures

| Gesture | Action |
| :--- | :--- |
| **Tap (on Boot Splash)** | Dismisses the welcome splash screen (auto-starts after 4.5 s) |
| **Vertical Edge Flick** | Cycles between all 6 modes with liquid plasma transition |
| **Horizontal Edge Flick** | Cycles mode options (Answer Pack, Die Type, Difficulty, Palette, or Skin) |
| **Shake or Double-Tap** | Rolls 8-Ball/Dice, generates new Maze, fires Superzapper, wipes Stir, or hops Buddy |
| **Single Long-Press (0.7 s)** | Cycles particle physics themes (8-Ball & Dice modes) |
| **Double-Tap + Hold (1.1 s)** | Opens **System Stats & Calibration** (hold 0.9 s inside Stats to zero resting level bias & reset logs) |

---

## Hardware & Build Notes

* **Display & MCU:** Waveshare ESP32-S3-Touch-LCD-1.28 (ESP32-S3 @ 240 MHz, 16 MB Flash, GC9A01 240×240 IPS, CST816S capacitive touch, QMI8658 6-axis IMU)
* **Battery:** 3.7 V **850 mAh LiPo pouch cell** connected to the onboard MX1.25 battery port (~5.3–7 hrs active runtime; ~8–14 days light-sleep standby)
* **Twist-Actuated Power Switch:** A miniature internal lever microswitch wired inline with the battery positive lead is depressed when the two 3D-printed shell halves are screwed fully together. Partially unscrewing the shell disconnects the battery for zero-drain storage. *(Note: The shell must be screwed fully closed for the battery to charge via USB-C; the unit still operates normally over USB-C when partially unscrewed.)*
* **Capacitive Ground Coupling:** A coiled length of **30 AWG wire** soldered to `GND` and tucked inside the lower shell (with its tip insulated) restores palm-to-ground capacitive coupling through the 4 mm PETG enclosure wall for reliable battery-powered touch response.

---

## Repository Structure

```text
├── 8ball_2/
│   └── 8ball_2.ino                  # Complete ESP32-S3 Arduino firmware
├── enclosure/
│   └── ...                          # 3D-printable two-piece spherical shell files
└── docs/
    ├── magic_8ball_quickstart.pdf   # Printable 1-page Quickstart Infographic
    └── magic_8ball_specifications.pdf # Technical Specifications & Reference Manual
```

---

## Flashing Firmware (Arduino IDE)

1. Install the **ESP32** board package (Espressif Systems) and the **LovyanGFX** library via the Arduino Library Manager.
2. Open `8ball_2/8ball_2.ino` in Arduino IDE.
3. Configure **Tools**:
   * **Board:** `ESP32S3 Dev Module`
   * **USB CDC On Boot:** `Enabled`
   * **Flash Size:** `16MB (128Mb)`
   * **Partition Scheme:** `Default 4MB with spiffs` (or any scheme with NVS enabled)
   * **PSRAM:** `OPI PSRAM`
4. Connect the Waveshare board via USB-C and click **Upload**.

---

## License

Open-source hardware and firmware released under the **MIT License** by **savant9**.
