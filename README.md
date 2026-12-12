# Vibration isolation rig

A bench rig that measures how much vibration a mount lets through. A motor with an off-centre mass shakes a plywood base board. One accelerometer (A) sits on the base right beside the cup; another (B) sits on top of the 375 g cup, which rests on the mount under test. Sweeping the motor speed and comparing the cup's vertical shaking with the base's gives **B/A**, the share of the vibration that gets through, at each frequency.

![The rig from the side: the motor at the left end of the plywood base, the cup on three foam pads with sensor B on top, and sensor A on the base beside the cup](photos/rig-side.jpg)

*The rig with the foam-pad mount: motor at the left end of the base, the cup on three foam pads with sensor B on top, sensor A on the base beside the cup.*

**Result:** between 54 and 59 Hz, three small EVA foam pads let **30–140× less** vertical vibration reach the cup than a taped mount, which resonated there with B/A of 6–10.

![B/A against motor spin frequency for the tape mount and the foam pads](transmissibility.png)

## Hardware

| Part | Role |
|---|---|
| Arduino Uno (ATmega328P, 16 MHz) | Runs bare-metal C firmware, with no Arduino libraries |
| 2 × MPU-6050 accelerometer boards (GY-521) | ±2 g range, 500 samples/s each, 184 Hz low-pass filter. A at I2C address 0x68, B at 0x69 |
| 130 DC motor with a servo horn and a screw | The off-centre mass that shakes the base |
| Plywood base board, standing on stacks of foam at its ends | Carries the motor, sensor A and the mount |
| ULN2003 driver module and a 6 V battery pack | Switch the motor from the Arduino's PWM pin |
| Cup, 375 g, 10 cm tall | The load on the mount |
| Mount 1: tape | Meant to be rigid |
| Mount 2: three foam pads | Each 5 layers of 2 mm EVA: 8 × 8 mm, 10 mm tall, 7 cm apart |

<table>
  <tr>
    <td width="50%"><img src="photos/pads-closeup.jpg" alt="Two of the three foam pads under the cup, sensor A on the base beside it, and a foam stack under the base board"></td>
    <td width="50%"><img src="photos/cup-top.jpg" alt="Sensor B taped to the top of the cup"></td>
  </tr>
  <tr>
    <td>Two of the three foam pads under the cup, with sensor A on the base beside it. The base board stands on stacks of foam.</td>
    <td>Sensor B, taped to the top of the cup.</td>
  </tr>
</table>

### Wiring

| MPU-6050 pin | Sensor A | Sensor B |
|---|---|---|
| VCC | 5 V | 5 V |
| GND | GND | GND |
| SCL | A5 | A5 |
| SDA | A4 | A4 |
| AD0 | GND (address 0x68) | 3.3 V (address 0x69) |
| INT | D2 (INT0), through 1 kΩ | D3 (INT1), through 1 kΩ |

Motor: +6 V → motor → one ULN2003 output. D9 drives the driver inputs IN2 and IN3 together. Battery −, driver − and Arduino GND are joined.

![The rig from above: the motor at the left, the cup with sensor B, sensor A beside the cup, and the breadboard, Arduino Uno, ULN2003 driver and battery pack on the right](photos/rig-top.jpg)

*From above: the breadboard and Arduino Uno (top right), the ULN2003 driver (bottom right) and the 4 × AA battery pack.*

## Firmware (`logger2.c`)

- Each sensor's data-ready pin triggers an external interrupt (INT0 for A, INT1 for B), and the firmware then reads that sensor's X, Y and Z over I2C at 400 kHz.
- Every reading goes to the laptop as a 12-byte binary frame at 250,000 baud: `A5 5A`, sensor ID, a 16-bit sample counter, X, Y and Z as signed 16-bit values, and a checksum (bytes 2–10 summed, mod 256). A failed I2C transfer sends an error frame (ID 2) instead.
- Timer1 makes 8-bit phase-correct PWM on D9 at about 31.4 kHz. After a soft start, the firmware steps the duty through 255, 240, 225, 210, 195, 180, 170, 160, 150, 140, 130 and 120, holding each for 4,000 of B's samples (8 s), then stops the motor.
- At power-up it frees the I2C bus in case a sensor was left holding it.
- Built with avr-gcc and a Makefile, flashed with avrdude.

**Logging check (motor off):** 13.1 minutes, 786,891 samples (A 393,611 + B 393,280), with 0 lost, 0 damaged and 0 bus errors. Data-ready-to-read latency, measured with a logic analyser: median 0.30 ms, worst 0.95 ms. Measured sample rates: A 499.75 ± 0.06 Hz, B 500.17 ± 0.03 Hz.

## Logger (`capture.py`)

Reads the serial port at 250,000 baud and saves the raw bytes to a time-stamped `.bin` file, with a `.txt` log of the byte rate every 10 s. Stop it with Ctrl+C.

## Experiments

- **Tap test (motor off), foam pads:** the cup bounces at 25 Hz vertically and rocks at about 9.6 Hz. From the pads' size (10 mm tall, 192 mm² in total) and the 385 g they carry (cup and sensor B), 25 Hz gives the EVA a Young's modulus of about 0.5 MPa. A spring-mass mount like this should start isolating above √2 × 25 ≈ 35 Hz.
- **Speed sweeps:** three per mount, about 100 s each, with the same firmware and settings.

| File | Mount | Run |
|---|---|---|
| `expA_2026-12-11_045708.bin` | Tape | Sweep 1 |
| `expA_2026-12-11_050236.bin` | Tape | Sweep 2 |
| `expA_2026-12-11_051000.bin` | Tape | Sweep 3 |
| `expA_2026-12-11_054317.bin` | Foam pads | Sweep 1 |
| `expA_2026-12-11_055752.bin` | Foam pads | Sweep 2 |
| `expA_2026-12-11_060042.bin` | Foam pads | Sweep 3 |
| `expA_2026-12-11_053944.bin` | Foam pads | Tap test |
| `expA_2026-12-11_063318.bin`, `_063815.bin` | None: both sensors on the base | Side-by-side check |

All runs: both sensors at ±2 g and 500 samples/s, 250,000 baud.

## Analysis (`rig_analysis.py`)

1. Reads the frames after `BEGIN`, checks each checksum, and tags every reading with sensor B's sample counter, the clock the firmware used to change speed.
2. Removes glitches: a reading more than 0.4 g from the median of itself and its two neighbours on each side is replaced with that median. Readings at the ±2 g limit are marked.
3. Splits each run into its 12 speed steps (every 4,000 B samples), skips the first second of each while the speed settles, and cuts the rest into 0.5 s chunks.
4. Finds each step's spin frequency: the tallest peak between 15 and 100 Hz in A's X, Y and Z spectra combined (Hann window, zero-padded FFT).
5. Measures the vertical (Z) amplitude at exactly that frequency in every chunk, for A and B: a single-frequency DFT with a Hann window, each sensor on its own measured sample rate.
6. Drops chunks where a sensor hit ±2 g or where more than 2% of either sensor's Z readings were glitches, and steps with fewer than 7 good chunks out of 14.
7. Gives B/A = mean B ÷ mean A for each step, with a bootstrap standard error over its chunks.

Short chunks matter because the motor's speed wanders by up to about 3.5 Hz within a step. One spectrum over the whole 7 s smears the peak and reads up to 2× low.

Run it from the folder with the `.bin` files: `python rig_analysis.py` (needs numpy, scipy and matplotlib). It writes `results.csv` (one row per step) and `transmissibility.png`.

## Results

| Spin frequency | Tape B/A | Foam pads B/A |
|---|---|---|
| 25–32 Hz | 1.1–1.2 | 3.0–5.8 (near the pads' 25 Hz bounce) |
| 33–40 Hz | 0.7–1.8 | 0.65–1.4 |
| 43–45 Hz | 3.1–3.5 | 1.0–1.2 |
| 48–53 Hz | 0.8–2.5 | 0.55–0.75 |
| 54–59 Hz | 6–10 | 0.07–0.31 |
| 60–64 Hz | not usable | 0.51–0.67 |

- **The pads behave like a spring-mass mount:** they amplify near their 25 Hz bounce and isolate from about 50 Hz up.
- **The "rigid" tape mount isn't rigid.** Under the cup it acts as a stiff spring that resonates near 55–60 Hz, where the cup shook 6–10× as much as the base.
- **At 54–59 Hz, the pads let through 30–140× less than the tape.** The top of that range is the least certain: the quietest pad readings were only 4–8× above the noise.
- **Both mounts read high near 44 Hz**, so that bump comes from the rig itself, not from either mount.

## What went wrong

- **Motor noise on the I2C bus.** About 2,000 transfers failed per run, from about 400 in the fastest step to about 5 in the slowest. Worse, a few percent of readings (up to about 5%, depending on the sensor and axis) arrived corrupted but with a valid checksum, such as `0xFEFE` (about 0 g instead of about 1 g). The checksum is computed after the I2C read, so it only protects the serial link to the laptop, not the read itself. Left in, these readings made the smallest signals read several times too high; the analysis removes them.
- **Sensor saturation.** At the fastest speeds, sensor A on the base hit its ±2 g limit, so the steps above 59 Hz (tape) and 64 Hz (pads) are left out.
- **The base board isn't rigid.** With both sensors taped side by side on the base, B/A was 0.93–1.00 at 25 Hz, so the two sensors agree within about 7%. At higher speeds it ranged from 0.45 to 1.8 depending on where B sat. B/A is therefore the cup compared with one spot on the board beside it, not a textbook transmissibility. The board also stands on foam feet rather than being clamped down. The tape-versus-pads comparison is still fair, because A and the cup sat in the same places for both mounts.
- **The rigid mount wasn't rigid**, so the experiment became a comparison of a stiff mount and a soft one.
- **Build problems.** The screw that forms the off-centre mass came off at full speed and was taped back on. The I2C bus sometimes stuck at power-up, so the firmware now frees it at start-up. After re-wiring, one interrupt wire sat in the wrong breadboard row, which silenced sensor A until I traced it. The first sweep only reached 21–60 Hz, so I changed the duty list.

## Next steps

- Switch the sensors to the ±4 g range so the fastest steps stay on scale.
- Cut the motor noise: a capacitor across the motor terminals, twisted motor leads and shorter I2C wires.
- Take the base off its foam feet and clamp it to something heavy, and measure the input right under the mount rather than beside it.
- Test a second isolator material.
- Predict the pads' resonance from their static deflection under the cup and compare it with the tap test.

## Files

| File | What it is |
|---|---|
| `logger2.c`, `Makefile` | Firmware and build |
| `capture.py` | Serial logger |
| `rig_analysis.py` | Analysis: writes `results.csv` and `transmissibility.png` |
| `results.csv` | B/A for every speed step of every sweep |
| `transmissibility.png` | The plot above |
| `photos/` | Photos of the rig |
| `expA_2026-12-11_*.bin` (+ `.txt`) | Raw data and capture logs (see Experiments) |
