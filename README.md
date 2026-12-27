# Piezoelectric seawall experiment

How does the angle between two seawall panels affect the electrical response of a piezo disc? I changed the corner angle in a small wave tank and measured the signal at the same sensor, P1, over eight seconds per trial.

**The 90° corner gave the highest mean estimate, 32.45 nJ per trial.** That was about 39% above the next highest mean, at 60°. This comparison covers five angles and one paddle setting. The small sample sizes and low signal levels limit how far the result can be generalized.

![P1 electrical energy by angle. The 90-degree mean is highest, and the 30- and 60-degree trials overlap.](results/Seawall-P1.png)

| Corner angle | Trials | Mean P1 load energy (nJ) |
| ---: | ---: | ---: |
| 30° | 3 | 23.04 |
| 60° | 4 | 23.40 |
| 90° | 3 | 32.45 |
| 120° | 3 | 20.31 |
| 150° | 3 | 17.98 |

[16 trial readings](results/p1-trials.csv) · [Final Arduino sketch](WaveTank_Fast/WaveTank_Fast.ino) · [Wiring diagram](docs/WaveTank-Two-Breadboards.png)

## Tank and measurement

The paddle was 74 cm from the center of the corner. The water depth decreased along the tank from about 6.5 cm at the paddle to 6 cm in the middle and 5.5 cm at the corner. The 6 cm value printed by the program refers to the midpoint.

The Arduino commanded a continuous 1 Hz triangular sweep from 65° to 115°, centered at 90°. These are servo targets. The actual water surface waveform was not measured directly. The angle in the results table is the angle between the seawall panels.

The sketch reads both P1 and P3. Water entered the P3 assembly, so I used only P1 for the comparison. The CSV records each P1 reading in the original microjoules and in nanojoules. Trial numbers restart within each angle. The analysis excludes P3 and the combined total printed by the sketch.

## Running the final sketch

1. With power disconnected, check the [two-board wiring](docs/WaveTank-Two-Breadboards.png). Use P1 on A0, P3 on A2 and the MG996R signal on D9. The other two sensor positions in the diagram are unused. The Uno uses USB power. The servo uses its own four-AA pack with a shared ground. Keep electronics and connections dry.
2. Open [WaveTank_Fast.ino](WaveTank_Fast/WaveTank_Fast.ino) in Arduino IDE with the Servo library installed. Select Arduino Uno, upload and open Serial Monitor at **115200 baud**.
3. Send `t` to check the two resting readings. Both inputs need the midpoint bias network even though the analysis uses P1 alone. Calibration blocks movement if either baseline falls outside 400–625 counts. Send `x` to leave the test.
4. Wait for still water, then send `s`. The program centers the paddle for 1 s, calibrates for 2 s, starts the sweep, waits 1 s for wave travel and measures for 8 s. The delay is fixed. The program does not detect the first wave arrival.
5. Record the **P1 (A0)** estimated AC resistor-load energy and check for clipping. Send `r` to repeat the most recent completed result before resetting the board. Let the water settle before the next trial.

Send `c` to abort and command the center briefly, or `x` to stop signal pulses immediately. Both leave the servo supply connected. Disconnect the battery pack before adjusting the paddle.

## What the energy estimate means

The sketch targets 500 samples per second per channel. For each channel it subtracts the still-water baseline, squares the deviations, and subtracts the calibration noise variance from the mean square. It floors negative results at zero.

Let $d_i$ be the deviation in ADC counts, $N$ the sample count, and $s_0^2$ the baseline variance. With the nominal Uno reference, the estimated mean square voltage at the analog input is

$$
V_{\mathrm{rms}}^2 = \max\left(0,\frac{1}{N}\sum_{i=1}^{N}d_i^2-s_0^2\right)\left(\frac{5}{1024}\right)^2.
$$

The two 100 kΩ bias resistors give an effective AC resistance $R_b = 50$ kΩ. The sketch assumes a series resistance $R_s = 1$ MΩ. For a measurement duration $T=8$ s it estimates the energy dissipated in the resistors in joules as

$$
E = T V_{\mathrm{rms}}^2 \frac{R_s + R_b}{R_b^2}.
$$

For example, the three 90° readings were 0.032642, 0.033180 and 0.031526 µJ. Multiplying their mean by 1,000 gives 32.45 nJ after rounding. The calculation estimates electrical dissipation under the assumed circuit values. It cannot establish total incident wave energy, stored energy or conversion efficiency.

## Earlier sketches

Each branch preserves a stage of the project as recovered from the saved source files. The branch order follows the development sequence. The commits archive the files together after the experiments.

| Branch | Purpose |
| --- | --- |
| [01-piezo-check](https://github.com/Jeyu2010/corner-wave-real-experiment/tree/01-piezo-check) | Check the resting voltage on four analog inputs |
| [02-piezo-peaks](https://github.com/Jeyu2010/corner-wave-real-experiment/tree/02-piezo-peaks) | Measure the peak-to-peak signal on A0 |
| [03-piezo-plot](https://github.com/Jeyu2010/corner-wave-real-experiment/tree/03-piezo-plot) | Plot short piezo pulses on A0 |
| [04-paddle-and-piezos](https://github.com/Jeyu2010/corner-wave-real-experiment/tree/04-paddle-and-piezos) | Plot P1 and P3 during continuous paddle motion |
| [05-motor-center](https://github.com/Jeyu2010/corner-wave-real-experiment/tree/05-motor-center) | Center the paddle and test the servo independently |
| [06-monitor-and-plotter](https://github.com/Jeyu2010/corner-wave-real-experiment/tree/06-monitor-and-plotter) | Record timed trials with Serial Plotter and EEPROM |
| [07-monitor-only](https://github.com/Jeyu2010/corner-wave-real-experiment/tree/07-monitor-only) | Run timed trials through Serial Monitor |
| [08-servo-release](https://github.com/Jeyu2010/corner-wave-real-experiment/tree/08-servo-release) | Release the servo signal after centering |

Some early sketches start the servo automatically. Read the branch notes before uploading.
