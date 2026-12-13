# Bass Guitar Reverb Pedal with Independent Low-Band Decay

Team 25 · Interdisciplinary Design Project (1400411003), Fall 2026 · Supervisor: Naim Mahmood Musleh Ajlouni

A foot-operated digital reverb for bass guitar. An eight-line feedback delay network (FDN) runs on an ESP32-S3 at 48 kHz; every delay line has a treble shelf (Damping) and a fourth-order Linkwitz-Riley low shelf (Low decay), so the decay of the bass range below about 180 Hz can be set independently of the rest of the tail.

## Measured results (final firmware, 13.12.2026)

| Requirement | Result |
|---|---|
| R1 low-band decay | 63 Hz 0.35 s, 250 Hz 1.86 s, 1 kHz 3.02 s (T20, Low decay minimum, Decay 3 s) |
| R2 independent low decay | 63 Hz changes 9.1 : 1, 1 kHz +0.7 % |
| R4 latency | about 8 ms |
| R5 dry path | flat within 0.01 dB from 31 to 520 Hz, THD+N 0.047 % |
| R6 input peak | -4.0 dBFS on the hardest slaps |
| R7 controls | Decay 0.2-20 s, pre-delay 0-300 ms, every control measurable |
| R8 footswitch | no click, effect-on and bypass levels equal |
| DSP load | 37 % average, 46 % peak |

## Repository

```
firmware/BasReverb/BasReverb.ino   release firmware (Arduino sketch)
analysis/bench_tests.py            bench tests with a USB audio interface
analysis/results/                  recordings, decay values, plots and log of all bench tests
```

## Hardware

ESP32-S3-DevKitC-1 N16R8 · PCM1808 ADC (slave) · PCM5102A DAC module · NE5532 input and output stages · L7805 and AMS1117 regulators · 9 V DC adapter with 350 mA fuse and 1N5817 reverse-polarity diode.

| Function | GPIO |
|---|---|
| I2S MCLK / BCK / WS | 4 / 5 / 6 |
| I2S data in (PCM1808) / out (PCM5102A) | 7 / 17 |
| Volume, Mix, Range low, Range high, Pre-delay | 15, 16, 18, 8, 9 |
| Decay, Low decay, Damping, Size, Modulation | 10, 11, 12, 13, 14 |
| Type switch left / right (middle lug to GND) | 39 / 40 |
| Footswitch (LOW = effect on) | 47 |

## Build

Arduino IDE 2 with the esp32 core 3.x, board **ESP32S3 Dev Module**:

- Flash Size: 16MB (128Mb)
- Partition Scheme: 16M Flash (3MB APP/9.9MB FATFS)
- PSRAM: OPI PSRAM
- USB CDC On Boot: Disabled when the cable is in the UART port

## Controls

| Control | Range |
|---|---|
| Volume | -24 to +12 dB, fully left = mute |
| Mix | dry/wet, both full at centre |
| Pre-delay | 0-300 ms |
| Decay | 0.2-20 s |
| Low decay | low band 10-100 % of the Decay time |
| Damping | treble decay 100-20 % of the Decay time |
| Size | delay-line length |
| Modulation | 0-12 samples, 0.3-1.5 Hz |
| Range low / high | 20-500 Hz / 1-16 kHz, reverb only |
| Type | Studio / Hall / Cathedral |
| Footswitch | effect on / bypass |

## Bench tests

Interface output → pedal input, pedal output → interface input (Windows, WASAPI, 48 kHz).

```
pip install -r analysis/requirements.txt
cd analysis
python bench_tests.py ir lowdecay_min        # impulse response, octave-band T20/T30
python bench_tests.py dry reference          # with a cable instead of the pedal
python bench_tests.py dry dry_effect         # level at 31-520 Hz
python bench_tests.py thd dry_effect         # THD+N at 100 Hz
python bench_tests.py foot footswitch        # 41 Hz tone while pressing the footswitch
python bench_tests.py latency latency_effect # round trip of 20 clicks
python bench_tests.py zin zin_passive        # input impedance
python bench_tests.py analyse results/lowdecay_min.wav
```

Each test writes `results/<name>.*` and appends a line to `results/log.txt`.

## Team

| Name | Department |
|---|---|
| İsmail Buğra Kuru | Computer Engineering |
| Arda Güneş | Computer Engineering |
| Enes Altındirek | Computer Engineering |
| Egemen Öztürk | Biomedical Engineering |
| Muhammed Ömer Korkmaz | Biomedical Engineering |
