# Sneaky Gestures V2: Glove MIDI Controller

<img src="build/13-glove-front.jpg" width="49%" alt="Sneaky Gestures V2 - Front"><img src="build/14-glove-back.jpg" width="49%" alt="Sneaky Gestures V2 - Back">


A wearable BLE-MIDI gestural instrument. Touch your thumb to conductive pads on the other fingers to play notes; a flex sensor in the index finger plays glissando, the thumb FSR sends aftertouch and the
accelerometer streams two continuous MIDI CCs. A 7-LED RGBW strip on the back 
of the hand brings the bling when playing notes and displays the current mode at a glance.

Built on a **Seeed XIAO nRF52840 Sense**. Transmits as a standard BLE-MIDI
device — pair it with any DAW, hardware synth, or mobile MIDI host.


<img src="build/15-glove-bend1.jpg" width="49%" alt="Sneaky Gestures V2 - Front bending"><img src="build/16-glove-bend2.jpg" width="49%" alt="Sneaky Gestures V2 - Back bending">

---
Youtube Demo:

[![Sneaky Gestures V2](https://i.ytimg.com/vi/-hAtGIP00vk/maxresdefault.jpg)](https://www.youtube.com/watch?v=-hAtGIP00vk)


## Features

- **12 finger pads** (3 per finger × 4 fingers) playing scale-quantized MIDI
- **20 scales** including major, minor, modes, phrygian, pentatonic, blues, exotic
  modes — selectable live. Don't like my scales? Add your own!
- **Flex-bend** continuous **glissando** sweep mapped across the configured note range,
  scale-quantized
- **Two-axis accelerometer CCs** — CC1 / CC11 by default, swappable or changeable
- **Channel aftertouch** from the thumb FSR
- **Smooth, low-latency continuous control** — the accelerometer CCs, aftertouch,
  and flex bend each run through an adaptive (One Euro) low-pass filter that
  stays rock-steady when the hand is still yet tracks deliberate gestures with
  little lag; the CCs and aftertouch are interpolated so no value is skipped.
  Per-input tuning values are defined at the top of `main.cpp` (declared as
  externs in `FilterConfig.h`). The onboard IMU adds a hardware low-pass (LPF2)
  ahead of the software filter.																				   
- **Tap tempo** with sub-menus for key/root transpose, BPM nudge, CC swap, and
  the flex-range editor — works alongside incoming MIDI clock
- **Tempo-tracking pitch bend** — automatically retunes to the host's clock
  so samples stay in pitch when the project tempo changes
- **63 presets** persisted to onboard flash; MIDI Program Change for preset recall 
- **Save / load confirmation flash** — a 300 ms LED bar confirms each preset
  write (orange→cyan) and recall (green→cyan)
- **Serial patch backup/restore** — dump every preset to the USB serial console
  and paste them back, each line CRC-checked before it's written to flash
- **Per-channel stuck-note prevention** for reliable BLE-MIDI
- **Quantization grids** for both finger notes and flex notes (off / 1/8 /
  1/16 / 1/32), locked to internal tempo or external MIDI clock

<img src="documentation/Sneaky-Gestures_Controls.png" width="50%" alt="Sneaky Gestures V2 - Controls">

## Hardware

| Component       | Where                            | Connection                        |
|-----------------|----------------------------------|-----------------------------------|
| MCU             | Wrist                            | Seeed XIAO nRF52840 Sense         |
| LED strip       | Back of hand                     | 7 × SK6812 RGBW on pin 5           |
| Multiplexer     | Inline                           | CD74HC4067, S0–S3 on pins 9/8/7/6 |
| Touch pads      | 16 on the fingers + thumb common | Mux inputs                        |
| Flex sensor     | Index finger back                | Analog A2                         |
| FSR             | Thumb pad                        | Analog A1                         |
| IMU             | Onboard                          | LSM6DS3 (Sense board), I²C 0x6A   |
| Battery         | LiPo, JST connector              | `PIN_VBAT` monitor                |
| Boost Converter | Underneath the SK6812            | 5V regulator for the SK6812       |
| Silver Fabric   | 16 finger contact pads           | 16 channel pins of CD74HC4067     |

Bill of Materials and schematics: [README.md](hardware/README.md)
 
## LED display

The strip is the only on-device feedback. Each mode repaints it with a distinct
meaning — notes ripple outward from the played knuckle, the flex bar fills as
the finger bends, octave/spread/scale flash brief indicators, and the tap-tempo
and preset-browser modes each host several sub-views with their own LED layouts.

The full visual reference is in [LED_Mode_Reference.html](https://htmlpreview.github.io/?https://github.com/sneak-thief/Sneaky-Gestures-V2/blob/main/documentation/LED_Mode_Reference.html)


## Make it and play it 

- Build images [README.md](build/README.md)
- User guide [README.md](documentation/README.md)
- LED display [LED_Mode_Reference.html](https://htmlpreview.github.io/?https://github.com/sneak-thief/Sneaky-Gestures-V2/blob/main/documentation/LED_Mode_Reference.html)


## Software Build

This is a [PlatformIO](https://platformio.org/) project targeting the Adafruit
nRF52 BSP which is also used by the Seeed XIAO Sense. 

[Install Seeed XIAO Sense toolchain](https://wiki.seeedstudio.com/xiao_nrf52840_with_platform_io/)

```sh

#Install Adafruit nrfutil to be able to automatically upload the firmware
pip3 install --user adafruit-nrfutil

# Build
platformio.exe run

# Upload 
platformio.exe run --target upload

# Clean
pio run -t clean
```

### Dependencies

All declared in `platformio.ini`:

- Adafruit_NeoPixel
- Adafruit Bluefruit nRF52 BSP
- FortySevenEffects/MIDI Library
- Seeed Arduino LSM6DS3
- Adafruit LittleFS
- Lightweight-CD74HC4067-Arduino

## Usage

1. Power on. The strip flashes the battery level briefly, then advertises via
   BLE as `Sneaky Gestures MIDI`.
2. Pair from your host. The glove appears as a MIDI input.
3. Play by touching the thumb to a finger pad. The lit knuckle and the colour
   ripple confirm the note.
4. **Hold octave-up for 1 s** to enter the tap-tempo menu (transpose, tempo
   nudge, CC swap, flex range — all inside).
5. **Hold octave-down for 1 s** to enter the preset browser (load, save,
   quantize, brightness, tempo-bend).
6. **Hold the pinky palm for 1 s** to enter scale-edit mode (ch3/ch6 scroll
   through 20 scales; auto-exits after 3 s idle).
7. **Quick-tap the pinky palm** to cycle the note-spread (1–4).
8. **Double-tap the back of the hand** to flash the battery level.


## Serial patch backup & restore

Presets can be backed up and restored over the USB serial monitor (115200 baud),
independent of any BLE host. Each patch is emitted as one self-contained
`PATCH <slot> <base64>` line with an embedded CRC32, so a corrupted paste is
rejected before it ever touches flash.

| Command | Action |
|---------|--------|
| `HELP` | List the commands |
| `LIST` | Show which slots hold a valid patch |
| `DUMP` | Print a `PATCH` line for every non-empty slot (bulk backup) |
| `DUMP <n>` | Dump just slot `n` |
| `LOAD <slot> <base64>` | Restore a pasted line to that slot (CRC + magic + version checked) |
| `FORMAT YES` | Reformat the filesystem (erases all patches) |

**Backup:** type `DUMP`, copy the `PATCH` lines out of the terminal, save them to
a file. **Restore:** paste a line back as `LOAD 0 <base64>`. Dump presets
*before* flashing firmware that bumps the patch version, as old-version patches
are rejected on load.

> A `FACTORY_RESET` build flag in `main.cpp`, when set to `1`, reformats internal
> flash on boot — clearing both all presets and the BLE bonding data — as a
> recovery path for corrupted flash or "advertises but won't connect" pairing
> issues. Set it back to `0` and reflash afterward.

## Repository layout

```

├── src/
│   ├── main.cpp                                firmware entry: input scan, MIDI, BLE, presets
│   ├── GloveState.h                            shared musical/tempo/preset globals (extern)
│   ├── ScaleQuant.{h,cpp}                      scales, pitch mapping, key/spread, quantize grids
│   ├── TempoControl.{h,cpp}                    tempo helper (setTempo)
│   ├── Presets.{h,cpp}                         patch persistence + serial backup/restore console
│   ├── LedDisplay.{h,cpp}                      LED rendering module
│   ├── OneEuroFilter.h                         header-only adaptive low-pass filter
│   ├── FilterConfig.h                          per-input filters (accel / aftertouch / flex)
│   ├── DebugSerial.h                           debug-print macros
│   └── TempoPitchShifter.{h,cpp}               inlined pitch-bend math library
├── hardware/
│   ├── README.md                               Bill of Materials
│   ├── Sneaky-Gestures-V2-Schematic_V1.0.png   Schematics V1 (png)
│   └── Sneaky-Gestures-V2-Schematic_V1.0.pdf   Schematics V1 (pdf)
├── lib/Lightweight-CD74HC4067-Arduino-main
│   ├── README.md                               Lightweight 4067 mux/demux library 
│   └── light_CD74HC4067.{h,cpp}                Lightweight 4067 mux/demux library 
├── build/
│   ├── README.md                               build description
│   └── 00*.jpg - 17*.jpg                       build images (jpg)
├── documentation/
│   ├── README.md                               user guide
|   └── LED_Mode_Reference.html                 illustrated LED reference
├── platformio.ini                              platformio setup
└── README.md                                   this file

```

## License

GNU GENERAL PUBLIC LICENSE Version 3

## History

The original wired Sneaky Gestures V1 was first developed in 2012 and based on the [ACSensorizer](https://www.midibox.org/dokuwiki/acsensorizer_04)  / [MIDIbox](https://www.ucapps.de/) platform:

Development thread for V1:
- [https://forum.midibox.org/t/ac-sensorizer-glove/16883](https://forum.midibox.org/t/ac-sensorizer-glove/16883)

I perfomed live on tour with V1 for a year for my [Sneak-Thief](https://sneak-thief.com) project. V2 replicates most of the features of V1, with the obvious addition of BLE, LEDs, 12 notes instead of 8 and modal controls directly on the glove. V2 will be used live for my post-industrial / EBM project, [INVOLUCIJA](https://involucija.org). Follow updates here - [https://instagram.com/invo.lucija/](https://www.instagram.com/invo.lucija/).    

Fun fact: Imogen Heap's team for her MiMu gloves referenced Sneaky Gestures V1 in their [development blog](https://theglovesproject.com/data-gloves-overview/).

Coda: _the lost glove is happy_

