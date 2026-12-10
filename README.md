# SuperOS-303 (1890/Vox Dei CPU)

## $\color{red}{\textsf{SuperOS303 MSW Vox Dei}}$

> **This is not the SuperOS303-CPU firmware.** This repository is the firmware for the Michigan Synth Works Vox Dei CPU, which runs on an AT90USB1286 ("1890"). Our SuperOS303 CPU firmware will be available in the next few weeks.

Firmware for the TB-303 CPU replacement on Michigan Synth Works Vox Dei boards, targeting Teensy++2.0 using PlatformIO.

## Firmware Vox 1.0

SuperOS-303 Vox 1.0 is the official release; it replaces the 1.2.0 beta. Download it from the [Releases](https://github.com/bjornlustic/SuperOS-303/releases/latest) page. The 303 reports its version as "Vox 1.0".

Vox 1.0 adds the Filter Lane, the filter LFO and CC 74 cutoff control, and removes variations 2 and 3 (and chords on variation 3) to make room. Updating from 1.1.x keeps variation 1 of every pattern with its probability, ratchets, length, direction and scale, plus tracks, chains and settings; variations 2 and 3 are deleted. The source in this repository is 1.1.5; Vox 1.0 is published as a binary release.

## Building 1.1.x

It uses the Arduino-compatible Teensy framework, so using Arduino IDE to build it also works - just open the `src/src.ino` file. Make sure you have the Teensy libraries installed in Boards Manager and select "Teensy++ 2.0".

## Hardware

It should run on any AT90USB1286 microcontroller board with compatible pinouts, like the [MSW V0X DEI](https://michigansynthworks.com/products/os-303). The `src/pins.h` file contains the vital mappings between the Teensy pins and the TB-303 circuit pins; this could be edited/replaced for porting to a different chip. The driver code uses direct port manipulation for efficiency; more portable code using `digitalWriteFast()` is left commented out.

## Engine

A very cool sequencer implementation with patterns saved to EEPROM. Includes interactive web editor that can be run locally or be found on the website.  

## Update via MIDI SysEx

A basic bootloader enables updates via MIDI. Hold the "Write/Next/Tap" button on startup to enter the bootloader; 4 LEDs will light up solid - PITCH, TIME, FUNCTION, and A#. Use a program like Sysex Librarian or MIDI-OX to send the "update.syx" file from a PC, taking care to throttle the send speed... (if it fails, you might need to send it slower!)

## Development

Building the firmware primarily uses the [PlatformIO](https://docs.platformio.org/en/latest/core/installation/methods/installer-script.html) toolchain. Run `pio run` from the repo root; the app build runs `tools/makesyx.py` and writes `app-update.syx` for the MIDI bootloader. You might have to run `pip install intelhex` once locally.

### Arduino IDE (optional)

Install [Arduino 1.8.x](https://www.arduino.cc/en/software) and [Teensyduino](https://www.pjrc.com/teensy/td_download.html) (adds Teensy boards). Open `src/src.ino`, set **Tools → Board → Teensy++ 2.0** and CPU speed 16 MHz, then compile or upload. The sketch uses `main.cpp` in the same folder. For a SysEx file matching PlatformIO output, use `pio run -e app` and deploy `app-update.syx`.

If you fork the repo and enable GitHub Actions workflows, the server will build it for you when code changes are pushed. Anyone logged in to GH can [download the artifact files](https://github.com/djphazer/OS-303/actions/workflows/firmware.yml).

## Credits

SuperOS-303 Authored by Bjorn Lustic 

## Thanks
Big thank you to OS-303 authored by Nicholas J. Michalek (Phazerville) in partnership with [Michigan Synth Works](https://michigansynthworks.com/).
