# SuperOS303 Firmware

TB-303 CPU firmware for the Michigan Synth Works Vox Dei, the SuperOS303 CPU v1.2 (AT90 + FRAM) and the SuperOS303 CPU v1.5 (STM32). Each board has its own branch and its own releases.

> This branch: **stm32**, the SuperOS303 CPU v1.5, STM32.

## Which one is mine?

| Board | Chip | Code | Latest release | Manual | Updates over |
|---|---|---|---|---|---|
| Michigan Synth Works Vox Dei | AT90USB1286 | [`vox`](../../tree/vox) | [Vox 1.0](../../releases/tag/vox-1.0) | [Manual](https://superos303.com/doc/303?board=std) | DIN MIDI |
| SuperOS303 CPU v1.2 | AT90USB1286 + FRAM | [`fram`](../../tree/fram) | [FRAM 1.1.0](../../releases/tag/fram-1.1.0) | [Manual](https://superos303.com/doc/303?board=fram) | USB-C or DIN MIDI |
| SuperOS303 CPU v1.5 | STM32G0B1 | [`stm32`](../../tree/stm32) | [STM32 1.1.0](../../releases/tag/stm32-1.1.0) | [Manual](https://superos303.com/doc/303?board=v15) | USB-C or DIN MIDI |

All three run the SuperOS-303 sequencer and D650C mode (the original 303 sequencer, run from the 303's mask ROM). The mask ROM is not part of this repository: upload it once from the web editor.

| | Vox Dei | CPU v1.2 | CPU v1.5 |
|---|---|---|---|
| Steps per pattern section | 32 | 64 | 64 |
| Pattern storage | internal flash | FRAM | flash |
| Variations per pattern | 1 | 3 | 3 |

Releases 1.1.5 and earlier are the Vox Dei firmware from before Vox 1.0.

## Updating

The easiest way is the [SuperOS303 web editor](https://superos303.com/editor): connect the 303 and it offers the update made for your board. It never sends one board's firmware to another.

- **Vox Dei**: power on holding WRITE/NEXT until the four mode LEDs light, then send the `.syx` to the 303's MIDI IN (web editor "Update from file", or a SysEx tool with a send delay).
- **CPU v1.2 and v1.5**: the web editor restarts the CPU into its bootloader over USB. Without it, power on holding WRITE/NEXT and send the `.syx`.
- **CPU v1.5, first install or recovery**: hold WRITE/NEXT + BACK at power-on for the STM32 ROM bootloader, then `dfu-util -a 0 -s 0x08000000:leave -D merged.bin` (from the STM32 release).

Updates never touch stored patterns.

## Building

**Vox Dei and CPU v1.2** (`vox` and `fram` branches): [PlatformIO](https://docs.platformio.org/en/latest/core/installation/methods/installer-script.html), plus `pip install intelhex`.

```bash
pio run -e flash-service     # always first: the update file must contain it
pio run -e combined-nousbc   # Vox Dei  -> combined-nousbc-update.syx
pio run -e combined-norom    # CPU v1.2 -> combined-norom-update.syx
```

**CPU v1.5** (`stm32` branch): `arm-none-eabi-gcc` and `make`.

```bash
make -C stm32
python3 tools/makesyx_stm32.py stm32/app/app.bin app-update.syx stm32/boot/boot.bin merged.bin
```

The Arduino IDE cannot build these firmwares: the AT90 builds need PlatformIO's build scripts, and the STM32 build uses `make`.

The SysEx protocol is in `docs/SYSEX_64_STEPS.md`.

## Code layout

- `src/`: the sequencer (`engine.h`, `sequence.h`), MIDI and SysEx (`midi.cpp`), panel and pins (`main.cpp`, `pins.h`, `drivers.h`), storage, and the D650C emulator (`src/d650/`).
- `stm32/` (`stm32` branch only): STM32 bootloader (`boot/`), hardware layer, USB MIDI and flash storage (`app/`).
- `platformio.ini` (AT90 branches): one environment per build.

## Credits

SuperOS-303 by Bjorn Lustic.

Thanks to OS-303 by Nicholas J. Michalek (Phazerville), made with [Michigan Synth Works](https://michigansynthworks.com/), which SuperOS-303 grew from. The uCOM-4 CPU core in `src/d650/emu/ucom4.c` is ported from MAME (BSD-3-Clause, hap).

MIT License, Copyright (c) 2026 Bjorn Lustic, see `LICENSE`. Included open-source software is listed in `THIRD-PARTY-NOTICES.md`.
