# ATmega firmware (experimental)

Firmware for the ATmega328P on the P1P2MQTT bridge, written from scratch for the Daikin F1/F2
(DIII-NET) bus. It speaks the serial line protocol the `daikin_diii` component expects from
P1P2Monitor: `R`/`E` lines with the frames, `*` lines with messages, and `1P2P`-prefixed commands
from the ESP (`W`, `V`, `T`, `O`; `G`/`H` are accepted and do nothing). It contains no P1P2Monitor
code: only the line format and commands are the same, so the component works with either firmware.

You don't need it: the component works with the stock P1P2Monitor (F1F2 build). Use this one if you
want firmware you can read and change, and accept that it has had less testing.

| File | What |
| --- | --- |
| `src/hbs.c`, `src/hbs.h` | Bit and frame layer without hardware access: edge times to bytes (parity, framing, alignment), frame length and checksum, transmit timing, line format |
| `src/cmd.c`, `src/cmd.h` | The `1P2P` commands. A write must be the ACK (`06`) or a whole frame with the right length and checksum, and never from source `0A` (the iTM's address) |
| `src/main.c` | Hardware: Timer1 capture (receive) and compare output (transmit), USART to the ESP, LEDs, serial enable |
| `test/test_hbs.c` | Host tests, including a round trip of every frame of a bus log |

Hardware facts it relies on (bridge v1.2/v1.3): 8 MHz crystal; bus receive on PB0 (ICP1, idle high,
a 0 bit is a falling edge and half a bit low); bus transmit on PB1 (OC1A, idle high, low for the
first half of a 0 bit); the transceiver echoes the bus on PB0, which is how each written byte is
checked; PB5 is the ESP's serial enable (GPIO15); PD5/PD6 are the write/read LEDs, active low.
Fuses: lfuse 0xDE, hfuse 0xD6, efuse 0xFD. There is no bootloader: the empty boot section runs
through to address 0.

Timing rule: the transmit compare interrupt must program the end of each pulse within half a bit
(52 us). The capture interrupt therefore only stores edge times; the main loop decodes them. A
first version decoded in the interrupts and lost bits on a live bus.

## Build and test

PlatformIO comes with ESPHome (`pipenv install`, see [Development](../README.md#development)):

```bash
pio run -d atmega-firmware
cc -std=c11 -Wall -Wextra -Werror -Iatmega-firmware/src atmega-firmware/test/test_hbs.c atmega-firmware/src/hbs.c atmega-firmware/src/cmd.c -o /tmp/test_hbs
/tmp/test_hbs tests/fixtures/bus-2026-11-18-0558.tsv
```

## Flash and roll back

First read the ATmega as it is, so you can go back (`atmega-firmware/backup/` is in `.gitignore`):

```bash
avrdude -c avrisp -P net:<bridge-ip>:328 -p m328p -U flash:r:atmega-firmware/backup/stock-flash.hex:i -U eeprom:r:atmega-firmware/backup/stock-eeprom.hex:i
```

Turn on *ATmega programming* (see [docs/atmega.md](../docs/atmega.md)), then flash:

```bash
avrdude -c avrisp -P net:<bridge-ip>:328 -p m328p -e -U flash:w:atmega-firmware/.pio/build/bridge/firmware.hex:i
```

Back to the stock firmware: flash your backup, or the F1F2 hex from a
[P1P2MQTT release](https://github.com/Arnold-n/P1P2MQTT). Turn *ATmega programming* off afterwards;
the component restarts the serial link.

## Status

- Receiving matches the stock firmware on a VRV system with an iTM (frame rate, 100% valid frames,
  ACKs), and the component's writes go out, are read back and confirmed.
- Not tested yet: collisions with another sender, long runs, a busy bus.
