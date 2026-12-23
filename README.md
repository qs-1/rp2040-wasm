# rp2040-wasm

An emulator of the RP2040, the chip on the Raspberry Pi Pico, written in C and compiled to WebAssembly. It runs
.uf2 files as they are, in Node or a browser. You load one, run it for a stretch of the chip's own time, and look at
what it printed and did to its pins.

## Example

```sh
npm install rp2040-wasm
```

With MicroPython's .uf2 for the Pico ([download](https://micropython.org/download/RPI_PICO/)):

```js
import { readFileSync } from 'node:fs';
import { RP2040 } from 'rp2040-wasm';

const chip = await RP2040.create();
chip.loadUf2(readFileSync('RPI_PICO.uf2'));
chip.usb(true); // plug it into a computer that opens its serial port
chip.run(1_000_000); // microseconds, so one second

chip.serialWrite('from machine import Pin; Pin(15, Pin.OUT).on(); print(6 * 7)\r');
chip.run(100_000);

console.log(new TextDecoder().decode(chip.serialRead()));
console.log('GPIO15 is', (chip.pins.out >> 15) & 1);
```

This prints MicroPython's banner, the line typed at its prompt, 42, and `GPIO15 is 1`.

Two more are in `examples/`. `node examples/run-uf2.mjs program.uf2 [seconds]` runs a .uf2 in the terminal, and
`node examples/i2c-sensor.mjs` has MicroPython read a temperature sensor written in JavaScript.

With a bundler, pass the core and the boot ROM by URL. In Vite:

```js
import core from 'rp2040-wasm/rp2040.wasm?url';
import rom from 'rp2040-wasm/bootrom-b2.bin?url';

const chip = await RP2040.create({ core, rom });
```

## What you can do with a chip

`src/index.d.mts` documents every method. The main ones:

| | |
| --- | --- |
| `loadUf2(bytes)`, `flash`, `reset()` | Load a program and start it. A file that can't run throws an error saying why. |
| `run(us)`, `runCycles(n)`, `timeUs`, `at(timeUs, fn)` | Run it, and call something at a given time. |
| `usb(on)`, `serialWrite(data)`, `serialRead()`, `uartRead(0)` | The USB serial port, and what the UARTs send. |
| `pins`, `drive(mask, levels)`, `adc(channel, volts)`, `bootsel(on)` | The pins, the analogue inputs and the BOOTSEL button. |
| `watch(mask)`, `onChange` | Hear of each change on some pins, with its time. |
| `connect(device)`, `tap(i, bus)` | Put a device on the pins, or read whole words off an SPI or I2S bus. |
| `status(core)`, `fault`, `reg`, `step`, `read`, `write` | See why a program stopped, and debug it. |

`rp2040-wasm/devices` has an I2C device, an I2C device made of registers, an SPI device and the far end of a UART:

```js
import { i2cRegisters } from 'rp2040-wasm/devices';

const sensor = i2cRegisters(chip, { sda: 4, scl: 5, address: 0x48 });
sensor.registers[0] = 0x19; // what the program reads from register 0
```

They work on the pins, so they answer the chip's own I2C, SPI and UART, PIO programs, and code that moves the pins
itself.

## What it emulates

- Both Cortex-M0+ cores: every instruction, interrupts and their priorities, SysTick, sleep, and HardFaults.
- PIO, DMA, the timer, PWM, the ADC, UART, SPI, I2C (both ends), the RTC, the watchdog and the resets.
- The SIO: the FIFOs between the cores, spinlocks, the divider and the interpolators.
- The clocks: oscillators, PLLs and dividers, so changing the clock changes what runs from it.
- 2 MB of flash, through the chip's own boot ROM, so programs can erase and write it. Programs made to run from RAM too.
- USB as a device, with a computer at the other end that opens a serial port (CDC).

An instruction takes the number of cycles the datasheet gives. These things aren't emulated:

- Waiting for the flash, and for a RAM bank something else is using. Code that misses the flash cache a lot runs
  faster here than on a Pico.
- The cores in exact step. They take turns of up to 2048 cycles (16 µs at 125 MHz), so one can see what the other
  wrote to RAM that much late.
- Instant answers to PIO. What a PIO program does to a `stop` pin (see `connect`) reaches the device up to 128 cycles
  late.
- USB as a host, and USB devices other than a serial port.
- The memory protection unit, dormant mode, the clock output pins, the flash cache's counters, SPI's TI and
  Microwire formats, and IrDA.
- The Pico W's radio, more than 2 MB of flash, and the RP2350 (Pico 2).

The tests compare it with the documents and with rp2040js, not with a real chip. Besides MicroPython it has been tried
with about 60 of Raspberry Pi's [C examples](https://github.com/raspberrypi/pico-examples). One of them,
`pio_i2c_bus_scan`, stops at the second address it tries. That follows from the datasheet's description of autopull, but
whether a real chip does the same isn't known.

## Speed

On a laptop's processor from 2016 (Intel Core i7-7500U), in Node 24:

| | Interpreted | Compiled (default) | rp2040js 1.4.3 |
| --- | --- | --- | --- |
| A loop of arithmetic, in millions of instructions a second | 120 | 830 | 20 |
| MicroPython counting in a loop, against a real 125 MHz chip's time | 1.0× | 3.1× | 0.15× |

"Compiled" is `src/jit.mjs`, which turns the code that runs most into WebAssembly as the program goes. The results
are the same either way; `RP2040.create({ jit: false })` turns it off. A program that waits costs little: MicroPython
at its prompt runs about 3000 times faster than real time.

`npm run bench` and `npm run bench:micropython` measure this. They compare with rp2040js once `npm test` has fetched
it.

## Building and testing

```sh
npm ci
npm test              # fetches rp2040js's tests the first time
npm run test:jit      # the same, with every instruction compiled
npm run fuzz          # random programs, compiled against interpreted
npm run typecheck
npm run build         # native/ to dist/rp2040.wasm
```

Building needs [Zig](https://ziglang.org/) 0.17 for its C compiler: `pip install ziglang`, or set `ZIG` to a zig
executable. `dist/rp2040.wasm` is in the repository, so you only need this to change the C.

The tests are:

- `tests/thumb.test.ts`: every 16-bit instruction, and the 32-bit ones, against a second description of them written
  from Arm's manual: registers, flags, memory, faults and cycles.
- `tests/exceptions.test.ts`, `tests/datasheet.test.ts`, `tests/pwm.test.ts`: interrupts and faults, and the
  peripherals, against Arm's manual and the RP2040 datasheet.
- `tests/exact.test.ts`: what the core skips or puts off to go faster changes nothing a program could see.
- `tests/firmware.test.ts`, `tests/devices.test.ts`, `tests/api.test.ts`: MicroPython, the devices, and the
  JavaScript around the core.
- `tests/rp2040js/`: [rp2040js](https://github.com/wokwi/rp2040js)'s own tests, run against this core. Where the two
  disagree, the test is marked as expected to fail and says why.

## Licences

The code is under the MIT licence (`LICENSE`). The chip's boot ROM, `dist/bootrom-b2.bin`, comes with the package and
is Raspberry Pi's. Most of it is under the BSD 3-clause licence, and its floating-point library, by Mark Owen, is
under the GPL version 2. `NOTICE.md` has the terms, and those of rp2040js's tests and the MicroPython build the
tests use.
