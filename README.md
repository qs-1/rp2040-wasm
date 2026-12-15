# rp2040-wasm

An RP2040, the Raspberry Pi Pico's chip, emulated in C and built to WebAssembly. Both Cortex-M0+ cores, the
peripherals, the flash, and a USB host that opens a CDC device's serial port. It runs unmodified firmware (.uf2),
MicroPython and a port of Doom among them.

- **Fast.** On one CPU-bound loop in SRAM (`npm run bench`, Node 24) it runs about 125 MIPS interpreted and
  800 MIPS with the JIT (`src/jit.mjs`, which compiles hot Thumb code to WebAssembly). rp2040js runs the same
  loop at 20 MIPS. A real RP2040 core at 125 MHz runs up to 125 MIPS. Real code gains less from the JIT: MicroPython
  in a busy Python loop (`npm run bench:micropython`) runs at about 0.6× real time interpreted and 2.2× with the
  JIT, counting exactly the same number of loops either way. On rp2040js the same loop runs at 0.15× real time, and
  does 7 to 25 times fewer loops a second. A program waiting on a timer or an interrupt costs almost nothing: MicroPython idle at
  its prompt runs thousands of times faster than real time.
- **Timed.** Peripherals run on a scheduler counted in clk_sys cycles: the clock tree, PLLs and dividers, the timer,
  UART, SPI and I2C (controller and target), PWM, ADC, PIO, DMA, USB and the RTC. The SIO's divider and
  interpolators are there too.
- **Checked.** rp2040js's CPU, SIO and PIO tests run unchanged against it, and its other peripheral tests run
  rewritten for it. Where the two disagree the RP2040 datasheet decides (see Tests below). What the core does to go
  faster (skipping the rounds of loops that only wait, working out SPI words when they're looked at) is tested to
  change nothing a program or a circuit could see.

## Use

```js
import { readFileSync } from 'node:fs';
import { RP2040 } from 'rp2040-wasm';

const chip = await RP2040.create();
chip.loadUf2(readFileSync('blink.uf2'));
chip.usb(true); // plugged into a computer that opens its serial port
chip.run(1_000_000); // a second of chip time
console.log(new TextDecoder().decode(chip.serialRead()));
```

`node examples/run-uf2.mjs program.uf2 [seconds]` runs a .uf2 and prints its USB serial and UART0 output.
Typing goes to the USB serial port. `node examples/i2c-sensor.mjs` has MicroPython read a temperature sensor
written in JavaScript.

### Devices (`src/devices.mjs`)

Simulated parts for a program to talk to: an I2C target, a register file on I2C, an SPI target in any of the four
modes, and the far end of a UART.

```js
import { i2cRegisters, spiDevice, uartDevice } from 'rp2040-wasm/devices';

const sensor = i2cRegisters(chip, { scl: 5, sda: 4, address: 0x48 });
sensor.registers[0] = 0x19; // what the program reads from register 0

spiDevice(chip, { sck: 18, mosi: 19, miso: 16, cs: 17, mode: 0, onByte: (b) => b ^ 0xff });

const uart = uartDevice(chip, { tx: 0, rx: 1, baud: 115200, onByte: (b) => console.log(b) });
uart.write('hello');
```

They work on the wires, edge by edge, as the real parts do, so they answer the chip's I2C, SPI and UART blocks,
PIO programs and bit-banged code alike. A device built on `connect` and `at` does the same; the ones in
`src/devices.mjs` are about 230 lines in all. Each edge a device must answer stops the chip and comes back to
JavaScript, so this suits sensors, flash commands and serial traffic. For a bus that only carries data out at high
speed, such as a display's SPI, `tap` hands over whole words instead.

The chip's boot ROM, Raspberry Pi's official B2 image, comes as `dist/bootrom-b2.bin`, apart from the core and under
its own licence (NOTICE.md). `create()` loads both from beside the package. With a bundler, pass their URLs as
`core` and `rom`: in Vite, `import coreUrl from 'rp2040-wasm/rp2040.wasm?url'` and
`import romUrl from 'rp2040-wasm/bootrom-b2.bin?url'`.

### API (`src/index.d.mts`)

| | |
| --- | --- |
| `RP2040.create({ core?, rom?, jit? })` | A chip. `jit` defaults to true. |
| `loadUf2(bytes)`, `flash`, `flashChanged()` | Writes a .uf2 into the 2 MB flash and resets the chip. `flash` is a live view of the flash. |
| `reset()` | Power-on reset. |
| `run(us)`, `runCycles(n)` | Runs the chip on, by its own time or by clk_sys cycles. |
| `timeUs`, `cycles`, `clockHz` | The chip's clock. |
| `cpuSpeed` | 1 is the chip. At 0.5 the cores get through half as much, while the clock, the timers and the peripherals keep their time: for a host that can't keep up with a heavy program but should run it by the real clock. |
| `pins` | `{ out, oe, in, pullUp, pullDown }`: one bitmask each, bit n for GPIO n. |
| `drive(mask, levels)` | Pins the host drives. |
| `connect(device)`, `at(timeUs, fn)`, `wires` | Devices on the pins: what each drives, its pull-ups, the pins it must answer on, and callbacks at chip times. The wires resolve as they do on a board: a low wins, and a pin nothing drives follows its pulls. |
| `watch(mask, stop?)`, `onChange` | Reports each change on the watched pins, with its time in µs. A change on a `stop` pin ends the chip's run at that moment, so the host can answer before the chip reads the pin again. |
| `tap(i, { mode, clock, data, select })` | Reads a serial (SPI-style) or I2S bus off the pins and reports whole words through `onChange`, for devices that only need the data. |
| `adc(ch, volts)`, `bootsel(pressed)` | Analogue inputs (GP26–29) and the BOOTSEL button. |
| `usb(plugged)`, `serialOpen`, `serialWrite(data)`, `serialRead()` | The USB cable and the CDC serial port. |
| `uartRead(i)` | What UART0/1 has transmitted. Its TX pin carries the same bytes bit by bit. |
| `reg`, `setReg`, `halt`, `step`, `read`, `write` | Debug access: registers (numbered as GDB numbers them), single steps, and the bus as either core sees it. |
| `exports` | The core's own exports (`native/chip/host.c`). |

## Build

`npm run build` compiles `native/rp2040.c` (the chip files in `native/chip/` are included into it) to
`dist/rp2040.wasm`. It needs Zig's clang: set `ZIG` to a zig executable, or install `pip install ziglang`.
The build is deterministic. `--rom dist/bootrom-b2.bin` also builds a core with the ROM inside,
`dist/rp2040-rom.wasm`. `node scripts/fetch-bootrom.mjs` downloads the ROM from Raspberry Pi's release and checks
it matches `dist/bootrom-b2.bin`.

## Tests

`npm test` (`npm run test:jit` runs every single step as a compiled block), `npm run fuzz` (compiled code
against the interpreter, on random Thumb blocks and whole random programs) and `npm run typecheck`.

- `tests/rp2040js/`: rp2040js's tests at v1.4.3, fetched by `sync.mjs`. The instruction, SIO and PIO specs run
  as written, through `driver.ts`. The core, timer, PWM, DMA, clocks and UART specs are rewritten in
  `adapted/` to use registers, pins and chip time instead of rp2040js's internals.
- `tests/datasheet.test.ts`: one check for each bug those tests found, against the datasheet.
- `tests/firmware.test.ts`: MicroPython boots, answers over USB serial, runs a thread on core 1, blinks a pin
  and reads the ADC.
- `tests/devices.test.ts`: each device against MicroPython's own drivers: hardware I2C (100 and 400 kHz),
  SoftI2C, hardware SPI, SoftSPI and a by-the-book bit-banged master in all four modes, and both the UART block
  and a PIO UART.

Where this core and rp2040js disagree, each rp2040js test is kept as `it.fails`:

| Test | Here | rp2040js |
| --- | --- | --- |
| DBG_PADOUT (3 tests) | All 32 bits, as the datasheet lists them. | Only GPIO 0–29. |
| OUT EXEC on a disabled state machine | The instruction runs on the machine's next clock. | It runs at once. |
| TXSTALL after PULL | No flag: the test's PULL is non-blocking, because rp2040js's assembler inverts the Block bit, and TXSTALL is set only for a blocking PULL (datasheet 3.4.7). | Flag set. |

Other differences: rp2040js starts clk_sys at 125 MHz, but the chip starts on the ring oscillator. It treats UDF
as a breakpoint, but ARMv6-M makes it a HardFault. It clears a pending interrupt when the interrupt's line
drops, but the NVIC keeps it pending. And it runs only core 0.

Known gaps: past 2 MB the flash reads 0, where a real 2 MB chip repeats its contents. PIO's OUT_STICKY isn't
modelled. An SVC while PRIMASK is set doesn't escalate to HardFault. A UF2 that loads only into RAM (`no_flash`)
doesn't run. The USB controller works only as a device.
