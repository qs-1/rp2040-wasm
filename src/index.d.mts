/** Where the core is, beside this package: dist/rp2040.wasm. */
export const wasmUrl: URL;
/** The RP2040's boot ROM (B2), dist/bootrom-b2.bin: see NOTICE.md for its licence. */
export const romUrl: URL;

/** The core, compiled, from bytes, a URL or a fetch response; by default dist/rp2040.wasm. */
export function compileCore(
  source?: BufferSource | URL | string | Response | WebAssembly.Module,
): Promise<WebAssembly.Module>;

/** The memory a UF2 file writes, as blocks of bytes and where each goes; empty if it isn't one for the RP2040. */
export function uf2Blocks(bytes: ArrayBufferLike | ArrayBufferView): { address: number; data: Uint8Array }[];

/** Why a core faulted. On the chip each is a HardFault. */
export interface Fault {
  /** How many there have been since reset. */
  count: number;
  core: 0 | 1;
  /** The instruction it was at. */
  pc: number;
  /** The address it couldn't use: the same as `pc` if it was the instruction itself. */
  address: number;
  /** In words, such as "unaligned access". */
  why: string;
}

export interface Options {
  /** The 16 KB boot ROM: by default dist/bootrom-b2.bin, the official B2 image. */
  rom?: Uint8Array | URL | string | Response;
  /** The core: by default dist/rp2040.wasm. */
  core?: BufferSource | URL | string | Response | WebAssembly.Module;
  /** Compile hot code to WebAssembly as it runs (default true). Same results, several times faster. */
  jit?: boolean;
}

/** A change the chip made, handed to onChange while it runs. Masks have bit n for GPIO n. */
export type Change =
  | { kind: 'pins'; timeUs: number; changed: number; out: number; oe: number }
  | { kind: 'pulls'; timeUs: number; changed: number; out: number; oe: number; pullUp: number; pullDown: number }
  /** A word a tap took off a bus: serial taps give 8 bits; I2S taps a sample, its first `bits` bits from the top of `value`. */
  | { kind: 'word'; timeUs: number; tap: number; bits: number; value: number; channel?: number };

export interface Pins {
  /** What it drives, on the pins where `oe` is set. */
  out: number;
  oe: number;
  /** What it reads. */
  in: number;
  pullUp: number;
  pullDown: number;
}

export class RP2040 {
  /** A chip, not yet running: loadUf2 (or reset) starts it. */
  static create(options?: Options): Promise<RP2040>;
  constructor(instance: WebAssembly.Instance, options?: { rom?: Uint8Array; jit?: boolean });

  /** The core's own exports (native/chip/host.c), for what this class doesn't cover. */
  readonly exports: Record<string, (...args: number[]) => number> & { memory: WebAssembly.Memory };
  readonly instance: WebAssembly.Instance;
  /** Called with each change on the watched pins and each word a tap takes, in time order, during run(). */
  onChange: ((change: Change) => void) | null;

  /** The 2 MB flash, as a live view. After changing it while the chip runs, call flashChanged. */
  readonly flash: Uint8Array;
  flashChanged(offset?: number, length?: number): void;
  /**
   * Erases the flash, writes a .uf2 into it and resets; returns the number of blocks written. A .uf2 made to run
   * from RAM is started there and leaves the flash as it is; a reset() after that starts what's in the flash.
   * Throws if the file isn't a .uf2, isn't for the RP2040, is cut short or doesn't fit.
   */
  loadUf2(bytes: ArrayBufferLike | ArrayBufferView): number;
  /** Power-on reset: memory cleared, the flash kept. */
  reset(): void;

  /** Chip time since power-on, µs. */
  readonly timeUs: number;
  /** clk_sys cycles since power-on. */
  readonly cycles: number;
  /** clk_sys now, Hz. */
  readonly clockHz: number;
  /**
   * How fast the cores get through their instructions, as a share of what the chip does: 1 (the default) is the chip.
   * Below it the clock, the timers and the peripherals keep their time and only the program does less, so a host that
   * can't keep up with the whole chip can still run it by the real clock. Loops that only wait cost nothing anyway.
   */
  cpuSpeed: number;
  /** Runs the chip on by `us` of its own time. */
  run(us: number): void;
  /** Runs the chip `cycles` clk_sys cycles on. */
  runCycles(cycles: number): void;

  readonly pins: Pins;
  /** The host drives the pins in `mask` to `levels`, as a push-pull output would. drive(0, 0) releases them. */
  drive(mask: number, levels: number): void;
  /** The level on each pin, worked out from the chip, the host and the devices. */
  readonly wires: number;
  /**
   * Hands changes on the pins in `mask` to onChange. A change on a `stop` pin also ends the chip's stretch at that
   * moment, so onChange can drive an answer before the chip reads the pin again.
   */
  watch(mask: number, stop?: number): void;
  /**
   * Puts a device on the pins (src/devices.mjs has I2C, SPI and UART ones). It hears every change of level on
   * `pins`, and can drive the pins in `drives`: set(gpio, null) releases a pin, so a device can drive open-drain
   * lines. It adds pull-ups on `pullUp`. On a wire, a low wins; a wire nothing drives follows its pulls, or keeps
   * its level. A change on a `stop` pin halts the chip at that moment, until onLevels has answered.
   * If connecting it changes a level, onLevels is called before connect returns.
   */
  connect(device: {
    pins?: number;
    drives?: number;
    pullUp?: number;
    stop?: number;
    onLevels?: ((levels: number, changed: number, timeUs: number) => void) | null;
  }): { set(gpio: number, level: 0 | 1 | null): void; disconnect(): void };
  /** Calls `fn` when the chip's time reaches `timeUs`, during run, for a device that keeps its own time. */
  at(timeUs: number, fn: () => void): void;
  /** Tap `i` (0-3) reads a bus off the pins and hands each word to onChange. `select` 31: none. */
  tap(i: number, bus: { mode?: 'serial' | 'i2s' | 'off'; clock?: number; data?: number; select?: number }): void;
  /** ADC input `channel` (0-3: GP26-29, 4: the temperature sensor, 0.706 V at 27 °C) at `volts`. */
  adc(channel: 0 | 1 | 2 | 3 | 4, volts: number): void;
  /** The BOOTSEL button. */
  bootsel(pressed: boolean): void;

  /** Plugs the USB cable into a computer that opens the device's serial port (USB CDC). */
  usb(plugged?: boolean): void;
  /** Whether the computer has the serial port open. */
  readonly serialOpen: boolean;
  /** Types into the serial port: sent as the device takes it, while the chip runs. */
  serialWrite(data: string | Uint8Array): void;
  /** What the device has sent on its serial port since the last read. */
  serialRead(): Uint8Array;
  /** What UART `i` has transmitted since the last read. */
  uartRead(i: 0 | 1): Uint8Array;

  /**
   * What core `core` (0 if left out) is doing. 'waiting' is a WFI or WFE; 'halted' is by halt() or at a BKPT; 'locked
   * up' is a core that faulted while it was handling a fault, which only a reset gets out of.
   */
  status(core?: 0 | 1): 'running' | 'waiting' | 'halted' | 'locked up';
  /** The last fault since reset, or null: why a program has crashed. */
  readonly fault: Fault | null;

  /** Core `core`'s register `n`, as GDB numbers them: r0-r12, 13 sp, 14 lr, 15 pc, 16 xPSR, 17 MSP, 18 PSP, 19 PRIMASK, 20 CONTROL. */
  reg(core: 0 | 1, n: number): number;
  setReg(core: 0 | 1, n: number, value: number): void;
  /** Halts core `core`, or lets it go. */
  halt(core: 0 | 1, on?: boolean): void;
  /** Runs one instruction on a halted core. */
  step(core: 0 | 1): void;
  /** A read through the bus as core `core` makes it (-1: the debugger). Reads of peripherals can have effects. */
  read(address: number, size?: 1 | 2 | 4, core?: -1 | 0 | 1): number;
  write(address: number, value: number, size?: 1 | 2 | 4, core?: -1 | 0 | 1): void;
}
