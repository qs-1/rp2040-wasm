// An RP2040 (the Raspberry Pi Pico's chip) in WebAssembly: both cores, the peripherals, the flash, and a USB host
// that opens the serial port of a CDC device. Types and documentation are in index.d.mts.
import { createJit } from './jit.mjs';

/** Where the core is, beside this file. */
export const wasmUrl = new URL('../dist/rp2040.wasm', import.meta.url);
/** The RP2040's boot ROM (B2), which the core runs at reset: see NOTICE.md for its licence. */
export const romUrl = new URL('../dist/bootrom-b2.bin', import.meta.url);

const FLASH = 0x10000000;
const SRAM = 0x20000000;
const SRAM_SIZE = 264 * 1024;
/** UF2: flags for blocks that aren't for the chip's memory and for those that name their chip, and the RP2040's name. */
const NOT_MAIN = 0x1;
const HAS_FAMILY = 0x2000;
const RP2040_FAMILY = 0xe48bff56;
const RP2350_FAMILIES = [0xe48bff57, 0xe48bff59, 0xe48bff5a, 0xe48bff5b];
/** The watchdog's scratch registers 4 to 7, where the boot ROM looks for a program to start instead of the flash's. */
const BOOT_VECTOR = 0x4005801c;
const BOOT_MAGIC = 0xb007c0d3;
const ROM_SIZE = 16384;
const CORE_STATES = ['running', 'waiting', 'waiting', 'halted'];
const FAULTS = [
  '', 'read of an address with nothing there', 'write to an address with nothing there', 'unaligned access',
  'ran off to an address with no code', 'undefined instruction', 'branch to an address without its Thumb bit',
  'SVC where it cannot be taken', 'no memory for the stack', 'bad interrupt vector',
];
const TAP_MODES = { off: 0, serial: 1, i2s: 2 };

/** The core, compiled, from bytes, a URL or a fetch response; by default dist/rp2040.wasm. */
export async function compileCore(source = wasmUrl) {
  if (source instanceof WebAssembly.Module) return source;
  return WebAssembly.compile(await bytesOf(source, 'the core'));
}

async function bytesOf(source, what) {
  if (source instanceof URL || typeof source === 'string') {
    const url = new URL(source, import.meta.url);
    if (url.protocol === 'file:') {
      const { readFile } = await import('node:fs/promises');
      source = await readFile(url);
    } else source = await fetch(url);
  }
  if (typeof Response !== 'undefined' && source instanceof Response) {
    if (!source.ok) throw new Error(`couldn't fetch ${what}: ${source.status}`);
    source = await source.arrayBuffer();
  }
  return source;
}

const asBytes = (b) => {
  if (b instanceof Uint8Array) return b;
  if (ArrayBuffer.isView(b)) return new Uint8Array(b.buffer, b.byteOffset, b.byteLength);
  if (b && Object.prototype.toString.call(b).endsWith('ArrayBuffer]')) return new Uint8Array(b);
  throw new TypeError('a .uf2 is given as its bytes, a Uint8Array or an ArrayBuffer');
};

/** Every block of a UF2 file: where it goes, its bytes, and which of how many it is. */
function* uf2(bytes) {
  const view = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
  for (let o = 0; o + 512 <= bytes.length; o += 512) {
    if (view.getUint32(o, true) !== 0x0a324655 || view.getUint32(o + 4, true) !== 0x9e5d5157) continue;
    const flags = view.getUint32(o + 8, true);
    const size = view.getUint32(o + 16, true);
    if (size > 476) continue;
    yield {
      address: view.getUint32(o + 12, true),
      data: bytes.subarray(o + 32, o + 32 + size),
      count: view.getUint32(o + 24, true),
      main: !(flags & NOT_MAIN),
      family: flags & HAS_FAMILY ? view.getUint32(o + 28, true) : RP2040_FAMILY,
    };
  }
}

/** The memory a UF2 file writes, as blocks of bytes and where each goes; empty if it isn't one for the RP2040. */
export function uf2Blocks(bytes) {
  const out = [];
  // One file can hold programs for several chips (the Pico and the Pico 2): the boot ROM takes its own blocks.
  for (const { address, data, main, family } of uf2(asBytes(bytes)))
    if (main && family === RP2040_FAMILY) out.push({ address, data });
  return out;
}

const finite = (v, what) => {
  if (!Number.isFinite(v)) throw new TypeError(`${what} is a number, not ${v}`);
  return v;
};

export class RP2040 {
  /** A chip, powered off until reset() (loadUf2 resets it). */
  static async create(options = {}) {
    const [module, rom] = await Promise.all([
      compileCore(options.core),
      options.rom instanceof Uint8Array ? options.rom : bytesOf(options.rom ?? romUrl, 'the boot ROM'),
    ]);
    const instance = await WebAssembly.instantiate(module, {});
    return new RP2040(instance, { ...options, rom: new Uint8Array(rom) });
  }

  constructor(instance, { rom, jit = true } = {}) {
    this.instance = instance;
    /** The core's own exports, for what this class doesn't cover. */
    this.exports = instance.exports;
    this.onChange = null;
    this.typed = [];
    this.speed = 1;
    /** Devices on the pins (connect), the host's own drive and watch, and what the pins were last resolved to. */
    this.links = new Set();
    this.own = { mask: 0, levels: 0, watch: 0, stop: 0 };
    this.levels = 0;
    this.given = -1;
    this.ext = -1;
    this.settling = false;
    /** Host callbacks due at chip times (at). */
    this.timers = [];
    const x = this.exports;
    const romView = new Uint8Array(x.memory.buffer, x.rp_rom(), ROM_SIZE);
    if (rom) {
      if (rom.length !== ROM_SIZE) throw new Error(`the boot ROM is ${ROM_SIZE} bytes, not ${rom.length}`);
      romView.set(rom);
    } else if (!romView.some((b) => b)) {
      throw new Error('this core needs the boot ROM (options.rom): dist/bootrom-b2.bin');
    }
    this.jit = jit ? createJit(instance) : null;
  }

  // ------------------------------------------------------------ flash, reset, time

  /** The flash (2 MB), as a live view. After changing it while the chip runs, call flashChanged. */
  get flash() {
    const x = this.exports;
    return new Uint8Array(x.memory.buffer, x.rp_flash(), x.rp_flash_size());
  }
  flashChanged(offset = 0, length = this.flash.length) {
    this.exports.rp_flash_changed(offset, length);
  }

  /**
   * Erases the flash, writes a .uf2 into it and resets; returns the number of blocks it took. A .uf2 made to run
   * from RAM is started there, as the boot ROM does, and the flash stays as it is.
   */
  loadUf2(bytes) {
    bytes = asBytes(bytes);
    const all = [...uf2(bytes)];
    if (!all.length) throw new Error('not a .uf2 file');
    const mine = all.filter((b) => b.main && b.family === RP2040_FAMILY);
    if (!mine.length)
      throw new Error(
        all.some((b) => RP2350_FAMILIES.includes(b.family))
          ? 'this .uf2 is for the RP2350 (Pico 2), not the RP2040'
          : 'this .uf2 has nothing for the RP2040',
      );
    const count = all.reduce((most, b) => Math.max(most, b.count), 0);
    if (all.length < count) throw new Error(`this .uf2 is cut short: it has ${all.length} of ${count} blocks`);
    const flash = this.flash;
    const within = (b, from, size) => b.address >= from && b.address + b.data.length <= from + size;
    const inRam = mine.every((b) => within(b, SRAM, SRAM_SIZE));
    const lost = inRam ? null : mine.find((b) => !within(b, FLASH, flash.length));
    if (lost)
      throw new Error(`this .uf2 writes to 0x${lost.address.toString(16)}, which isn't in the ${flash.length >> 20} MB flash`);
    if (inRam) {
      this.reset();
      const x = this.exports;
      const ram = new Uint8Array(x.memory.buffer, x.rp_sram(), SRAM_SIZE);
      for (const { address, data } of mine) ram.set(data, address - SRAM);
      // As the boot ROM leaves it for itself over the restart: the lowest address, and a stack at the top.
      const pc = mine.reduce((low, b) => Math.min(low, b.address), Infinity) + 1;
      [BOOT_MAGIC, pc ^ -BOOT_MAGIC, SRAM + SRAM_SIZE, pc].forEach((v, i) => this.write(BOOT_VECTOR + 4 * i, v));
      return mine.length;
    }
    flash.fill(0xff);
    for (const { address, data } of mine) flash.set(data, address - FLASH);
    this.reset();
    return mine.length;
  }

  /** Power-on reset: memory cleared, the flash kept. */
  reset() {
    this.exports.rp_reset();
    this.typed.length = 0;
    this.timers.length = 0;
    this.given = this.ext = -1;
    this.rewire();
  }

  /** Chip time since power-on, µs. */
  get timeUs() {
    return this.exports.rp_now_us();
  }
  /** clk_sys cycles since power-on. */
  get cycles() {
    const x = this.exports;
    return x.rp_cycles_hi() * 2 ** 32 + (x.rp_cycles_lo() >>> 0);
  }
  /** clk_sys now, Hz: the boot ROM starts on the ring oscillator, the SDK moves it to 125 MHz. */
  get clockHz() {
    return this.exports.rp_clk_sys() >>> 0;
  }

  /**
   * How fast the cores get through their instructions, as a share of what the chip does: 1 is the chip. Below it the
   * clock, the timers and the peripherals keep their time and only the program does less, so a host that can't keep
   * up with the whole chip can still run it by the real clock.
   */
  get cpuSpeed() {
    return this.speed;
  }
  set cpuSpeed(speed) {
    this.speed = Math.min(1, Math.max(1 / 64, finite(speed, 'cpuSpeed')));
    this.exports.rp_slow(Math.round(256 / this.speed) - 256);
  }

  /** Runs the chip on by `us` of its time, handing each change it makes to onChange and the devices. */
  run(us) {
    const x = this.exports;
    const end = x.rp_now_us() + finite(us, 'the time to run, in µs,');
    for (;;) {
      this.fire();
      this.feed();
      const now = x.rp_now_us();
      if (now >= end) break;
      const next = Math.min(end, this.timers.length ? this.timers[0].t : Infinity);
      const hz = x.rp_clk_sys() || 12e6;
      x.rp_run(Math.max(1, Math.min(0x7fffffff, Math.ceil(((next - now) * hz) / 1e6))));
      this.jit?.pump();
      this.drain();
      // With clk_sys stopped the chip's time stands still: nothing more happens till the host acts.
      if (x.rp_now_us() === now && !this.timers.some((t) => t.t <= now)) break;
    }
  }

  /** Runs the chip `cycles` clk_sys cycles on. */
  runCycles(cycles) {
    const x = this.exports;
    const end = this.cycles + finite(cycles, 'the number of cycles');
    for (;;) {
      this.fire();
      this.feed();
      const now = this.cycles;
      if (now >= end) break;
      let n = end - now;
      if (this.timers.length) {
        const hz = x.rp_clk_sys() || 12e6;
        n = Math.min(n, Math.max(1, Math.ceil(((this.timers[0].t - x.rp_now_us()) * hz) / 1e6)));
      }
      x.rp_run(Math.min(n, 0x7fffffff));
      this.jit?.pump();
      this.drain();
    }
  }

  /** Calls `fn` when the chip's time reaches `timeUs`, during run or runCycles. */
  at(timeUs, fn) {
    finite(timeUs, 'the time, in µs,');
    const t = this.timers;
    let i = t.length;
    while (i && t[i - 1].t > timeUs) i--;
    t.splice(i, 0, { t: timeUs, fn });
  }

  // ------------------------------------------------------------ pins

  /** What the chip does with its pins (bit n is GPIO n): drives `out` where `oe`, reads `in`, and its pulls. */
  get pins() {
    const x = this.exports;
    return {
      out: x.rp_pin_out() >>> 0,
      oe: x.rp_pin_oe() >>> 0,
      in: x.rp_pin_in() >>> 0,
      pullUp: x.rp_pull_up() >>> 0,
      pullDown: x.rp_pull_down() >>> 0,
    };
  }

  /** The host drives the pins in `mask` to `levels`, as a push-pull output would; drive(0, 0) lets them go. */
  drive(mask, levels) {
    this.own.mask = mask >>> 0;
    this.own.levels = levels >>> 0;
    this.rewire();
  }

  /**
   * Hands changes on the pins in `mask` to onChange. A change on a `stop` pin also ends the chip's stretch at that
   * moment, so onChange can drive an answer before the chip reads the pin again.
   */
  watch(mask, stop = 0) {
    this.own.watch = mask >>> 0;
    this.own.stop = stop >>> 0;
    this.rewire();
  }

  /** Levels on the pins as resolved from the chip, the host and the devices: bit n for GPIO n. */
  get wires() {
    return this.levels;
  }

  /**
   * Puts a device on the pins: it hears every change of level on `pins` and can drive `drives` (low and high, or
   * only low for open drain), with pull-ups on `pullUp`. A level change on a `stop` pin halts the chip there till
   * the device has answered. See src/devices.mjs for I2C, SPI and UART devices built on this.
   */
  connect({ pins = 0, drives = 0, pullUp = 0, stop = 0, onLevels = null }) {
    const chip = this;
    const link = {
      pins: pins >>> 0,
      drives: drives >>> 0,
      pullUp: pullUp >>> 0,
      stop: stop >>> 0,
      oe: 0,
      out: 0,
      onLevels,
      /** Drives `gpio` to 0 or 1, or lets it go (null). */
      set(gpio, level) {
        const bit = 1 << gpio;
        if (!(this.drives & bit)) throw new Error(`GPIO ${gpio} isn't one this device drives`);
        const oe = level === null ? this.oe & ~bit : this.oe | bit;
        const out = level ? this.out | bit : this.out & ~bit;
        if (oe === this.oe && out === this.out) return;
        this.oe = oe;
        this.out = out;
        // Inside a device's onLevels, the settling going on takes this in.
        if (chip.settling) return;
        chip.settle(chip.exports.rp_now_us());
        chip.apply();
      },
      disconnect() {
        chip.links.delete(link);
        chip.rewire();
      },
    };
    this.links.add(link);
    this.rewire();
    return link;
  }

  /**
   * Tap `i` (0-3) reads a bus off the pins and hands each word to onChange as a change of kind 'word': 'serial'
   * (SPI style: a bit each rising clock, 8 to a word, restarting while `select` is high) or 'i2s'.
   */
  tap(i, { mode = 'serial', clock = 0, data = 0, select = 31 } = {}) {
    this.exports.rp_tap(i, TAP_MODES[mode] ?? 0, clock, data, select);
  }

  /** ADC input `channel` (0-3: GP26-29, 4: the temperature sensor) at `volts`. */
  adc(channel, volts) {
    if (![0, 1, 2, 3, 4].includes(channel)) throw new RangeError(`the ADC's channels are 0 to 4, not ${channel}`);
    finite(volts, 'the voltage');
    this.exports.rp_adc_input(channel, volts, volts, 0);
  }

  /** The BOOTSEL button. */
  bootsel(pressed) {
    this.exports.rp_bootsel(pressed ? 1 : 0);
  }

  // ------------------------------------------------------------ USB serial, UART

  /** Plugs the USB cable into a computer that opens the device's serial port (USB CDC). */
  usb(plugged = true) {
    this.exports.rp_usb_plug(plugged ? 1 : 0);
  }
  /** Whether the computer has the serial port open. */
  get serialOpen() {
    return !!this.exports.rp_serial_open();
  }
  /** Types into the serial port: sent as the device takes it, while the chip runs. */
  serialWrite(data) {
    const bytes = typeof data === 'string' ? new TextEncoder().encode(data) : data;
    for (const b of bytes) this.typed.push(b);
  }
  /** What the device has sent on its serial port since the last read. */
  serialRead() {
    const x = this.exports;
    const n = x.rp_serial_out_n();
    if (!n) return new Uint8Array(0);
    const bytes = new Uint8Array(x.memory.buffer, x.rp_serial_out(), n).slice();
    x.rp_serial_out_clear();
    return bytes;
  }
  /** What UART `i` has transmitted since the last read (its TX pin has it too, bit by bit). */
  uartRead(i) {
    const x = this.exports;
    const bytes = new Uint8Array(x.memory.buffer, x.rp_uart_tx(i), x.rp_uart_tx_len(i)).slice();
    x.rp_uart_tx_clear(i);
    return bytes;
  }

  // ------------------------------------------------------------ debugging

  /** What core `core` is doing: 'running', 'waiting' (WFI or WFE), 'halted' (a debugger, or BKPT) or 'locked up'. */
  status(core = 0) {
    const s = this.exports.rp_core_state(core);
    const state = CORE_STATES[s & 0xff];
    return state === 'halted' && ((s >> 8) & 0xffff) === 3 ? 'locked up' : state;
  }
  /** The last fault since reset, which on the chip is a HardFault: which core, at what instruction, and why; or null. */
  get fault() {
    const f = (k) => this.exports.rp_fault(k) >>> 0;
    const count = f(0);
    return count ? { count, core: f(1), pc: f(2), address: f(3), why: FAULTS[f(4)] ?? '' } : null;
  }
  /** Core `core`'s register `n`, numbered as GDB does: r0-r12, 13 sp, 14 lr, 15 pc, 16 xPSR, 17 MSP, 18 PSP, 19 PRIMASK, 20 CONTROL. */
  reg(core, n) {
    return this.exports.rp_dbg_get(core, n) >>> 0;
  }
  setReg(core, n, value) {
    this.exports.rp_dbg_set(core, n, value >>> 0);
  }
  /** Halts core `core` (or lets it go), as a debugger does. */
  halt(core, on = true) {
    this.exports.rp_dbg_halt(core, on ? 1 : 0);
  }
  /** Runs one instruction on a halted core. */
  step(core) {
    this.exports.rp_dbg_step(core);
  }
  /** A read through the bus, as core `core` makes it (-1: as the debugger); size 1, 2 or 4. Reads can have effects. */
  read(address, size = 4, core = -1) {
    return this.exports.rp_dbg_read(core, address >>> 0, size) >>> 0;
  }
  write(address, value, size = 4, core = -1) {
    this.exports.rp_dbg_write(core, address >>> 0, value >>> 0, size);
  }

  // ------------------------------------------------------------ inside

  feed() {
    const x = this.exports;
    if (!this.typed.length || !x.rp_serial_open()) return;
    let n = 0;
    while (n < this.typed.length && x.rp_serial_put(this.typed[n])) n++;
    this.typed.splice(0, n);
  }

  fire() {
    const now = this.exports.rp_now_us();
    while (this.timers.length && this.timers[0].t <= now) this.timers.shift().fn();
  }

  /** Works out which pins the host gives levels for and which it sees, after a change in who's on them. */
  rewire() {
    const x = this.exports;
    let ext = this.own.mask;
    let seen = this.own.watch;
    let stop = this.own.stop;
    for (const l of this.links) {
      ext |= l.drives | l.pullUp;
      seen |= l.pins;
      stop |= l.stop;
    }
    x.rp_pins_seen((seen | ext) >>> 0, stop >>> 0);
    if (ext !== this.ext) {
      this.ext = ext;
      this.given = -1;
    }
    this.settle(x.rp_now_us());
    this.apply();
  }

  /**
   * The level on each pin from everything driving it: a low wins (open drain, and a fault between push-pull
   * outputs is left to the program); undriven, a pull-up or pull-down; with neither, it keeps its level.
   */
  resolve(out, oe, pu, pd) {
    let low = oe & ~out;
    let high = oe & out;
    let up = pu & ~pd;
    const own = this.own;
    low |= own.mask & ~own.levels;
    high |= own.mask & own.levels;
    for (const l of this.links) {
      low |= l.oe & ~l.out;
      high |= l.oe & l.out;
      up |= l.pullUp;
    }
    const free = ~(low | high);
    const down = pd & ~pu & ~up;
    return ((high & ~low) | (free & up) | (free & ~up & ~down & this.levels)) >>> 0;
  }

  /** Resolves the pins and tells each device of a change on its pins, till nothing more changes. */
  settle(timeUs, state = null) {
    const x = this.exports;
    const [out, oe, pu, pd] = state ?? [x.rp_pin_out(), x.rp_pin_oe(), x.rp_pull_up(), x.rp_pull_down()];
    this.settling = true;
    try {
      for (let i = 0; i < 16; i++) {
        const levels = this.resolve(out, oe, pu, pd);
        const changed = levels ^ this.levels;
        this.levels = levels;
        if (!changed) return;
        for (const l of this.links) if (l.onLevels && changed & l.pins) l.onLevels(levels, changed & l.pins, timeUs);
      }
    } finally {
      this.settling = false;
    }
  }

  /** Gives the chip the levels on the pins the host has a say in. */
  apply() {
    const x = this.exports;
    const v = this.levels & this.ext;
    if (v === this.given) return;
    if (this.given === -1) x.rp_pins_ext(this.ext >>> 0);
    this.given = v;
    x.rp_set_inputs(v >>> 0);
  }

  drain() {
    const x = this.exports;
    const n = x.rp_rec_n();
    if (n) {
      const on = this.onChange;
      const w = new Uint32Array(x.memory.buffer, x.rp_recs(), n * 8).slice();
      // (A full buffer ends rp_run early; run() then goes on.)
      x.rp_rec_clear();
      let pu = x.rp_pull_up() >>> 0;
      let pd = x.rp_pull_down() >>> 0;
      for (let i = 0; i < n; i++) {
        const r = i * 8;
        const timeUs = x.rp_us_at(w[r], w[r + 1]);
        const kind = w[r + 5];
        const a = w[r + 6];
        const b = w[r + 7];
        if (kind === 1) on?.({ kind: 'word', timeUs, tap: a & 0xff, bits: (a >> 8) & 0xff, value: b & 0xff });
        else if (kind === 3)
          on?.({ kind: 'word', timeUs, tap: a & 0xff, channel: (a >> 8) & 0xff, bits: a >>> 16, value: b });
        else {
          if (kind === 2) [pu, pd] = [a, b];
          this.settle(timeUs, [w[r + 3], w[r + 4], pu, pd]);
          on?.({
            kind: kind === 2 ? 'pulls' : 'pins',
            timeUs,
            changed: w[r + 2],
            out: w[r + 3],
            oe: w[r + 4],
            ...(kind === 2 ? { pullUp: a, pullDown: b } : {}),
          });
        }
      }
    }
    this.settle(x.rp_now_us());
    this.apply();
  }
}
