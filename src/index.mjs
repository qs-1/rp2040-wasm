// An RP2040 (the Raspberry Pi Pico's chip) in WebAssembly: both cores, the peripherals, the flash, and a USB host
// that opens the serial port of a CDC device. Types and documentation are in index.d.mts.
import { createJit } from './jit.mjs';

/** Where the core is, beside this file. */
export const wasmUrl = new URL('../dist/rp2040.wasm', import.meta.url);

const FLASH = 0x10000000;
const ROM_SIZE = 16384;
const TAP_MODES = { off: 0, serial: 1, i2s: 2 };

/** The core, compiled, from bytes, a URL or a fetch response; by default dist/rp2040.wasm. */
export async function compileCore(source = wasmUrl) {
  if (source instanceof WebAssembly.Module) return source;
  if (source instanceof URL || typeof source === 'string') {
    const url = new URL(source, import.meta.url);
    if (url.protocol === 'file:') {
      const { readFile } = await import('node:fs/promises');
      source = await readFile(url);
    } else source = await fetch(url);
  }
  if (typeof Response !== 'undefined' && source instanceof Response) {
    if (!source.ok) throw new Error(`couldn't fetch the core: ${source.status}`);
    source = await source.arrayBuffer();
  }
  return WebAssembly.compile(source);
}

/** The flash a UF2 file writes, as blocks of bytes and where each goes; empty if it isn't one for the RP2040. */
export function uf2Blocks(bytes) {
  const view = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
  const out = [];
  for (let o = 0; o + 512 <= bytes.length; o += 512) {
    if (view.getUint32(o, true) !== 0x0a324655 || view.getUint32(o + 4, true) !== 0x9e5d5157) continue;
    const size = view.getUint32(o + 16, true);
    if (size > 476) continue;
    out.push({ address: view.getUint32(o + 12, true), data: bytes.subarray(o + 32, o + 32 + size) });
  }
  return out;
}

export class RP2040 {
  /** A chip, powered off until reset() (loadUf2 resets it). */
  static async create(options = {}) {
    const module = await compileCore(options.core);
    const instance = await WebAssembly.instantiate(module, {});
    return new RP2040(instance, options);
  }

  constructor(instance, { rom, jit = true } = {}) {
    this.instance = instance;
    /** The core's own exports, for what this class doesn't cover. */
    this.exports = instance.exports;
    this.onChange = null;
    this.typed = [];
    const x = this.exports;
    const romView = new Uint8Array(x.memory.buffer, x.rp_rom(), ROM_SIZE);
    if (rom) {
      if (rom.length !== ROM_SIZE) throw new Error(`the boot ROM is ${ROM_SIZE} bytes, not ${rom.length}`);
      romView.set(rom);
    } else if (!romView.some((b) => b)) {
      throw new Error('this core needs the boot ROM (options.rom): see scripts/fetch-bootrom.mjs');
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

  /** Erases the flash, writes a .uf2 into it and resets; returns the number of blocks it took. */
  loadUf2(bytes) {
    const flash = this.flash;
    flash.fill(0xff);
    let n = 0;
    for (const { address, data } of uf2Blocks(bytes)) {
      if (address < FLASH || address + data.length > FLASH + flash.length) continue;
      flash.set(data, address - FLASH);
      n++;
    }
    if (!n) throw new Error('no blocks for the RP2040 flash in this file');
    this.reset();
    return n;
  }

  /** Power-on reset: memory cleared, the flash kept. */
  reset() {
    this.exports.rp_reset();
    this.typed.length = 0;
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

  /** Runs the chip on by `us` of its time, handing each change it makes to onChange. */
  run(us) {
    const x = this.exports;
    const end = x.rp_now_us() + us;
    for (let now = x.rp_now_us(); now < end; now = x.rp_now_us()) {
      this.feed();
      const hz = x.rp_clk_sys() || 12e6;
      x.rp_run(Math.max(1, Math.min(0x7fffffff, Math.ceil(((end - now) * hz) / 1e6))));
      this.jit?.pump();
      this.drain();
    }
    this.feed();
  }

  /** Runs the chip `cycles` clk_sys cycles on. */
  runCycles(cycles) {
    const x = this.exports;
    let left = cycles;
    while (left > 0) {
      this.feed();
      const before = this.cycles;
      x.rp_run(Math.min(left, 0x7fffffff));
      this.jit?.pump();
      this.drain();
      left -= this.cycles - before;
    }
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

  /** Something outside drives the pins in `mask` to `levels`; the others are left to the chip and its pulls. */
  drive(mask, levels) {
    const x = this.exports;
    x.rp_pins_ext(mask >>> 0);
    x.rp_set_inputs((levels & mask) >>> 0);
  }

  /**
   * Notes changes on the pins in `mask`, handed to onChange as run() goes. Changes on `stop` pins also end the
   * chip's stretch at that moment, so onChange can answer (drive) before the chip reads the pin again.
   */
  watch(mask, stop = 0) {
    this.exports.rp_pins_seen(mask >>> 0, stop >>> 0);
  }

  /**
   * Tap `i` (0-3) reads a bus off the pins and hands each word to onChange as a change of kind 'word': 'serial'
   * (SPI style: a bit each rising clock, 8 to a word, restarting while `select` is high) or 'i2s'.
   */
  tap(i, { mode = 'serial', clock = 0, data = 0, select = 31 } = {}) {
    this.exports.rp_tap(i, TAP_MODES[mode] ?? 0, clock, data, select);
  }

  /** ADC input `channel` (0-3: GP26-29) at `volts`. */
  adc(channel, volts) {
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

  drain() {
    const x = this.exports;
    const n = x.rp_rec_n();
    if (!n) return;
    const on = this.onChange;
    if (on) {
      const w = new Uint32Array(x.memory.buffer, x.rp_recs(), n * 8).slice();
      for (let i = 0; i < n; i++) {
        const r = i * 8;
        const timeUs = x.rp_us_at(w[r], w[r + 1]);
        const kind = w[r + 5];
        const a = w[r + 6];
        const b = w[r + 7];
        if (kind === 1) on({ kind: 'word', timeUs, tap: a & 0xff, bits: (a >> 8) & 0xff, value: b & 0xff });
        else if (kind === 3) on({ kind: 'word', timeUs, tap: a & 0xff, channel: (a >> 8) & 0xff, bits: a >>> 16, value: b });
        else
          on({
            kind: kind === 2 ? 'pulls' : 'pins',
            timeUs,
            changed: w[r + 2],
            out: w[r + 3],
            oe: w[r + 4],
            ...(kind === 2 ? { pullUp: a, pullDown: b } : {}),
          });
      }
    }
    // (A full buffer ends rp_run early; run() then goes on.)
    x.rp_rec_clear();
  }
}
