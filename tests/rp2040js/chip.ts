// The core (dist/rp2040.wasm) behind the small surface rp2040js's tests use.
import { readFileSync } from 'node:fs';
import { createJit } from '../../src/jit.mjs';

const ROOT = new URL('../../', import.meta.url);
export const ROM_FILE = new URL('dist/bootrom-b2.bin', ROOT);
export const USE_JIT = process.env.PICO_JIT === '1';

const wasmModule = new WebAssembly.Module(readFileSync(new URL('dist/rp2040.wasm', ROOT)));
const rom = readFileSync(ROM_FILE);

export const jitStats = { compiled: 0, interpreted: 0 };

// GDB register numbers, as rp_dbg_get / rp_dbg_set take them
export const REG = { sp: 13, lr: 14, pc: 15, xPSR: 16, MSP: 17, PSP: 18, PRIMASK: 19, CONTROL: 20 } as const;

const FLASH = 0x10000000;

export class Chip {
  readonly x: any;
  readonly inst: WebAssembly.Instance;
  private jit: any;

  constructor() {
    this.inst = new WebAssembly.Instance(wasmModule, {});
    this.x = this.inst.exports;
    new Uint8Array(this.x.memory.buffer, this.x.rp_rom(), rom.length).set(rom);
    this.x.rp_reset();
    if (USE_JIT) this.jit = createJit(this.inst);
  }

  get flashSize(): number {
    return this.x.rp_flash_size();
  }
  private flashBytes(): Uint8Array {
    return new Uint8Array(this.x.memory.buffer, this.x.rp_flash(), this.flashSize);
  }

  /** A debugger's write: into flash as a loader puts it there, elsewhere through the bus as core `core`. */
  write(addr: number, value: number, size: 1 | 2 | 4 = 4, core = 0) {
    addr >>>= 0;
    const off = addr - FLASH;
    if (off >= 0 && off < this.flashSize) {
      const f = this.flashBytes();
      for (let i = 0; i < size && off + i < f.length; i++) f[off + i] = (value >>> (8 * i)) & 0xff;
      this.x.rp_flash_changed(off, size);
      return;
    }
    this.x.rp_dbg_write(core, addr, value >>> 0, size);
  }
  read(addr: number, size: 1 | 2 | 4 = 4, core = 0): number {
    return this.x.rp_dbg_read(core, addr >>> 0, size) >>> 0;
  }

  reg(k: number, core = 0): number {
    return this.x.rp_dbg_get(core, k) >>> 0;
  }
  setReg(k: number, v: number, core = 0) {
    this.x.rp_dbg_set(core, k, v >>> 0);
  }
  halt(core: number, on = true) {
    this.x.rp_dbg_halt(core, on ? 1 : 0);
  }
  /** Both cores halted: the peripherals run on their own. */
  haltCores() {
    this.halt(0);
    this.halt(1);
  }
  /** Runs the chip for `cycles` of clk_sys. */
  run(cycles: number) {
    while (cycles > 0) {
      const n = Math.min(cycles, 0x40000000);
      this.x.rp_run(n);
      cycles -= n;
    }
  }
  get clkSys(): number {
    return this.x.rp_clk_sys() >>> 0;
  }
  get cycles(): number {
    return this.x.rp_cycles_hi() * 2 ** 32 + (this.x.rp_cycles_lo() >>> 0);
  }

  /** One instruction on core 0; with PICO_JIT=1 the instruction is compiled as a one-instruction block first. */
  step(core = 0) {
    if (this.jit && core === 0) {
      const pc = this.reg(REG.pc);
      const { list, end } = this.jit.scan(pc);
      if (list.length) {
        const blockEnd = list.length > 1 ? list[1].pc : end;
        const body = this.jit.genBlock(pc, [list[0]], blockEnd);
        const mod = new WebAssembly.Module(this.jit.buildModule([body]));
        const fi = new WebAssembly.Instance(mod, this.jit.imports);
        const tbl = this.x.__indirect_function_table;
        const idx = tbl.grow(1);
        tbl.set(idx, fi.exports.f0);
        this.x.rp_jit_install(pc, idx, blockEnd);
        jitStats.compiled++;
      } else jitStats.interpreted++;
    }
    this.x.rp_dbg_step(core);
  }
}
