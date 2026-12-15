// rp2040js's ICortexTestDriver on this core: rp2040js's own tests run unchanged against it.
import type { ICortexRegisters, ICortexTestDriver } from './rp2040js/test-utils/test-driver.js';
import { Chip, REG } from './chip.js';

const N = 1 << 31,
  Z = 1 << 30,
  C = 1 << 29,
  V = 1 << 28;

export interface DriverOptions {
  /** Peripheral specs: both cores halted, and `tick` cycles of clk_sys pass after each access, as they would between
   * a CPU's (or a debugger's) accesses. */
  tick?: number;
}

export class BredbordTestDriver implements ICortexTestDriver {
  readonly chip = new Chip();
  constructor(readonly opts: DriverOptions = {}) {
    // rp2040js starts with xPSR = 0x01000000; the architecture leaves the flags UNKNOWN at reset.
    this.chip.setReg(REG.xPSR, 0);
    if (opts.tick !== undefined) this.chip.haltCores();
  }
  private after() {
    if (this.opts.tick) this.chip.run(this.opts.tick);
  }
  /** A debugger's access: unaligned ones go byte by byte. */
  private wr(a: number, v: number, size: 1 | 2 | 4) {
    if (a % size) for (let i = 0; i < size; i++) this.chip.write(a + i, (v >>> (8 * i)) & 0xff, 1);
    else this.chip.write(a, v, size);
    this.after();
  }
  private rd(a: number, size: 1 | 2 | 4) {
    let v = 0;
    if (!(a % size)) v = this.chip.read(a, size);
    else for (let i = 0; i < size; i++) v |= this.chip.read(a + i, 1) << (8 * i);
    this.after();
    return v >>> 0;
  }
  async init() {}
  async tearDown() {}
  async setPC(pc: number) {
    this.chip.setReg(REG.pc, pc);
  }
  async writeUint8(a: number, v: number) {
    this.wr(a, v & 0xff, 1);
  }
  async writeUint16(a: number, v: number) {
    this.wr(a, v & 0xffff, 2);
  }
  async writeUint32(a: number, v: number) {
    this.wr(a, v, 4);
  }
  async setRegisters(regs: Partial<ICortexRegisters>) {
    const c = this.chip;
    for (const [k, v] of Object.entries(regs)) {
      if (/^r\d+$/.test(k)) c.setReg(Number(k.slice(1)), v as number);
      else if (k in REG) c.setReg(REG[k as keyof typeof REG], v as number);
      else if (k === 'N' || k === 'Z' || k === 'C' || k === 'V') {
        const bit = { N, Z, C, V }[k];
        const x = c.reg(REG.xPSR);
        c.setReg(REG.xPSR, v ? x | bit : x & ~bit);
      }
    }
  }
  async singleStep() {
    this.chip.step();
  }
  async readRegisters(): Promise<ICortexRegisters> {
    const c = this.chip;
    const r = (i: number) => c.reg(i);
    const xPSR = r(REG.xPSR);
    return {
      r0: r(0), r1: r(1), r2: r(2), r3: r(3), r4: r(4), r5: r(5), r6: r(6), r7: r(7),
      r8: r(8), r9: r(9), r10: r(10), r11: r(11), r12: r(12),
      sp: r(13), lr: r(14), pc: r(15),
      xPSR,
      MSP: r(REG.MSP), PSP: r(REG.PSP), PRIMASK: r(REG.PRIMASK), CONTROL: r(REG.CONTROL),
      N: !!(xPSR & N), Z: !!(xPSR & Z), C: !!(xPSR & C), V: !!(xPSR & V),
    };
  }
  async readUint8(a: number) {
    return this.rd(a, 1);
  }
  async readUint16(a: number) {
    return this.rd(a, 2);
  }
  async readUint32(a: number) {
    return this.rd(a, 4);
  }
  async readInt32(a: number) {
    return this.rd(a, 4) | 0;
  }
}

export async function createTestDriver(opts?: DriverOptions): Promise<ICortexTestDriver> {
  return new BredbordTestDriver(opts);
}
