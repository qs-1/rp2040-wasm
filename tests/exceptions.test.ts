// Faults, exceptions and sleep against the ARMv6-M manual (DDI 0419E, chapter B1) and the datasheet, in small programs
// run by the interpreter and then with every block of them compiled.
import { readFileSync } from 'node:fs';
import { describe, expect, it } from 'vitest';
import { createJit } from '../src/jit.mjs';

const core = new WebAssembly.Module(readFileSync('dist/rp2040.wasm'));
const rom = readFileSync('dist/bootrom-b2.bin');

const VECTORS = 0x20000000;
const HANDLER = 0x20001000; // of exception n: 0x40 bytes each
const CODE = 0x20003000;
const DATA = 0x20008000;
const STACK = 0x20010000;
const [HARDFAULT, SVCALL, PENDSV] = [3, 11, 14];
const [ICSR, VTOR, AIRCR_SCR, SHPR3, ISER, ISPR, IPR0] = [
  0xe000ed04, 0xe000ed08, 0xe000ed10, 0xe000ed20, 0xe000e100, 0xe000e200, 0xe000e400,
];

// instructions
const NOP = 0xbf00;
const BKPT = 0xbe00;
const WFI = 0xbf30;
const WFE = 0xbf20;
const SEV = 0xbf40;
const CPSID = 0xb672;
const BX_LR = 0x4770;
const SVC = 0xdf00;
const DSB = [0xf3bf, 0x8f4f];
const ISB = [0xf3bf, 0x8f6f];
const MOVS = (d: number, v: number) => 0x2000 | (d << 8) | v;
const ADDS = (d: number, v: number) => 0x3000 | (d << 8) | v;
const LDR = (t: number, n: number, off = 0) => 0x6800 | ((off >> 2) << 6) | (n << 3) | t;
const STR = (t: number, n: number, off = 0) => 0x6000 | ((off >> 2) << 6) | (n << 3) | t;
const STRH = (t: number, n: number, off = 0) => 0x8000 | ((off >> 1) << 6) | (n << 3) | t;
const BX = (m: number) => 0x4700 | (m << 3);
const BLX = (m: number) => 0x4780 | (m << 3);
const STM = (n: number, list: number) => 0xc000 | (n << 8) | list;
const LDM = (n: number, list: number) => 0xc800 | (n << 8) | list;
const MRS = (d: number, sys: number) => [0xf3ef, 0x8000 | (d << 8) | sys];
const MSR = (sys: number, n: number) => [0xf380 | n, 0x8800 | sys];
const [IPSR, MSP, PSP, PRIMASK, CONTROL] = [5, 8, 9, 16, 20];

type Code = (number | number[])[];

describe.each([
  ['interpreted', false],
  ['compiled', true],
])('%s', (_, compiled) => {
  /**
   * Core 0 with these handlers (by exception number), their vectors in RAM, about to run `code` with these registers.
   * Each handler not given stops the core (BKPT with the exception's number).
   */
  function machine(code: Code, regs: Record<number, number> = {}, handlers: Record<number, Code> = {}) {
    const instance = new WebAssembly.Instance(core, {});
    const x = instance.exports as any;
    new Uint8Array(x.memory.buffer, x.rp_rom(), rom.length).set(rom);
    x.rp_reset();
    x.rp_dbg_halt(0, 1);
    x.rp_dbg_halt(1, 1);
    const wr = (a: number, v: number, size = 4) => x.rp_dbg_write(0, a, v >>> 0, size);
    const rd = (a: number) => x.rp_dbg_read(0, a, 4) >>> 0;
    const starts = new Set<number>();
    const put = (at: number, c: Code) => {
      starts.add(at);
      c.flat().forEach((h, i) => wr(at + 2 * i, h, 2));
      // after each instruction that ends a compiled block, or isn't in one, another starts
      let a = at;
      for (const i of c) {
        a += 2 * [i].flat().length;
        starts.add(a);
      }
    };
    wr(0x4000f000, 0x01ffffff); // RESETS: everything out
    for (let n = 1; n < 48; n++) {
      wr(VECTORS + 4 * n, (HANDLER + 0x40 * n) | 1);
      put(HANDLER + 0x40 * n, handlers[n] ?? [BKPT | n]);
    }
    put(CODE, [...code, BKPT]);
    wr(VTOR, VECTORS);
    x.rp_dbg_set(0, 17, STACK);
    x.rp_dbg_set(0, 15, CODE);
    x.rp_dbg_set(0, 19, 0);
    for (const [r, v] of Object.entries(regs)) x.rp_dbg_set(0, Number(r), v);
    const jit = compiled ? (createJit(instance) as any) : null;
    const compile = () => {
      for (const pc of starts) {
        const { list, end } = jit.scan(pc);
        if (!list.length) continue;
        const f = new WebAssembly.Instance(new WebAssembly.Module(jit.buildModule([jit.genBlock(pc, list, end)])), jit.imports);
        const i = x.__indirect_function_table.grow(1);
        x.__indirect_function_table.set(i, f.exports.f0);
        x.rp_jit_install(pc, i, end);
      }
    };
    const m = {
      rd,
      wr,
      reg: (n: number) => x.rp_dbg_get(0, n) >>> 0,
      /** What it stopped for: the number of the BKPT, 'locked up', 'asleep' or 'running'. */
      run(cycles = 1000): number | string {
        if (jit) compile();
        x.rp_dbg_halt(0, 0);
        x.rp_run(cycles);
        return m.state();
      },
      more(cycles = 1000) {
        x.rp_run(cycles);
        return m.state();
      },
      state() {
        const s = x.rp_core_state(0) & 0xffffff;
        const why = s >> 8;
        return [`running`, 'asleep', 'asleep', why === 3 ? 'locked up' : why & 0xff][s & 0xff];
      },
      /** The frame the last exception stacked. */
      frame() {
        const sp = m.reg(17);
        const [r0, r1, r2, r3, r12, lr, pc, xpsr] = Array.from({ length: 8 }, (_, i) => rd(sp + 4 * i));
        return { r0, r1, r2, r3, r12, lr, pc, xpsr };
      },
      x,
    };
    return m;
  }

  describe('faults', () => {
    const cases: [string, Code, Record<number, number>, number][] = [
      ['a load from where there is nothing', [MOVS(0, 7), LDR(0, 1)], { 1: 0x30000000 }, 2],
      ['a store past the end of RAM', [MOVS(0, 7), STR(0, 1)], { 1: 0x20042000 }, 2],
      ['a store to a peripheral that is not there', [MOVS(0, 7), STR(0, 1)], { 1: 0x40080000 }, 2],
      ['an unaligned word', [MOVS(0, 7), LDR(0, 1)], { 1: DATA + 2 }, 2],
      ['an unaligned halfword', [MOVS(0, 7), STRH(0, 1)], { 1: DATA + 1 }, 2],
      ['a load through a null pointer, past the boot ROM', [MOVS(0, 7), LDR(0, 1)], { 1: 0x5000 }, 2],
      ['an undefined instruction', [MOVS(0, 7), 0xde00], {}, 2],
      ['a jump to where there is nothing', [MOVS(0, 7), BX(1)], { 1: 0x30000001 }, 0x30000000 - CODE],
    ];
    it.each(cases)('%s', (_, code, regs, at) => {
      const m = machine(code, { 0: 1, 2: 2, 3: 3, 12: 12, 14: 0x1234, ...regs });
      expect(m.run()).toBe(HARDFAULT);
      expect(m.frame()).toMatchObject({ r0: 7, r1: regs[1] ?? 0, r2: 2, r3: 3, r12: 12, lr: 0x1234, pc: (CODE + at) >>> 0 });
      expect(m.reg(14)).toBe(0xfffffff9);
    });

    it('the instruction changes no registers, and can be done again once the handler has put things right', () => {
      // The handler points r1 (in the frame) at RAM.
      const m = machine([LDM(1, 0b1100), ADDS(0, 1)], { 0: 0, 1: 0x20041ffc + 4, 2: 2, 3: 3, 6: DATA }, { [HARDFAULT]: [0x9601, ADDS(7, 1), BX_LR] });
      m.wr(DATA, 0x22);
      m.wr(DATA + 4, 0x33);
      expect(m.run()).toBe(0);
      expect([0, 1, 2, 3, 7].map(m.reg)).toEqual([1, DATA + 8, 0x22, 0x33, 1]);
    });

    it('a store of several stops where the RAM does', () => {
      const m = machine([STM(1, 0b1101)], { 0: 10, 1: 0x20041ff8, 2: 12, 3: 13 });
      expect(m.run()).toBe(HARDFAULT);
      expect([m.rd(0x20041ff8), m.rd(0x20041ffc), m.frame().r1]).toEqual([10, 12, 0x20041ff8]);
    });

    it.each([
      ['BX', BX(1)],
      ['BLX', BLX(1)],
      ['POP {pc}', 0xbd00],
    ])('%s to an even address, which is not Thumb code', (_, jump) => {
      const m = machine([jump], { 1: DATA, 13: STACK - 8 });
      m.wr(STACK - 8, DATA);
      expect(m.run()).toBe(HARDFAULT);
      expect(m.frame().pc).toBe(DATA);
      expect((m.frame().xpsr >>> 24) & 1).toBe(0);
    });

    it('an even address in the vector table', () => {
      const m = machine([SVC]);
      m.wr(VECTORS + 4 * SVCALL, DATA);
      expect(m.run()).toBe(HARDFAULT);
      expect(m.frame().pc).toBe(DATA);
      expect(m.frame().xpsr & 0x3f).toBe(SVCALL);
    });

    it('SVC where it cannot be taken, with interrupts off', () => {
      const m = machine([CPSID, SVC, NOP]);
      expect(m.run()).toBe(HARDFAULT);
      expect(m.frame().pc).toBe(CODE + 4);
    });

    it('a fault in the HardFault handler locks the core up; so does one with no stack to put its frame on', () => {
      expect(machine([0xde00], {}, { [HARDFAULT]: [0xde00] }).run()).toBe('locked up');
      const m = machine([0xde00], { 17: 0x20000010 }); // the frame runs off the front of RAM
      expect(m.run()).toBe('locked up');
    });

    it('an exception with nowhere to stack its frame is a HardFault instead', () => {
      // on the process stack, which is nowhere
      const m = machine([MSR(CONTROL, 0), ISB, SVC], { 0: 2, 18: 0x30000000 });
      expect(m.run()).toBe(HARDFAULT);
      expect(m.reg(14)).toBe(0xfffffffd);
    });

    it('says what it was (rp_fault)', () => {
      const m = machine([MOVS(0, 7), STR(0, 1)], { 1: 0x30000004 });
      m.run();
      expect(Array.from({ length: 5 }, (_, k) => m.x.rp_fault(k) >>> 0)).toEqual([1, 0, CODE + 2, 0x30000004, 2]);
    });
  });

  describe('exceptions', () => {
    it('one set pending by a store comes right after it', () => {
      const m = machine([STR(0, 1), ADDS(2, 1), ADDS(2, 1), ADDS(2, 1)], { 0: 1 << 28, 1: ICSR, 2: 0 });
      expect(m.run()).toBe(PENDSV);
      expect(m.frame()).toMatchObject({ r2: 0, pc: CODE + 2 });
    });

    it('an interrupt whose line rises while its own handler runs comes again', () => {
      // TIMER_IRQ_0, forced on and off from its handler (INTF through the set and clear aliases)
      const INTF = 0x4005403c;
      const handler = [STR(0, 3), ADDS(2, 1), LDR(4, 5), 0x3401, STR(4, 5), 0x2c02, 0xda01, STR(0, 6), STR(0, 3), BX_LR];
      const m = machine([STR(0, 6), NOP, NOP], { 0: 1, 2: 0, 3: INTF | 0x3000, 4: 0, 5: DATA, 6: INTF | 0x2000 }, { 16: handler });
      m.wr(ISER, 1);
      expect(m.run()).toBe(0);
      expect(m.rd(DATA)).toBe(2);
    });

    it('the NMI follows the interrupts SYSCFG says, whatever PRIMASK is', () => {
      const m = machine([CPSID, STR(0, 1), NOP], { 0: 1, 1: 0x4005403c });
      m.wr(0x40004000, 1);
      expect(m.run()).toBe(2);
      expect(m.frame().pc).toBe(CODE + 4);
    });

    it('in a handler CONTROL says the main stack is in use, and only its nPRIV can be changed', () => {
      const m = machine([MSR(CONTROL, 0), ISB, SVC], { 0: 2, 18: STACK - 0x100, 4: 3 }, { [SVCALL]: [MRS(5, CONTROL), MSR(CONTROL, 4), MRS(6, CONTROL), BX_LR] });
      expect(m.run()).toBe(0);
      expect([m.reg(5), m.reg(6), m.reg(20)]).toEqual([0, 1, 3]);
    });

    it('code without privilege reaches neither the special registers nor the NVIC', () => {
      const code = [MSR(CONTROL, 0), ISB, CPSID, MSR(PRIMASK, 0), MRS(5, PRIMASK), MRS(6, MSP), MRS(7, CONTROL), MSR(CONTROL, 1), LDR(2, 3)];
      const m = machine(code, { 0: 1, 1: 0, 3: ISER });
      expect(m.run()).toBe(HARDFAULT);
      expect([5, 6, 7, 19, 20].map(m.reg)).toEqual([0, 0, 1, 0, 1]);
    });
  });

  describe('sleep', () => {
    const TIMER0 = 16;
    const FORCE = 0x4005403c;

    it('WFI wakes for an interrupt PRIMASK holds back', () => {
      const m = machine([CPSID, WFI, ADDS(2, 1)], { 2: 0 });
      m.wr(ISER, 1);
      expect(m.run()).toBe('asleep');
      m.wr(FORCE, 1);
      expect(m.more()).toBe(0);
      expect(m.reg(2)).toBe(1);
    });

    it('WFI in a handler does not wake for an interrupt that could not interrupt it', () => {
      const m = machine([SVC], {}, { [SVCALL]: [WFI, BKPT | 1] });
      m.wr(ISER, 3);
      m.wr(0xe000ed1c, 0x80 * 2 ** 24); // SVCall at priority 2, TIMER_IRQ_0 too, TIMER_IRQ_1 at 1
      m.wr(IPR0, 0x4080);
      expect(m.run()).toBe('asleep');
      m.wr(FORCE, 1);
      expect(m.more()).toBe('asleep');
      m.wr(FORCE, 3);
      expect(m.more()).toBe(17);
    });

    it('with SEVONPEND, an interrupt that is not enabled is an event for WFE', () => {
      const m = machine([SEV, WFE, WFE, ADDS(2, 1)], { 2: 0 });
      m.wr(AIRCR_SCR, 0x10);
      expect(m.run()).toBe('asleep');
      m.wr(FORCE, 1);
      expect(m.more()).toBe(0);
    });

    it('with SLEEPONEXIT, the core goes back to sleep after its last handler', () => {
      const m = machine([ADDS(2, 1)], { 2: 0, 3: FORCE | 0x3000, 0: 1 }, { [TIMER0]: [STR(0, 3), ADDS(7, 1), BX_LR] });
      m.x.rp_dbg_set(0, 7, 0);
      m.wr(ISER, 1);
      m.wr(AIRCR_SCR, 2);
      m.wr(FORCE, 1);
      expect(m.run()).toBe('asleep');
      expect([m.reg(7), m.reg(2)]).toEqual([1, 0]);
      m.wr(FORCE, 1);
      expect(m.more()).toBe('asleep');
      expect(m.reg(7)).toBe(2);
    });
  });

  it('code that changes what comes next runs what it changed it to', () => {
    // STRH over the MOVS after the barriers
    const m = machine([STRH(0, 1), DSB, ISB, MOVS(2, 1)], { 0: MOVS(2, 99), 1: CODE + 2 + 8 });
    expect(m.run()).toBe(0);
    expect(m.reg(2)).toBe(99);
  });
});
