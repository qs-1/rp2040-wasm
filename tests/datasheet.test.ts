// Registers against the RP2040 datasheet, through the debug exports: one check for each bug found by running
// rp2040js's tests against this core.
import { readFileSync } from 'node:fs';
import { describe, expect, it } from 'vitest';

const core = new WebAssembly.Module(readFileSync('dist/rp2040.wasm'));
const rom = readFileSync('dist/bootrom-b2.bin');

interface Chip {
  rd(a: number): number;
  wr(a: number, v: number): void;
  run(cycles: number): void;
  clkSys(): number;
}

/** Both cores halted and every block out of reset: the peripherals as firmware would find them. */
function chip(): Chip {
  const x = new WebAssembly.Instance(core, {}).exports as any;
  new Uint8Array(x.memory.buffer, x.rp_rom(), rom.length).set(rom);
  x.rp_reset();
  x.rp_dbg_halt(0, 1);
  x.rp_dbg_halt(1, 1);
  const c: Chip = {
    rd: (a) => x.rp_dbg_read(0, a, 4) >>> 0,
    wr: (a, v) => x.rp_dbg_write(0, a, v >>> 0, 4),
    run: (n) => x.rp_run(n),
    clkSys: () => x.rp_clk_sys() >>> 0,
  };
  c.wr(0x4000c000 | 0x3000, 0x01ffffff); // RESETS: everything out of reset
  return c;
}

// PIO0, state machine 0
const PIO = 0x50200000;
const CTRL = PIO + 0x00;
const FDEBUG = PIO + 0x08;
const FLEVEL = PIO + 0x0c;
const TXF0 = PIO + 0x10;
const RXF0 = PIO + 0x20;
const INSTR_MEM = PIO + 0x48;
const EXECCTRL = PIO + 0xcc;
const SHIFTCTRL = PIO + 0xd0;
const ADDR = PIO + 0xd4;
const INSTR = PIO + 0xd8;
/** EXECCTRL.EXEC_STALLED */
const stalled = (c: Chip) => c.rd(EXECCTRL) >>> 31;
const RXSTALL0 = 1 << 0;
const TXSTALL0 = 1 << 24;
const AUTOPUSH = 1 << 16;
const AUTOPULL = 1 << 17;
// encodings from the datasheet (3.4): Block is bit 5
const PULL_BLOCK = 0x80a0;
const PULL_NOBLOCK = 0x8080;
const PUSH_BLOCK = 0x8020;
const IN_X = (n: number) => 0x4020 | (n & 31);
const OUT_X = (n: number) => 0x6020 | (n & 31);
const OUT_Y = (n: number) => 0x6040 | (n & 31);
const OUT_EXEC = 0x60e0;
const SET_X = (v: number) => 0xe020 | v;
const SET_Y = (v: number) => 0xe040 | v;
const MOV_ISR_Y = 0xa0c2;
const JMP = (a: number) => a & 31;

describe('PIO (datasheet 3.5.4, FDEBUG, CTRL, SMx_INSTR)', () => {
  it('an IN that fills the ISR stalls on a full RX FIFO, and the words come out in order', () => {
    const c = chip();
    c.wr(SHIFTCTRL, AUTOPUSH | (8 << 20)); // shift left, push at 8 bits
    for (let v = 1; v <= 5; v++) {
      c.wr(INSTR, SET_X(v));
      c.wr(INSTR, IN_X(8));
    }
    expect(stalled(c)).toBe(1);
    expect(c.rd(FDEBUG) & RXSTALL0).toBe(RXSTALL0);
    const got = [c.rd(RXF0)];
    c.run(4); // room again: the stalled IN goes on, even with the state machine disabled
    expect(stalled(c)).toBe(0);
    for (let i = 0; i < 4; i++) got.push(c.rd(RXF0));
    expect(got).toEqual([1, 2, 3, 4, 5]);
  });

  it('stalls set RXSTALL (blocking PUSH) and TXSTALL (OUT with autopull); a non-blocking PULL does not stall', () => {
    const c = chip();
    for (let i = 0; i < 4; i++) c.wr(INSTR, PUSH_BLOCK);
    c.wr(FDEBUG, 0xffffffff);
    c.wr(INSTR, PUSH_BLOCK);
    expect(c.rd(FDEBUG) & RXSTALL0).toBe(RXSTALL0);

    const d = chip();
    d.wr(SHIFTCTRL, AUTOPULL);
    d.wr(INSTR, OUT_X(32));
    expect(d.rd(FDEBUG) & TXSTALL0).toBe(TXSTALL0);

    const e = chip();
    e.wr(INSTR, PULL_NOBLOCK);
    expect(e.rd(FDEBUG) & TXSTALL0).toBe(0);
    expect(stalled(e)).toBe(0);
  });

  it('a stalled SMx_INSTR instruction completes on a disabled state machine, and TXSTALL stays set while it waits', () => {
    const c = chip();
    c.wr(INSTR, PULL_BLOCK);
    expect(stalled(c)).toBe(1);
    c.wr(FDEBUG, TXSTALL0);
    c.run(4);
    expect(c.rd(FDEBUG) & TXSTALL0).toBe(TXSTALL0);
    c.wr(TXF0, 42);
    c.run(4);
    expect(stalled(c)).toBe(0);
    expect(c.rd(FLEVEL) & 15).toBe(0);
    c.wr(FDEBUG, TXSTALL0);
    expect(c.rd(FDEBUG) & TXSTALL0).toBe(0);
  });

  it("EXEC_STALLED is only for SMx_INSTR, not the program's own stall (pio_sm_exec_wait_blocking)", () => {
    const c = chip();
    c.wr(INSTR_MEM, PULL_BLOCK);
    c.wr(CTRL, 1);
    c.run(10);
    expect(stalled(c)).toBe(0);
    c.wr(INSTR, SET_X(5));
    c.run(2);
    expect(stalled(c)).toBe(0);
  });

  it('OUT EXEC run from SMx_INSTR leaves the program counter alone', () => {
    const c = chip();
    c.wr(TXF0, SET_Y(7));
    c.wr(INSTR, PULL_BLOCK);
    c.wr(INSTR, OUT_EXEC);
    expect(c.rd(ADDR)).toBe(0);
  });

  it('with autopull, PULL is a no-op on a full OSR', () => {
    const c = chip();
    c.wr(SHIFTCTRL, AUTOPULL); // threshold 32
    c.wr(TXF0, 0xa);
    c.wr(TXF0, 0xb);
    c.wr(INSTR, OUT_X(32)); // empty OSR: pulls 0xa and stalls a cycle, then shifts it out and refills with 0xb
    c.run(4);
    c.wr(INSTR, PULL_BLOCK); // OSR full: nothing
    expect(stalled(c)).toBe(0);
    c.wr(INSTR, OUT_Y(32));
    c.wr(INSTR, MOV_ISR_Y);
    c.wr(INSTR, PUSH_BLOCK);
    expect(c.rd(RXF0)).toBe(0xb);
  });

  it('with autopull, the OSR refills on cycles that are not OUTs', () => {
    const c = chip();
    c.wr(SHIFTCTRL, AUTOPULL);
    c.wr(INSTR_MEM + 0, OUT_X(32));
    c.wr(INSTR_MEM + 4, JMP(1));
    c.wr(TXF0, 1);
    c.wr(CTRL, 1);
    c.run(10); // the OUT has run; the program loops on the JMP
    expect(c.rd(ADDR)).toBe(1);
    c.wr(TXF0, 2);
    c.run(4);
    expect(c.rd(FLEVEL) & 15).toBe(0);
  });
});

describe('interrupts', () => {
  it('INTF forces an interrupt whatever INTE says (DMA INTF0: "remains asserted until INTF0 is cleared")', () => {
    const c = chip();
    c.wr(0x4005403c, 4); // TIMER INTF
    expect(c.rd(0x40054040)).toBe(4); // INTS
    expect(c.rd(0xe000e200) & 4).toBe(4); // NVIC_ISPR: TIMER_IRQ_2
    c.wr(0x50000408, 1); // DMA INTF0
    expect(c.rd(0x5000040c)).toBe(1);
    c.wr(PIO + 0x130, 1 << 8); // PIO0 IRQ0_INTF
    expect(c.rd(PIO + 0x134)).toBe(1 << 8);
  });

  it('NVIC_IPRn, SHPR2 and SHPR3 keep only the two priority bits the M0+ has', () => {
    const c = chip();
    c.wr(0xe000e414, 0xffffffff);
    expect(c.rd(0xe000e414)).toBe(0xc0c0c0c0);
    c.wr(0xe000ed1c, 0xffffffff);
    expect(c.rd(0xe000ed1c)).toBe(0xc0000000);
    c.wr(0xe000ed20, 0xffffffff);
    expect(c.rd(0xe000ed20)).toBe(0xc0c00000);
  });
});

describe('PWM', () => {
  const CSR = 0x40050000;
  const CTR = 0x40050008;
  const TOP = 0x40050010;
  const INTR = 0x400500a4;

  it('PH_ADV and PH_RET move a running counter only', () => {
    const c = chip();
    c.wr(CTR, 10);
    c.wr(CSR | 0x2000, 0x80); // PH_ADV, slice stopped
    expect(c.rd(CTR)).toBe(10);
    c.wr(CSR, 1 | 0x80); // EN with PH_ADV
    expect(c.rd(CTR)).toBe(11);
    c.wr(CSR, 0x40); // the write that stops it
    expect(c.rd(CTR)).toBe(11);
  });

  it('INTR shows a wrap with its interrupt disabled', () => {
    const c = chip();
    c.wr(TOP, 99);
    c.wr(CSR, 1);
    c.run(150);
    expect(c.rd(INTR) & 1).toBe(1);
  });
});

describe('DMA', () => {
  it("a channel's transfers start after the write that triggers it", () => {
    const c = chip();
    for (let i = 0; i < 4; i++) c.wr(0x20001000 + 4 * i, 0x100 + i);
    c.wr(0x50000000, 0x20001000); // CH0_READ_ADDR
    c.wr(0x50000004, 0x20002000); // CH0_WRITE_ADDR
    c.wr(0x50000008, 4); // CH0_TRANS_COUNT
    c.wr(0x5000000c, 1 | (2 << 2) | (1 << 4) | (1 << 5) | (0x3f << 15)); // CH0_CTRL_TRIG: words, both increment
    expect(c.rd(0x5000000c) & (1 << 24)).toBe(1 << 24); // BUSY
    expect(c.rd(0x20002000)).toBe(0);
    c.run(100);
    expect(c.rd(0x5000000c) & (1 << 24)).toBe(0);
    expect([0, 1, 2, 3].map((i) => c.rd(0x20002000 + 4 * i))).toEqual([0x100, 0x101, 0x102, 0x103]);
  });
});

describe('clocks', () => {
  it('CLK_SYS_DIV with an integer part of 0 divides by 2^16', () => {
    const c = chip();
    c.wr(0x4000803c, 1 | (3 << 5)); // clk_sys: aux, xosc
    expect(c.clkSys()).toBe(12_000_000);
    c.wr(0x40008040, 0);
    expect(c.clkSys()).toBe(Math.floor(12_000_000 / 65536));
  });
});
