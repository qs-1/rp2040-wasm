// Registers against the RP2040 datasheet, through the debug exports: one check for each bug found by running
// rp2040js's tests, Raspberry Pi's own SDK tests and examples, and other people's firmware against this core.
import { readFileSync } from 'node:fs';
import { describe, expect, it } from 'vitest';

const core = new WebAssembly.Module(readFileSync('dist/rp2040.wasm'));
const rom = readFileSync('dist/bootrom-b2.bin');

interface Chip {
  rd(a: number): number;
  wr(a: number, v: number): void;
  run(cycles: number): void;
  clkSys(): number;
  /** Which pins it drives low; and what comes in on every pin. */
  low(): number;
  input(levels: number): void;
  flash: Uint8Array;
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
    low: () => (x.rp_pin_oe() & ~x.rp_pin_out()) >>> 0,
    input: (levels) => {
      x.rp_pins_ext(0x3fffffff);
      x.rp_set_inputs(levels);
    },
    flash: new Uint8Array(x.memory.buffer, x.rp_flash(), x.rp_flash_size()),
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

  it('a jump written to SMx_INSTR leaves an IRQ WAIT behind: the next one waits afresh', () => {
    const c = chip();
    const [IRQ, SET_IRQ_WAIT] = [PIO + 0x30, 0xc020];
    c.wr(INSTR_MEM, SET_IRQ_WAIT); // irq wait 0
    c.wr(INSTR_MEM + 4, JMP(1));
    c.wr(CTRL, 1);
    c.run(20);
    for (let i = 0; i < 3; i++) {
      expect(c.rd(IRQ)).toBe(1);
      expect(c.rd(ADDR)).toBe(0); // stalled there
      c.wr(INSTR, JMP(1));
      c.wr(IRQ, 1); // cleared
      c.run(20);
      expect([c.rd(IRQ), c.rd(ADDR)]).toEqual([0, 1]);
      c.wr(INSTR, JMP(0));
      c.run(20);
    }
  });
});

describe('PIO pins and FIFOs (datasheet 3.5.6, SHIFTCTRL, EXECCTRL)', () => {
  const PADOUT = PIO + 0x3c;
  const PINCTRL = PIO + 0xdc;
  const [EXECCTRL1, SHIFTCTRL1, INSTR1, PINCTRL1] = [EXECCTRL, SHIFTCTRL, INSTR, PINCTRL].map((a) => a + 0x18);
  const SET_PINS = (v: number, side = 0) => 0xe000 | (side << 12) | v;
  const [OUT_STICKY, INLINE_OUT_EN] = [1 << 17, 1 << 18];
  const MOV_PINS_X = 0xa001;

  it('joining the FIFOs or parting them empties both (pio_sm_clear_fifos)', () => {
    const c = chip();
    c.wr(TXF0, 1);
    c.wr(TXF0, 2);
    c.wr(INSTR, PUSH_BLOCK);
    expect(c.rd(FLEVEL) & 0xff).toBe(0x12);
    c.wr(SHIFTCTRL | 0x1000, 1 << 31);
    c.wr(SHIFTCTRL | 0x1000, 1 << 31);
    expect(c.rd(FLEVEL) & 0xff).toBe(0);
  });

  it('a side-set wins over a SET to the same pin in the same instruction', () => {
    const c = chip();
    c.wr(PINCTRL, (1 << 29) | (2 << 26)); // side-set pin 0; SET pins 0 and 1
    c.wr(INSTR, SET_PINS(3, 0));
    expect(c.rd(PADOUT)).toBe(2);
    c.wr(INSTR, SET_PINS(0, 1));
    expect(c.rd(PADOUT)).toBe(1);
  });

  it("an OUT EXEC's own delay is ignored, and the delay of what it runs isn't (3.4.5.2)", () => {
    const cyclesTo = (out: number, run: number) => {
      const c = chip();
      c.wr(SHIFTCTRL, AUTOPULL | (1 << 19));
      c.wr(INSTR_MEM + 0, OUT_EXEC | out);
      c.wr(INSTR_MEM + 4, SET_Y(1));
      c.wr(INSTR_MEM + 8, 0x8000 | 0x20); // push
      c.wr(INSTR_MEM + 12, JMP(3));
      c.wr(TXF0, run);
      c.wr(CTRL, 1);
      let n = 0;
      for (; !(c.rd(FLEVEL) & 0xf0) && n < 100; n++) c.run(1);
      return n;
    };
    const plain = cyclesTo(0, SET_X(5));
    expect(cyclesTo(31 << 8, SET_X(5))).toBe(plain);
    expect(cyclesTo(0, SET_X(5) | (7 << 8))).toBe(plain + 7);
  });

  it('with INLINE_OUT_EN, a bit of the data says whether an OUT or a MOV writes the pins', () => {
    const c = chip();
    c.wr(PINCTRL, 2 << 20); // OUT pins 0 and 1
    c.wr(EXECCTRL, 0x1f000 | INLINE_OUT_EN | (4 << 19)); // bit 4
    c.wr(INSTR, SET_X(0b00011));
    c.wr(INSTR, MOV_PINS_X);
    expect(c.rd(PADOUT)).toBe(0);
    c.wr(INSTR, SET_X(0b10011));
    c.wr(INSTR, MOV_PINS_X);
    expect(c.rd(PADOUT)).toBe(3);
  });

  it("with OUT_STICKY, a state machine's last write stays over what another does to the pins, till it lets go", () => {
    const c = chip();
    c.wr(PINCTRL, 1 << 20); // both state machines: OUT pin 0
    c.wr(PINCTRL1, 1 << 20);
    c.wr(EXECCTRL1, 0x1f000 | OUT_STICKY | INLINE_OUT_EN | (4 << 19));
    c.wr(INSTR1, SET_X(0b10001));
    c.wr(INSTR1, MOV_PINS_X); // held high
    c.wr(INSTR, MOV_PINS_X); // X is 0
    expect(c.rd(PADOUT)).toBe(1);
    c.wr(INSTR1, SET_X(0));
    c.wr(INSTR1, MOV_PINS_X); // disabled: let go
    c.wr(INSTR, MOV_PINS_X);
    expect(c.rd(PADOUT)).toBe(0);
    expect(c.rd(SHIFTCTRL1)).toBe(0xc0000);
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

  it('SysTick counts clk_sys, or with CLKSOURCE 0 the 1 us tick, and it is at 0 for one count (2.4.5.1.1)', () => {
    const c = chip();
    c.wr(0x40008030, 2); // clk_ref, which clk_sys follows: xosc, 12 MHz
    const [CSR, RVR, CVR, ICSR] = [0xe000e010, 0xe000e014, 0xe000e018, 0xe000ed04];
    expect(c.rd(0xe000e01c)).toBe(0); // SYST_CALIB: there is a reference clock
    c.wr(RVR, 99);
    c.wr(CVR, 0);
    c.wr(CSR, 5);
    const seen = [];
    for (let i = 0; i < 4; i++, c.run(1)) seen.push(c.rd(CVR));
    expect(seen).toEqual([0, 99, 98, 97]);
    c.run(96); // 100 after it was at 0
    expect(c.rd(CVR)).toBe(0);
    expect(c.rd(CSR) >>> 16).toBe(1); // COUNTFLAG, cleared by the read
    expect(c.rd(CSR) >>> 16).toBe(0);
    c.wr(CSR, 0);
    c.wr(CVR, 0);
    c.wr(CSR, 3); // ENABLE, TICKINT
    c.run(12 * 50);
    expect(c.rd(CVR)).toBe(50);
    expect(c.rd(ICSR) & (1 << 26)).toBe(0);
    c.run(12 * 51);
    expect(c.rd(ICSR) & (1 << 26)).toBe(1 << 26); // PENDSTSET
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

  it('a counter past TOP counts on to 0xffff, then wraps', () => {
    const c = chip();
    c.wr(TOP, 100);
    c.wr(CTR, 1234);
    expect(c.rd(CTR)).toBe(1234);
    c.wr(CSR, 1);
    c.run(1000);
    expect(c.rd(CTR)).toBe(2234);
    expect(c.rd(INTR) & 1).toBe(0);
    c.run(65536 - 2234 + 50);
    expect(c.rd(CTR)).toBe(50);
    expect(c.rd(INTR) & 1).toBe(1);
  });

  it('phase-correct counting is at TOP and at 0 twice: a period of 2 (TOP + 1) (4.5.2.6)', () => {
    const c = chip();
    c.wr(TOP, 3);
    c.wr(CSR, 3); // EN, PH_CORRECT
    const seen = [];
    for (let i = 0; i < 17; i++, c.run(1)) seen.push(c.rd(CTR));
    expect(seen).toEqual([0, 1, 2, 3, 3, 2, 1, 0, 0, 1, 2, 3, 3, 2, 1, 0, 0]);
  });

  it('GPIO_IN and the GPIO interrupts follow its pins with nothing else watching', () => {
    const c = chip();
    c.wr(0x40014004 + 8 * 16, 4); // GPIO16: PWM0 A
    c.wr(TOP, 999);
    c.wr(0x4005000c, 500); // CC
    c.wr(CSR, 1);
    const high = () => (c.rd(0xd0000004) >>> 16) & 1;
    expect(high()).toBe(1);
    c.run(600);
    expect(high()).toBe(0);
    c.wr(0x40014108, 8); // PROC0_INTE2: GPIO16's rising edge
    c.run(500);
    expect(c.rd(0x400140f8) & 8).toBe(8); // INTR2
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

  it('a null trigger interrupts with IRQ_QUIET, and only then (2.5.2.3)', () => {
    const c = chip();
    const CTRL = 1 | (2 << 2) | (0x3f << 15);
    c.wr(0x50000010, CTRL); // CH0_AL1_CTRL: no trigger
    c.wr(0x5000003c, 0); // CH0_AL3_READ_ADDR_TRIG
    expect(c.rd(0x50000400)).toBe(0); // INTR
    c.wr(0x50000010, CTRL | (1 << 21));
    c.wr(0x5000003c, 0);
    expect(c.rd(0x50000400)).toBe(1);
  });

  it('a pacing timer makes its requests at X/Y of clk_sys, however fast (TIMER0)', () => {
    for (const [x, y] of [[1, 7], [1, 32], [3, 100], [1, 1000]]) {
      const c = chip();
      c.wr(0x50000420, (x << 16) | y);
      c.wr(0x50000000, 0x20001000);
      c.wr(0x50000004, 0x20002000);
      c.wr(0x50000008, 1_000_000);
      c.wr(0x5000000c, 1 | (2 << 2) | (0x3b << 15));
      c.run(100_000);
      expect(Math.abs(1_000_000 - c.rd(0x50000008) - (100_000 * x) / y)).toBeLessThanOrEqual(2);
    }
  });

  it("reads the flash in bulk from the SSI at its request, as the SDK's flash/ssi_dma does", () => {
    const c = chip();
    for (let i = 0; i < 64; i++) c.flash[0x100 + i] = i;
    const SSI = 0x18000000;
    c.wr(SSI + 0x08, 0); // SSIENR
    c.wr(SSI + 0x14, 2); // BAUDR
    c.wr(SSI + 0x00, (2 << 21) | (31 << 16) | (3 << 8)); // CTRLR0: quad, 32 bits, EEPROM read
    c.wr(SSI + 0xf4, (8 << 2) | (4 << 11) | 2); // SPI_CTRLR0: an address and mode bits, no instruction
    c.wr(SSI + 0x04, 15); // CTRLR1: 16 words
    c.wr(SSI + 0x4c, 3); // DMACR
    c.wr(SSI + 0x08, 1);
    c.wr(0x50000000, SSI + 0x60);
    c.wr(0x50000004, 0x20002000);
    c.wr(0x50000008, 16);
    c.wr(0x5000000c, 1 | (2 << 2) | (1 << 5) | (39 << 15) | (1 << 22)); // DREQ_XIP_SSIRX, BSWAP
    c.wr(SSI + 0x60, (0x100 << 8) | 0xa0);
    c.run(100);
    expect(c.rd(0x5000000c) & (1 << 24)).toBe(1 << 24); // a word each 16 cycles: not done yet
    c.run(300);
    expect(c.rd(0x5000000c) & (1 << 24)).toBe(0);
    expect(c.rd(0x20002000)).toBe(0x03020100);
    expect(c.rd(0x20002000 + 60)).toBe(0x3f3e3d3c);
  });
});

describe('DMA: triggers, aborts and the sniffer', () => {
  const [READ, WRITE, COUNT, CTRL] = [0x50000000, 0x50000004, 0x50000008, 0x5000000c];
  const WORDS = 1 | (2 << 2);
  const ALWAYS = 0x3f << 15;

  it('a trigger does nothing to a channel that is running (2.5.2.1)', () => {
    const c = chip();
    c.wr(0x50000420, (1 << 16) | 1000); // TIMER0: one transfer each 1000 cycles
    c.wr(READ, 0x20001000);
    c.wr(WRITE, 0x20002000);
    c.wr(COUNT, 100);
    c.wr(CTRL, WORDS | (0x3b << 15));
    c.run(10_500);
    const left = c.rd(COUNT);
    expect(left).toBeLessThan(91);
    c.wr(0x50000430, 1); // MULTI_CHAN_TRIGGER
    c.wr(CTRL, WORDS | (0x3b << 15));
    expect(c.rd(COUNT)).toBe(left);
  });

  it('an abort stops a channel and clears its transfer count (2.5.5.3)', () => {
    const c = chip();
    c.wr(WRITE, 0x20002000);
    c.wr(COUNT, 100);
    c.wr(CTRL, WORDS | (0 << 15) | (4 << 15)); // waits for PIO0's RX FIFO
    c.wr(0x50000444, 1);
    expect(c.rd(COUNT)).toBe(0);
    expect(c.rd(CTRL) & (1 << 24)).toBe(0);
  });

  it('a channel that reads from nowhere, or writes there, stops and says so (AHB_ERROR)', () => {
    for (const [from, to, error] of [
      [0x30000000, 0x20002000, 1 << 30],
      [0x20001000, 0x30000000, 1 << 29],
      [0x20001000, 0xd0000014, 1 << 29], // SIO is the cores' own
    ]) {
      const c = chip();
      c.wr(READ, from);
      c.wr(WRITE, to);
      c.wr(COUNT, 8);
      c.wr(CTRL, WORDS | ALWAYS | (1 << 21)); // IRQ_QUIET
      c.run(100);
      expect(c.rd(CTRL) >>> 24).toBe(((1 << 31) | error) >>> 24);
      expect(c.rd(0x50000400) & 1).toBe(1); // INTR
      c.wr(CTRL + 4, error); // AL1_CTRL: write 1 to clear, no trigger
      expect(c.rd(CTRL) >>> 24).toBe(0);
    }
  });

  it('channels with nothing to move that trigger each other in a ring finish over and over, and take time over it', () => {
    const c = chip();
    c.wr(0x5000004c, WORDS | (0 << 11) | ALWAYS); // channel 1: TRANS_COUNT 0, chained to 0
    c.wr(CTRL, WORDS | (1 << 11) | ALWAYS);
    c.run(100);
    expect(c.rd(0x50000400) & 3).toBe(3); // INTR
  });

  it('the sniffer against known sums: the CRCs of "123456789", a sum, and whether the ones are odd', () => {
    const text = [...'123456789'].map((ch) => ch.charCodeAt(0));
    const sniff = (calc: number, seed: number, out = 0, bytes = text) => {
      const c = chip();
      bytes.forEach((b, i) => c.wr(0x20001000 + (i & ~3), c.rd(0x20001000 + (i & ~3)) | (b << (8 * (i & 3)))));
      c.wr(0x50000434, 1 | (calc << 5) | (out << 10));
      c.wr(0x50000438, seed);
      c.wr(READ, 0x20001000);
      c.wr(WRITE, 0x20002000);
      c.wr(COUNT, bytes.length);
      c.wr(CTRL, 1 | (1 << 4) | ALWAYS | (1 << 23)); // bytes, SNIFF_EN
      c.run(100);
      return c.rd(0x50000438);
    };
    // (Results as in the usual catalogue of CRCs: CRC-32/BZIP2, CRC-32/ISO-HDLC, CRC-16/IBM-3740, CRC-16/KERMIT.)
    expect(sniff(0, 0xffffffff, 2)).toBe(0xfc891918); // OUT_INV
    expect(sniff(1, 0xffffffff, 2)).toBe(0xcbf43926);
    expect(sniff(2, 0xffff)).toBe(0x29b1);
    expect(sniff(3, 0)).toBe(0x2189);
    expect(sniff(15, 1)).toBe(text.reduce((a, b) => a + b, 1));
    expect(sniff(14, 0, 0, [0b111, 0b1])).toBe(0);
    expect(sniff(14, 0, 0, [0b111, 0b11])).toBe(1);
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

  it("a PLL that's off isn't locked, and CLK_SYS_RESUS runs clk_sys from clk_ref when its PLL stops", () => {
    const c = chip();
    const PLL = 0x40028000;
    expect(c.rd(PLL) >>> 31).toBe(0);
    c.wr(0x40008030, 2); // clk_ref: xosc
    c.wr(PLL + 8, 125);
    c.wr(PLL + 4, 4);
    c.wr(PLL + 12, (6 << 16) | (2 << 12));
    expect(c.rd(PLL) >>> 31).toBe(1);
    c.wr(0x4000803c, 1); // clk_sys: aux, pll_sys
    expect(c.clkSys()).toBe(125_000_000);
    c.wr(0x400080bc, 1); // INTE
    c.wr(0x40008078, 0x106); // CLK_SYS_RESUS_CTRL: ENABLE
    c.wr(PLL + 4, 0x2d);
    expect(c.clkSys()).toBe(12_000_000);
    expect(c.rd(0x4000807c)).toBe(1); // RESUSSED
    expect(c.rd(0xe000e200) & (1 << 17)).toBe(1 << 17); // CLOCKS_IRQ
    c.wr(0x4000803c, 0);
    c.wr(0x40008078, 0x10106); // CLEAR
    expect(c.rd(0x4000807c)).toBe(0);
  });
});

describe('ADC', () => {
  const [CS, FCS, FIFO, DIV] = [0x4004c000, 0x4004c008, 0x4004c00c, 0x4004c010];
  const [EN, START_MANY, DREQ_EN] = [1, 8, 8];
  const level = (c: Chip) => (c.rd(FCS) >> 16) & 15;
  /** clk_adc and clk_sys both 12 MHz, from the crystal. */
  const clocked = () => {
    const c = chip();
    c.wr(0x40008030, 2);
    c.wr(0x40008060, 0x800 | (3 << 5));
    return c;
  };

  it('START_MANY goes on converting, into a FIFO of eight (4.9.2.4)', () => {
    const c = chip();
    c.wr(FCS, 1);
    c.wr(CS, EN | START_MANY);
    c.run(100_000);
    expect(level(c)).toBe(8);
    expect((c.rd(FCS) >> 9) & 7).toBe(0b101); // OVER, FULL
  });

  it('asks for DMA once there are THRESH samples', () => {
    const c = clocked();
    c.wr(FCS, 1 | DREQ_EN | (3 << 24));
    c.wr(0x50000000, FIFO);
    c.wr(0x50000004, 0x20002000);
    c.wr(0x50000008, 100);
    c.wr(0x5000000c, 1 | (1 << 2) | (36 << 15)); // DREQ_ADC
    c.wr(CS, EN | START_MANY);
    c.run(96 * 2 + 50);
    expect(level(c)).toBe(2);
    c.run(96);
    expect(level(c)).toBe(2); // the third one let it take one
  });

  it('converts at the rate DIV gives, its fraction too, and not before the last one is done (4.9.2.2)', () => {
    const samples = (int: number, frac: number) => {
      const c = clocked();
      c.wr(FCS, 1 | DREQ_EN | (1 << 24));
      c.wr(0x50000000, FIFO);
      c.wr(0x50000004, 0x20002000);
      c.wr(0x50000008, 100_000);
      c.wr(0x5000000c, 1 | (1 << 2) | (36 << 15));
      c.wr(DIV, (int << 8) | frac);
      c.wr(CS, EN | START_MANY);
      c.run(1_000_000);
      return 100_000 - c.rd(0x50000008);
    };
    expect(samples(0, 0)).toBe(Math.floor(1e6 / 96));
    expect(samples(199, 128)).toBe(Math.floor(1e6 / 200.5));
    expect(samples(49, 0)).toBe(Math.floor(1e6 / 100)); // every other request comes too soon
  });

  it('START_ONCE does not start a conversion over', () => {
    const c = clocked();
    c.wr(CS, EN);
    c.wr(CS, EN | 4);
    c.run(60);
    c.wr(CS, EN | 4);
    c.run(40);
    expect((c.rd(CS) >> 8) & 1).toBe(1); // READY
  });
});

describe('RTC', () => {
  const RTC = 0x4005c000;
  /** Running on a tick of 1 Hz, from this date and time. */
  const clock = (c: Chip, [year, month, day]: number[], [hour, min, sec]: number[]) => {
    c.wr(0x40008030, 2); // clk_ref, which clk_sys follows: xosc, 12 MHz
    c.wr(0x4000806c, 0x800 | (3 << 5)); // clk_rtc: xosc, divided by 256
    c.wr(0x40008070, 256 << 8);
    c.wr(RTC, 46875 - 1); // CLKDIV_M1
    c.wr(RTC + 0x04, (year << 12) | (month << 8) | day);
    c.wr(RTC + 0x08, (hour << 16) | (min << 8) | sec);
    c.wr(RTC + 0x0c, 1 << 4); // LOAD
    c.wr(RTC + 0x0c, 1);
  };

  it('an alarm set for a second comes then, and says it is active before (rtc_enable_alarm waits for that)', () => {
    const c = chip();
    clock(c, [2026, 1, 1], [0, 0, 0]);
    c.wr(RTC + 0x14, (1 << 28) | 2); // IRQ_SETUP_1: SEC_ENA, at 2 s
    c.wr(RTC + 0x24, 1); // INTE
    c.wr(RTC + 0x10, 1 << 28); // IRQ_SETUP_0: MATCH_ENA
    expect(c.rd(RTC + 0x10) >>> 28).toBe(3); // MATCH_ACTIVE too
    c.run(12e6 * 1.5);
    expect(c.rd(RTC + 0x2c)).toBe(0); // INTS
    c.run(12e6);
    expect(c.rd(RTC + 0x2c)).toBe(1);
  });

  it('an alarm can ask for the year and any month (IRQ_SETUP_0)', () => {
    const c = chip();
    const all = (1 << 28) | (1 << 26) | (1 << 25) | (1 << 24) | (0xfff << 12) | (15 << 8) | 31;
    c.wr(RTC + 0x10, all);
    expect(c.rd(RTC + 0x10) & ~(1 << 29)).toBe(all);
  });

  it('every fourth year is a leap year, unless FORCE_NOTLEAPYEAR says not (4.8.2)', () => {
    const after = (year: number, force: number) => {
      const c = chip();
      clock(c, [year, 2, 28], [23, 59, 59]);
      c.wr(RTC + 0x0c, 1 | (force << 8));
      c.run(12e6 * 1.5);
      const d = c.rd(RTC + 0x18);
      return [d >>> 12, (d >>> 8) & 15, d & 31];
    };
    expect(after(2028, 0)).toEqual([2028, 2, 29]);
    expect(after(2100, 0)).toEqual([2100, 2, 29]);
    expect(after(2100, 1)).toEqual([2100, 3, 1]);
  });
});

describe("SIO: the interpolators, against what the datasheet's examples print (2.3.1.6 to 2.3.1.10)", () => {
  const [ACCUM0, ACCUM1, BASE0, BASE1, BASE2, POP0, , , PEEK0, PEEK1, PEEK2, CTRL0, CTRL1, ADD0, ADD1, BASE01] = Array.from(
    { length: 16 },
    (_, i) => 0xd0000080 + 4 * i,
  );
  const INTERP1 = 0x40;
  const SIGNED = 1 << 15;
  const CROSS_INPUT = 1 << 16;
  const CROSS_RESULT = 1 << 17;
  const BLEND = 1 << 21;
  const CLAMP = 1 << 22;
  const lane = (shift = 0, lsb = 0, msb = 31) => shift | (lsb << 5) | (msb << 10);

  it('blends: 500 to 1000, then -1000 to 1000 signed and unsigned', () => {
    const c = chip();
    c.wr(CTRL0, lane() | BLEND);
    c.wr(CTRL1, lane());
    const blend = (from: number, to: number) => {
      c.wr(BASE0, from);
      c.wr(BASE1, to);
      return Array.from({ length: 7 }, (_, i) => {
        c.wr(ACCUM1, Math.trunc((255 * i) / 6));
        return c.rd(PEEK1);
      });
    };
    expect(blend(500, 1000)).toEqual([500, 582, 666, 748, 832, 914, 998]);
    expect(blend(-1000, 1000)).toEqual([0xfffffc18, 0xd5fffd60, 0xaafffeb0, 0x80fffff8, 0x56000148, 0x2c000290, 0x010003e0]);
    c.wr(CTRL1, lane() | SIGNED);
    expect(blend(-1000, 1000).map((v) => v | 0)).toEqual([-1000, -672, -336, -8, 328, 656, 992]);
  });

  it("blending, BASE_1AND0 takes the sign of both halves from lane 1's SIGNED", () => {
    const c = chip();
    c.wr(CTRL0, lane() | BLEND);
    c.wr(CTRL1, lane());
    c.wr(ACCUM1, 128);
    c.wr(BASE01, 0x30005000);
    expect(c.rd(PEEK1)).toBe(0x4000);
    c.wr(BASE01, 0xe000f000);
    expect(c.rd(PEEK1)).toBe(0xe800);
    c.wr(CTRL1, lane() | SIGNED);
    c.wr(BASE01, 0xe000f000);
    expect(c.rd(PEEK1)).toBe(0xffffe800);
  });

  it('clamps (interpolator 1)', () => {
    const c = chip();
    c.wr(CTRL0 + INTERP1, lane(2, 0, 29) | CLAMP | SIGNED);
    c.wr(BASE0 + INTERP1, 0);
    c.wr(BASE1 + INTERP1, 255);
    const out = [];
    for (let i = -1024; i <= 1024; i += 256) {
      c.wr(ACCUM0 + INTERP1, i);
      out.push(c.rd(PEEK0 + INTERP1));
    }
    expect(out).toEqual([0, 0, 0, 0, 0, 64, 128, 192, 255]);
  });

  it('interpolates along a list, as the audio example does', () => {
    const c = chip();
    const samples = [0, 10, -20, -1000, 500];
    c.wr(CTRL0, lane(11, 1, 20) | BLEND);
    c.wr(CTRL1, lane(4) | SIGNED | CROSS_INPUT);
    c.wr(ACCUM0, 0);
    c.wr(BASE2, 0x20001000);
    const out = [];
    for (let i = 0; i < 16; i++) {
      const at = (c.rd(PEEK2) - 0x20001000) / 2;
      c.wr(BASE0, samples[at]);
      c.wr(BASE1, samples[at + 1]);
      out.push(c.rd(PEEK1) | 0);
      c.wr(ADD0, 1024);
    }
    expect(out).toEqual([0, 2, 5, 7, 10, 2, -5, -13, -20, -265, -510, -755, -1000, -625, -250, 125]);
  });

  it('FORCE_MSB is on what a core reads, not in what a POP leaves in the accumulators', () => {
    const c = chip();
    c.wr(CTRL0, lane() | (2 << 19));
    c.wr(CTRL1, lane() | CROSS_RESULT);
    c.wr(ACCUM0, 0x100);
    c.wr(BASE0, 4);
    expect(c.rd(POP0)).toBe(0x20000104);
    expect([c.rd(ACCUM0), c.rd(ACCUM1)]).toEqual([0x104, 0x104]);
  });

  it('OVERF says when the mask took ones off the top', () => {
    const c = chip();
    c.wr(CTRL0, lane(4, 0, 7));
    c.wr(CTRL1, lane(0, 0, 15));
    c.wr(ACCUM0, 0xff0);
    c.wr(ACCUM1, 0xffff);
    expect(c.rd(CTRL0) >>> 23).toBe(0);
    c.wr(ACCUM0, 0x1ff0);
    expect(c.rd(CTRL0) >>> 23).toBe(0b101);
    c.wr(ADD1, 1);
    expect(c.rd(CTRL0) >>> 23).toBe(0b111);
  });
});

describe('SIO, the memory map and the odds and ends', () => {
  it("the divider is ready before it's first used (code that saves its state waits for that)", () => {
    expect(chip().rd(0xd0000078)).toBe(1);
  });

  it('from 0x21000000 the first four RAM banks come one after the other (2.6.2)', () => {
    const c = chip();
    for (let i = 0; i < 8; i++) c.wr(0x20000000 + 4 * i, 0x100 + i);
    expect(c.rd(0x21000000)).toBe(0x100);
    expect(c.rd(0x21000004)).toBe(0x104);
    expect(c.rd(0x21010000)).toBe(0x101);
    expect(c.rd(0x21030004)).toBe(0x107);
    c.wr(0x2103fffc, 0x55);
    expect(c.rd(0x2003fffc)).toBe(0x55);
  });

  it("the flash's 2 MB come again and again, through all its aliases, up to 16 MB", () => {
    const c = chip();
    c.flash.set([1, 2, 3, 4], 0x100);
    for (const a of [0x10000100, 0x10200100, 0x11000100, 0x13e00100]) expect(c.rd(a)).toBe(0x04030201);
  });

  it('the flash cache is RAM while it is off as a cache, and its registers have the aliases (2.6.3)', () => {
    const c = chip();
    const CTRL = 0x14000000;
    c.wr(0x15000010, 5);
    expect(c.rd(0x15000010)).toBe(0);
    c.wr(CTRL | 0x3000, 1); // EN off
    expect(c.rd(CTRL)).toBe(2);
    c.wr(0x15000010, 5);
    expect(c.rd(0x15000010)).toBe(5);
    c.wr(CTRL | 0x2000, 8); // POWER_DOWN
    expect(c.rd(CTRL)).toBe(10);
    expect(c.rd(0x15000010)).toBe(0);
  });

  it('the timer stops while PAUSE is set, and goes on from there', () => {
    const c = chip();
    const [RAWL, PAUSE] = [0x40054028, 0x40054030];
    c.run(100_000);
    c.wr(PAUSE, 1);
    const at = c.rd(RAWL);
    c.run(100_000);
    expect(c.rd(RAWL)).toBe(at);
    c.wr(PAUSE, 0);
    c.run(c.clkSys() / 1e4);
    expect(c.rd(RAWL) - at).toBeGreaterThanOrEqual(99);
    expect(c.rd(RAWL) - at).toBeLessThanOrEqual(101);
  });

  it("the timer counts from when it's let out of reset", () => {
    const c = chip();
    c.run(1e6);
    expect(c.rd(0x40054028)).toBeGreaterThan(1000);
    c.wr(0x4000e000, 1 << 21);
    c.wr(0x4000f000, 1 << 21);
    expect(c.rd(0x40054028)).toBe(0);
  });

  it('registers a program may wait on or change a few bits of start as the datasheet has them', () => {
    const c = chip();
    const want: [name: string, at: number, reset: number][] = [
      ['BUS_PRIORITY_ACK, once a priority is set', 0x40030004, 1],
      ['CHIP_RESET: a power-on', 0x40064008, 0x100],
      ['VREG, with ROK', 0x40064000, 0x10b1],
      ['BOD', 0x40064004, 0x91],
      ['CLK_GPOUT0_DIV', 0x40008004, 0x100],
      ['WAKE_EN0', 0x400080a0, 0xffffffff],
      ['SLEEP_EN1', 0x400080ac, 0x7fff],
      ['PADS_QSPI SD0', 0x40020008, 0x52],
      ['GPIO_QSPI_SS_CTRL', 0x4001800c, 0x1f],
      ['WATCHDOG CTRL', 0x40058000, 0x7000000],
      ['TIMER DBGPAUSE', 0x4005402c, 7],
      ['SSPRIS: the FIFO has room', 0x4003c018, 8],
      ['CCR', 0xe000ed14, 0x208],
    ];
    for (const [name, at, reset] of want) expect([name, c.rd(at)]).toEqual([name, reset]);
  });
});

describe('UART', () => {
  const UART0 = 0x40034000;
  const [DR, RSR, FR, IBRD, LCR_H, CR, IFLS, IMSC, RIS, ICR] = [0, 0x04, 0x18, 0x24, 0x2c, 0x30, 0x34, 0x38, 0x3c, 0x44].map(
    (r) => UART0 + r,
  );
  const [CTSEN, RTSEN, LOOPBACK, ON] = [1 << 15, 1 << 14, 1 << 7, 0x301];
  const [TX, RX, TIMEOUT] = [1 << 5, 1 << 4, 1 << 6];
  /** 12 MHz and a divisor of 1: a bit is 16 cycles, a character 160. */
  const uart = (cr: number, fifo = true) => {
    const c = chip();
    c.wr(0x40008030, 2);
    c.wr(0x40008048, 0x800);
    c.wr(IBRD, 1);
    c.wr(LCR_H, 0x60 | (fifo ? 0x10 : 0));
    c.wr(CR, ON | cr);
    return c;
  };

  it('the transmit interrupt comes as the FIFO empties past its level, not because it is empty', () => {
    const c = uart(0);
    c.wr(IMSC, TX);
    expect(c.rd(RIS) & TX).toBe(0); // nothing sent yet
    for (let i = 0; i < 20; i++) c.wr(DR, 65);
    c.run(150);
    expect(c.rd(RIS) & TX).toBe(0); // 19 left
    c.run(160 * 3);
    expect(c.rd(RIS) & TX).toBe(TX); // 16
    c.wr(ICR, TX);
    c.run(320);
    expect(c.rd(RIS) & TX).toBe(0); // 14: no passing the level again
  });

  it('without the FIFO it comes when the character is on its way', () => {
    const c = uart(0, false);
    c.wr(DR, 65);
    expect(c.rd(RIS) & TX).toBe(TX);
  });

  it('the receive timeout comes after 32 bits of nothing, and stays till all is read', () => {
    const c = uart(LOOPBACK);
    c.wr(DR, 65);
    c.wr(DR, 66);
    c.run(320 + 32 * 16 - 40);
    expect(c.rd(RIS) & (TIMEOUT | RX)).toBe(0);
    c.run(80);
    expect(c.rd(RIS) & TIMEOUT).toBe(TIMEOUT);
    expect(c.rd(DR)).toBe(65);
    expect(c.rd(RIS) & TIMEOUT).toBe(TIMEOUT);
    expect(c.rd(DR)).toBe(66);
    expect(c.rd(RIS) & TIMEOUT).toBe(0);
    expect(c.rd(RSR)).toBe(0);
  });

  it('with CTSEN, nothing is sent till CTS is low', () => {
    const c = uart(CTSEN);
    c.wr(0x4001c004 + 4 * 2, 0x5a | 8); // GPIO2: pulled up
    c.wr(0x40014004 + 8 * 2, 2); // UART0 CTS
    expect(c.rd(FR) & 1).toBe(0);
    c.wr(DR, 65);
    c.run(1000);
    expect(c.rd(FR) & 0x88).toBe(8); // BUSY, and TXFE clear
    c.wr(0x4001c004 + 4 * 2, 0x56); // pulled down
    c.run(200);
    expect(c.rd(FR) & 0x89).toBe(0x81);
    expect(c.rd(RIS) & 2).toBe(2); // the CTS interrupt
  });

  it('with RTSEN, RTS goes high once the receive FIFO is at its level', () => {
    const c = uart(RTSEN | LOOPBACK);
    c.wr(0x40014004 + 8 * 3, 2); // GPIO3: UART0 RTS
    const rts = () => (c.rd(0x40014000 + 8 * 3) >> 9) & 1; // OUTTOPAD
    c.wr(IFLS, 0); // 4 characters
    for (let i = 0; i < 4; i++) c.wr(DR, 65);
    c.run(160 * 3 + 80);
    expect(rts()).toBe(0);
    c.run(200);
    expect(rts()).toBe(1);
    c.rd(DR);
    expect(rts()).toBe(0);
  });

  it('a divisor is not used till LCR_H is written', () => {
    const c = uart(0);
    c.wr(IBRD, 100);
    c.wr(DR, 65);
    c.run(170);
    expect(c.rd(FR) & 8).toBe(0);
  });
});

describe('I2C', () => {
  const [MASTER, SLAVE] = [0x40044000, 0x40048000];
  const [CON, TAR, SAR, DATA, SS_H, SS_L, RAW, CLR, CLR_ABRT, ENABLE, STATUS, RXFLR, ABRT, NACK] =
    [0, 4, 8, 0x10, 0x14, 0x18, 0x34, 0x40, 0x54, 0x6c, 0x70, 0x78, 0x80, 0x84];
  const [RX_DONE, TX_ABRT, RD_REQ, STOP_DET, GEN_CALL, RESTART_DET] = [1 << 7, 1 << 6, 1 << 5, 1 << 9, 1 << 11, 1 << 12];
  const [READ, STOP, RESTART] = [0x100, 0x200, 0x400];
  /** I2C0 (GPIO4, 5) as the master and I2C1 (GPIO6, 7) as a slave, on one pair of wires with pull-ups. */
  const bus = ({ tar = 0x42, sar = 0x42, master = 0, slave = 0 } = {}) => {
    const c = chip();
    const wave: number[] = []; // SDA and SCL at every step
    const step = () => {
      const low = c.low();
      const v = (~(low | (low >> 2)) >> 4) & 3;
      c.input((v << 4) | (v << 6));
      wave.push(v);
      c.run(1);
    };
    const m = (r: number, v?: number) => (v === undefined ? c.rd(MASTER + r) : (c.wr(MASTER + r, v), 0));
    const s = (r: number, v?: number) => (v === undefined ? c.rd(SLAVE + r) : (c.wr(SLAVE + r, v), 0));
    for (const pin of [4, 5, 6, 7]) c.wr(0x40014004 + 8 * pin, 3);
    c.input(0xf0);
    m(CON, 0x63 ^ (master & 0x20) | (master & ~0x20)); // standard speed, restarts on
    m(TAR, tar);
    m(SS_H, 20);
    m(SS_L, 30);
    s(CON, 0x02 | slave);
    s(SAR, sar);
    s(ENABLE, 1);
    m(ENABLE, 1);
    const run = (n = 4000) => {
      for (let i = 0; i < n; i++) step();
    };
    return { m, s, run, wave };
  };

  it('the clock is high and low for as long as its counts and the filter make it', () => {
    const { m, run, wave } = bus();
    m(DATA, 0x55);
    m(DATA, 0x55 | STOP);
    run(1500);
    const runs: number[] = [];
    wave.forEach((v, i) => (i && (v & 2) === (wave[i - 1] & 2) ? runs[runs.length - 1]++ : runs.push(1)));
    expect(runs[4]).toBe(20 + 7 + 7); // HCNT + SPKLEN + 7
    expect(runs[5]).toBe(30 + 1); // LCNT + 1
  });

  it('writes and reads with a 10-bit address', () => {
    const { m, s, run } = bus({ tar: 0x2a5, sar: 0x2a5, master: 0x10, slave: 8 });
    m(DATA, 0x5a | STOP);
    run();
    expect(m(ABRT)).toBe(0);
    expect(s(DATA)).toBe(0x5a | 0x800); // FIRST_DATA_BYTE
    m(DATA, READ | STOP);
    run();
    expect(s(RAW) & (RD_REQ | RESTART_DET)).toBe(RD_REQ | RESTART_DET);
    s(DATA, 0xc3);
    run();
    expect(m(DATA) & 0xff).toBe(0xc3);
  });

  it('a 10-bit address nobody has says which byte went unanswered', () => {
    for (const [sar, bit] of [[0x1a5, 1], [0x2a6, 2]]) {
      const { m, run } = bus({ tar: 0x2a5, sar, master: 0x10, slave: 8 });
      m(DATA, 0x5a | STOP);
      run();
      expect(m(ABRT) & 0xffff).toBe(1 << bit);
    }
  });

  it('a general call reaches a slave of another address', () => {
    const { m, s, run } = bus({ tar: 0x800, sar: 0x33 });
    m(DATA, 0x06 | STOP);
    run();
    expect(m(ABRT)).toBe(0);
    expect(s(RAW) & GEN_CALL).toBe(GEN_CALL);
    expect(s(DATA) & 0xff).toBe(6);
    m(DATA, READ | STOP); // it only writes
    run();
    expect(m(ABRT) & 0xffff).toBe(1 << 5);
  });

  it('a START byte goes out before the address', () => {
    const { m, s, run, wave } = bus({ tar: 0xc42 });
    m(DATA, 0x77 | STOP);
    run();
    const clocks = wave.filter((v, i) => i && v & 2 && !(wave[i - 1] & 2)).length;
    expect(clocks).toBe(9 * 3 + 2); // three bytes, the restart and the stop
    expect(s(RAW) & RESTART_DET).toBe(0);
    expect(m(ABRT)).toBe(0);
    expect(s(DATA) & 0xff).toBe(0x77);
  });

  it('a slave is told when the master has read enough, and of the stop', () => {
    const { m, s, run } = bus();
    m(DATA, READ);
    m(DATA, READ | RESTART);
    run();
    s(DATA, 1);
    run();
    expect(s(RAW) & (RX_DONE | STOP_DET)).toBe(RX_DONE); // at the NACK before the restart
    s(CLR);
    s(DATA, 2);
    run();
    m(DATA, 0 | STOP); // on to writing
    run();
    expect(s(RAW) & STOP_DET).toBe(STOP_DET);
    expect(s(RXFLR)).toBe(1);
  });

  it('a slave’s bytes left from the last read are thrown away at the next', () => {
    const { m, s, run } = bus();
    s(DATA, 0x99);
    m(DATA, READ | STOP);
    run();
    expect(s(ABRT) & 0xffff).toBe(1 << 13);
    expect(s(RAW) & (TX_ABRT | RD_REQ)).toBe(TX_ABRT | RD_REQ);
    s(CLR_ABRT);
    s(DATA, 0x11);
    run();
    expect(m(DATA) & 0xff).toBe(0x11);
  });

  it('a slave set to refuse data answers its address and not the data', () => {
    const { m, s, run } = bus();
    s(ENABLE, 0);
    s(NACK, 1);
    s(ENABLE, 1);
    m(DATA, 0x5a | STOP);
    run();
    expect(m(ABRT) & 0xffff).toBe(8);
    expect(s(RXFLR)).toBe(0);
  });

  it('a slave hears of a stop that was not for it, unless told not to', () => {
    for (const [con, told] of [[0, STOP_DET], [0x80, 0]]) {
      const { m, s, run } = bus({ tar: 0x20, slave: con });
      m(DATA, 0x5a | STOP);
      run();
      expect(m(ABRT) & 0xffff).toBe(1);
      expect(s(RAW) & STOP_DET).toBe(told);
    }
  });

  it('with its receive FIFO full a slave holds the clock, if told to', () => {
    const { m, s, run } = bus({ slave: 0x200 });
    for (let i = 0; i < 16; i++) m(DATA, i);
    run(12000);
    m(DATA, 16);
    m(DATA, 17 | STOP);
    run();
    expect(s(RXFLR)).toBe(16);
    expect(m(STATUS) & 0x20).toBe(0x20); // still at it
    const got = Array.from({ length: 18 }, () => {
      const v = s(DATA) & 0xff;
      run(1500);
      return v;
    });
    expect(got).toEqual(Array.from({ length: 18 }, (_, i) => i));
  });

  it('disabled in the middle of a transfer, it keeps the bus and goes on when enabled', () => {
    const { m, s, run } = bus();
    m(DATA, 1);
    run();
    m(ENABLE, 0);
    m(DATA, 0x99); // lost
    run(100);
    expect(m(0x9c)).toBe(1); // IC_ENABLE_STATUS: not disabled yet
    m(TAR, 0x42);
    m(ENABLE, 1);
    m(DATA, 2 | STOP);
    run();
    expect([s(DATA) & 0xfff, s(DATA) & 0xfff]).toEqual([0x801, 2]); // one transfer, addressed once
    expect(s(RXFLR)).toBe(0);
    m(ENABLE, 0);
    expect(m(0x9c)).toBe(0);
  });

  it('without restarts, a change of direction is a stop and a start', () => {
    const { m, s, run } = bus({ master: 0x20 });
    m(DATA, 1);
    m(DATA, READ | STOP);
    run();
    expect(s(RAW) & (STOP_DET | RESTART_DET)).toBe(STOP_DET);
  });

  it('gives up where another master sends a 0 for its 1', () => {
    const c = chip();
    for (const pin of [4, 5]) c.wr(0x40014004 + 8 * pin, 3);
    c.input(0x20); // SDA held low
    c.wr(MASTER + CON, 0x63);
    c.wr(MASTER + ENABLE, 1);
    c.wr(MASTER + DATA, STOP);
    for (let i = 0; i < 4000; i++) {
      c.input(~c.low() & 0x20);
      c.run(1);
    }
    expect(c.rd(MASTER + ABRT) & 0xffff).toBe(1 << 12);
  });

  it('its settings can be written only while it is disabled, and have least values', () => {
    const { m } = bus();
    m(CON, 0);
    m(SS_H, 99);
    expect([m(CON), m(SS_H)]).toEqual([0x63, 20]);
    m(ENABLE, 0);
    m(SS_H, 1);
    m(SS_L, 1);
    expect([m(SS_H), m(SS_L)]).toEqual([6, 8]);
    expect(m(RAW) & 0x10).toBe(0); // TX_EMPTY isn't raised while disabled
  });
});
