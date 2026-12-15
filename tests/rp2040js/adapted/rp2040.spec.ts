// rp2040js src/rp2040.spec.ts, reaching the chip through registers, the bus and stepping instead of
// rp2040js internals (core.pendingInterrupts, peripherals[], loadBootrom, interruptPriorities).
import { describe, expect, it } from 'vitest';
import { opcodeBX, opcodeMOVS, opcodeNOP, opcodePOP, opcodePUSH, opcodeUDF, opcodeUDF2 } from '../rp2040js/src/utils/assembler.js';
import { Chip, REG, ROM_FILE } from '../chip.js';
import { ATOMIC_XOR, NVIC_ICER, NVIC_ICPR, NVIC_ISER, NVIC_ISPR, peripheralChip, VTOR } from './helpers.js';

const r0 = 0;
const r4 = 4;
const lr = 14;
const SCRATCH0 = 0x4005800c; // WATCHDOG SCRATCH0: a plain read/write register
const TIMER_INTF = 0x4005403c;

describe('RP2040', () => {
  it(`should initialize PC and SP according to bootrom's vector table`, async () => {
    // rp2040js loads its own two-word ROM; here it is the real B2 boot ROM's vector table.
    const { readFileSync } = await import('node:fs');
    const b = readFileSync(ROM_FILE);
    const rom = new DataView(b.buffer, b.byteOffset, b.length);
    const chip = new Chip();
    expect(chip.reg(REG.sp)).toEqual(rom.getUint32(0, true));
    expect(chip.reg(REG.pc)).toEqual(rom.getUint32(4, true) & ~1);
  });

  describe('IO Register Writes', () => {
    it('should replicate 8-bit values four times', () => {
      const chip = peripheralChip();
      chip.write(SCRATCH0 + 3, 0x534 & 0xff, 1);
      expect(chip.read(SCRATCH0)).toEqual(0x34343434);
    });

    it('should replicate 16-bit values twice', () => {
      const chip = peripheralChip();
      chip.write(SCRATCH0 + 2, 0x12345678 & 0xffff, 2);
      expect(chip.read(SCRATCH0)).toEqual(0x56785678);
    });

    it('should support atomic I/O register write addresses', () => {
      const chip = peripheralChip();
      chip.write(SCRATCH0, 0xff);
      chip.write(SCRATCH0 | ATOMIC_XOR, 0x0f);
      expect(chip.read(SCRATCH0)).toEqual(0xf0);
    });
  });

  describe('Memory access bounds', () => {
    // rp2040js models 16 MB of flash; bredbord's Pico has 2 MB. Flash is written as a loader does, read over the bus.
    const regions = [
      { name: 'SRAM', end: 0x20042000 },
      { name: 'flash', end: 0x10200000 },
      { name: 'USB DPRAM', end: 0x50101000 },
    ];

    it.each(regions)('should access the last word of $name', ({ end }) => {
      const chip = peripheralChip();
      chip.write(end - 4, 0x12345678);
      expect(chip.read(end - 4)).toEqual(0x12345678);
      expect(chip.read(end - 2, 2)).toEqual(0x1234);
    });

    it.each(regions)('should not throw on accesses running past the end of $name', ({ end }) => {
      const chip = peripheralChip();
      for (let address = end - 3; address < end + 8; address++) {
        expect(() => chip.read(address, 2)).not.toThrow();
        expect(() => chip.write(address, 0, 2)).not.toThrow();
        expect(() => chip.read(address, 4)).not.toThrow();
        expect(() => chip.write(address, 0, 4)).not.toThrow();
      }
    });
  });

  describe('exceptionEntry and exceptionReturn', () => {
    // Interrupts made pending through NVIC_ISPR and enabled through NVIC_ISER, as the core's own code would.
    function setup(irq: number, handler: number) {
      const chip = new Chip();
      chip.setReg(REG.sp, 0x20004000);
      chip.setReg(REG.pc, 0x10004001);
      chip.write(VTOR, 0x10000000);
      chip.write(0x10000000 + (16 + irq) * 4, handler | 1);
      chip.write(NVIC_ISER, 1 << irq);
      return chip;
    }

    it('should execute an exception handler and return from it correctly', () => {
      const H = 0x10000100;
      const chip = setup(1, H);
      chip.setReg(r0, 0x44);
      chip.write(H, opcodeMOVS(r0, 0x55), 2);
      chip.write(H + 2, opcodeBX(lr), 2);
      chip.write(NVIC_ISPR, 1 << 1);
      chip.step(); // MOVS r0, 0x55
      expect(chip.reg(REG.xPSR) & 0x3f).toEqual(17);
      expect(chip.reg(REG.pc)).toEqual(H + 2);
      expect(chip.reg(r0)).toEqual(0x55);
      chip.step(); // BX lr
      expect(chip.reg(REG.pc)).toEqual(0x10004000);
      expect(chip.reg(r0)).toEqual(0x44);
      expect(chip.reg(REG.xPSR) & 0x3f).toEqual(0);
    });

    it('should return correctly from exception with POP {lr}', () => {
      const H = 0x10000100;
      const chip = setup(1, H);
      chip.setReg(r4, 105);
      chip.write(H, opcodePUSH(true, 0b01110000), 2);
      chip.write(H + 2, opcodeMOVS(r4, 42), 2);
      chip.write(H + 4, opcodePOP(true, 0b01110000), 2);
      chip.write(NVIC_ISPR, 1 << 1);
      chip.step();
      expect(chip.reg(REG.xPSR) & 0x3f).toEqual(17);
      expect(chip.reg(REG.pc)).toEqual(H + 2);
      chip.step();
      expect(chip.reg(r4)).toEqual(42);
      chip.step();
      expect(chip.reg(REG.pc)).toEqual(0x10004000);
      expect(chip.reg(r4)).toEqual(105);
      expect(chip.reg(REG.xPSR) & 0x3f).toEqual(0);
    });

    it('should clear the pending interrupt flag in exceptionEntry() for user IRQs (> 25)', () => {
      const H = 0x10003100;
      const chip = setup(31, H);
      chip.write(H, opcodeNOP(), 2);
      chip.write(NVIC_ISPR, 1 << 31);
      expect(chip.read(NVIC_ISPR)).toEqual((1 << 31) >>> 0);
      chip.step();
      expect(chip.reg(REG.xPSR) & 0x3f).toEqual(16 + 31);
      expect(chip.read(NVIC_ISPR)).toEqual(0);
    });
  });

  describe('NVIC registers', () => {
    it('writing to NVIC_ISPR should set the corresponding pending interrupt bits', () => {
      const chip = peripheralChip();
      chip.write(NVIC_ISPR, 0x1);
      chip.write(NVIC_ISPR, 0x10);
      expect(chip.read(NVIC_ISPR)).toBe(0x11);
    });

    it('writing to NVIC_ICPR should clear corresponding pending interrupt bits', () => {
      // ARMv6-M: every bit written clears. rp2040js keeps bits 0-3 set because its test sets pendingInterrupts
      // directly, as if those lines were still asserted; the next test covers a line that really is.
      const chip = peripheralChip();
      chip.write(NVIC_ISPR, 0xff00000f);
      chip.write(NVIC_ICPR, 0x1000000f);
      expect(chip.read(NVIC_ISPR)).toBe(0xef000000);
    });

    it('a line still asserted stays pending through NVIC_ICPR (level-sensitive IRQs)', () => {
      const chip = peripheralChip();
      chip.write(TIMER_INTF, 1); // forces TIMER_IRQ_0 (IRQ 0)
      expect(chip.read(NVIC_ISPR) & 1).toBe(1);
      chip.write(NVIC_ICPR, 1);
      expect(chip.read(NVIC_ISPR) & 1).toBe(1);
      chip.write(TIMER_INTF, 0);
      chip.write(NVIC_ICPR, 1);
      expect(chip.read(NVIC_ISPR) & 1).toBe(0);
    });

    it('writing to NVIC_ISER should set the corresponding enabled interrupt bits', () => {
      const chip = peripheralChip();
      chip.write(NVIC_ISER, 0x1);
      chip.write(NVIC_ISER, 0x10);
      expect(chip.read(NVIC_ISER)).toBe(0x11);
    });

    it('writing to NVIC_ICER should clear corresponding enabled interrupt bits', () => {
      const chip = peripheralChip();
      chip.write(NVIC_ISER, 0xff);
      chip.write(NVIC_ICER, 0x10);
      expect(chip.read(NVIC_ISER)).toBe(0xef);
    });

    it('reading from NVIC_ISER/NVIC_ICER should return the current enabled interrupt bits', () => {
      const chip = peripheralChip();
      chip.write(NVIC_ISER, 0x1);
      expect(chip.read(NVIC_ISER)).toEqual(0x1);
      expect(chip.read(NVIC_ICER)).toEqual(0x1);
    });

    it('reading from NVIC_ISPR/NVIC_ICPR should return the current pending interrupt bits', () => {
      const chip = peripheralChip();
      chip.write(NVIC_ISPR, 0x2);
      expect(chip.read(NVIC_ISPR)).toEqual(0x2);
      expect(chip.read(NVIC_ICPR)).toEqual(0x2);
    });

    it('should update the interrupt levels correctly when writing to NVIC_IPR3', () => {
      // rp2040js checks its interruptPriorities arrays; here the read-back and the order interrupts are taken in.
      const chip = new Chip();
      chip.write(0xe000e40c, 0x00800000); // IRQ 14 at priority 2
      expect(chip.read(0xe000e40c)).toEqual(0x00800000);
      chip.setReg(REG.sp, 0x20004000);
      chip.setReg(REG.pc, 0x20000000);
      chip.write(VTOR, 0x20001000);
      for (const irq of [13, 14]) chip.write(0x20001000 + (16 + irq) * 4, (0x20002000 + irq * 16) | 1);
      chip.write(NVIC_ISER, (1 << 13) | (1 << 14));
      chip.write(NVIC_ISPR, (1 << 13) | (1 << 14));
      chip.step();
      expect(chip.reg(REG.xPSR) & 0x3f).toEqual(16 + 13); // priority 0 goes first
    });

    it('should return the correct interrupt priorities when reading from NVIC_IPR5', () => {
      // Only bits [7:6] of each priority field exist on the M0+ (RP2040 datasheet, NVIC_IPR5).
      const chip = peripheralChip();
      chip.write(0xe000e414, 0xc0c08040);
      expect(chip.read(0xe000e414)).toEqual(0xc0c08040);
      chip.write(0xe000e414, 0xffffffff);
      expect(chip.read(0xe000e414)).toEqual(0xc0c0c0c0);
    });
  });
});

describe('UDF (rp2040js: a breakpoint for its gdb server; ARMv6-M: UNDEFINED, so a HardFault)', () => {
  function hardFaultAfter(write: (chip: Chip) => void) {
    const chip = new Chip();
    chip.setReg(REG.sp, 0x20004000);
    chip.setReg(REG.pc, 0x20000000);
    chip.write(VTOR, 0x20001000);
    chip.write(0x20001000 + 3 * 4, 0x20002001);
    write(chip);
    chip.step();
    return chip;
  }
  it('should take a HardFault on `udf 1`', () => {
    const chip = hardFaultAfter((c) => c.write(0x20000000, opcodeUDF(0x1), 2));
    expect(chip.reg(REG.xPSR) & 0x3f).toEqual(3);
    expect(chip.reg(REG.pc)).toEqual(0x20002000);
    expect(chip.read(0x20004000 - 32 + 24)).toEqual(0x20000000); // stacked return address: the udf itself
  });
  it('should take a HardFault on `udf.w #0` (T2 encoding)', () => {
    const chip = hardFaultAfter((c) => c.write(0x20000000, opcodeUDF2(0), 4));
    expect(chip.reg(REG.xPSR) & 0x3f).toEqual(3);
    expect(chip.reg(REG.pc)).toEqual(0x20002000);
  });
});
