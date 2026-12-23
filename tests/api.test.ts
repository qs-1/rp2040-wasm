// The JavaScript around the core: what it takes, what it refuses and how it says so, and what it tells of a program.
import { readFileSync } from 'node:fs';
import { beforeAll, describe, expect, it } from 'vitest';
import { RP2040, uf2Blocks } from '../src/index.mjs';

const [FLASH, SRAM] = [0x10000000, 0x20000000];

/** A .uf2 that puts `code` (halfwords) at `address`. */
function uf2(code: number[], address = SRAM, { family = 0xe48bff56, blocks = 1, flags = 0x2000 } = {}): Uint8Array {
  const file = Buffer.alloc(512);
  [0x0a324655, 0x9e5d5157, flags, address, 256, 0, blocks, family].forEach((v, i) => file.writeUInt32LE(v, 4 * i));
  code.forEach((h, i) => file.writeUInt16LE(h, 32 + 2 * i));
  file.writeUInt32LE(0x0ab16f30, 508);
  return file;
}
let chip: RP2040;
beforeAll(async () => {
  chip = await RP2040.create();
});

describe('loadUf2', () => {
  it('starts a program made to run from RAM, and leaves the flash alone', () => {
    chip.flash[0] = 0x5a;
    // mov r4, pc; mov r5, sp; adds r0, #1; b .-2
    const got = chip.loadUf2(uf2([0x467c, 0x466d, 0x3001, 0xe7fd]));
    expect(got).toBe(1);
    chip.run(20_000);
    expect(chip.reg(0, 4)).toBe(SRAM + 4);
    expect(chip.reg(0, 5)).toBe(0x20042000);
    expect(chip.flash[0]).toBe(0x5a);
    expect(chip.status()).toBe('running');
    expect(chip.fault).toBe(null);
  });

  it('takes an ArrayBuffer or any view of one', () => {
    const file = uf2([0xe7fe], FLASH);
    const buffer = new Uint8Array(file).buffer;
    expect(chip.loadUf2(buffer)).toBe(1);
    expect(chip.loadUf2(new DataView(buffer))).toBe(1);
    expect(uf2Blocks(buffer)[0].address).toBe(FLASH);
    expect(() => chip.loadUf2('blink.uf2' as never)).toThrow('a Uint8Array or an ArrayBuffer');
  });

  it('says what is wrong with a file, and leaves the flash as it was', () => {
    chip.loadUf2(uf2([0xe7fe], FLASH));
    const wrong = (file: Uint8Array) => {
      let said = '';
      try {
        chip.loadUf2(file);
      } catch (e) {
        said = (e as Error).message;
      }
      expect(chip.flash[0]).toBe(0xfe);
      return said;
    };
    expect(wrong(new Uint8Array(1000))).toBe('not a .uf2 file');
    expect(wrong(uf2([0], FLASH, { family: 0xe48bff59 }))).toContain('RP2350 (Pico 2)');
    expect(wrong(uf2([0], FLASH, { blocks: 9 }))).toBe('this .uf2 is cut short: it has 1 of 9 blocks');
    expect(wrong(uf2([0], FLASH + 0x200000))).toContain("0x10200000, which isn't in the 2 MB flash");
    const micropython = readFileSync('tests/fixtures/micropython.uf2');
    expect(wrong(micropython.subarray(0, 512 * 100))).toContain('cut short');
  });
});

it('a program that crashes says why', () => {
  // movs r0, #1; ldr r1, [r0]: not a multiple of 4.
  chip.loadUf2(uf2([0x2001, 0x6801]));
  chip.run(20_000);
  expect(chip.fault).toEqual({ count: expect.any(Number), core: 0, pc: SRAM + 2, address: 1, why: 'unaligned access' });
  chip.reset();
  expect(chip.fault).toBe(null);
});

it('tells a core that waits from one that is halted', () => {
  chip.loadUf2(uf2([0xb672, 0xbf30, 0xe7fd])); // cpsid i; wfi; b .-2
  chip.run(20_000);
  expect(chip.status(0)).toBe('waiting');
  chip.loadUf2(uf2([0xbe00])); // bkpt
  chip.run(20_000);
  expect(chip.status(0)).toBe('halted');
});

it('refuses times and voltages that are not numbers, instead of running for ever', () => {
  for (const v of [undefined, NaN, Infinity] as number[]) {
    expect(() => chip.run(v)).toThrow(TypeError);
    expect(() => chip.runCycles(v)).toThrow(TypeError);
    expect(() => chip.at(v, () => {})).toThrow(TypeError);
    expect(() => chip.adc(0, v)).toThrow(TypeError);
    expect(() => (chip.cpuSpeed = v)).toThrow(TypeError);
  }
  expect(() => chip.adc(26 as never, 1)).toThrow(RangeError);
});
