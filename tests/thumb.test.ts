// Every 16-bit instruction encoding, and the 32-bit ones, one step at a time on registers of every kind, against the
// manual's own description of them (armv6m.ts): registers, flags, memory, faults and what's stacked for them.
import { expect, it } from 'vitest';
import { execute, Fault, Skip, type State } from './armv6m.js';
import { Chip, REG } from './rp2040js/chip.js';

const [CODE, VECTORS, DATA, SIZE] = [0x20000200, 0x20000000, 0x20002000, 0x800];
const HANDLER = 0x20001000;
const PER_ENCODING = process.env.PICO_JIT === '1' ? 1 : 6;

let seed = 1;
const rnd = () => {
  seed ^= seed << 13;
  seed ^= seed >>> 17;
  seed ^= seed << 5;
  return seed >>> 0;
};
const pick = <T>(a: T[]): T => a[rnd() % a.length];
/** What registers hold: any number, small ones, the corners, places in memory, aligned or not, and places with none. */
const value = () => {
  switch (rnd() % 8) {
    case 0: return rnd();
    case 1: return rnd() % 64;
    case 2: return pick([0, 1, 31, 32, 33, 0x7fffffff, 0x80000000, 0xffffffff, 0xfffffffe, 255, 256]);
    case 3: return DATA + 0x200 + (rnd() % 0x400);
    case 4: return pick([0x30000000, 0x60000000, 0x20042000, 0x1f000000]) + (rnd() & 0xffc);
    default: return DATA + 0x200 + (rnd() & 0x3fc);
  }
};

it('every instruction does to registers, flags and memory what the architecture manual says, in the datasheet’s cycles', () => {
  const chip = new Chip();
  const { x } = chip;
  chip.halt(1);
  const sram = new Uint8Array(x.memory.buffer, x.rp_sram(), 0x42000);
  const real = Buffer.from(sram.buffer, sram.byteOffset + (DATA - 0x20000000), SIZE);
  const mine = Buffer.alloc(SIZE);
  for (let i = 0; i < SIZE; i++) mine[i] = real[i] = rnd();
  for (let i = 0; i < 48; i++) {
    chip.write(VECTORS + 4 * i, HANDLER + 1 + 4 * i);
    chip.write(HANDLER + 4 * i, 0x4770, 2); // bx lr
  }
  chip.write(0xe000ed08, VECTORS); // VTOR
  const mapped = (a: number) => a >= DATA && a < DATA + SIZE;
  const missing = (a: number) =>
    (a >= 0x20042000 && a < 0x21000000) || (a >= 0x30000000 && a < 0x40000000) || (a >= 0x60000000 && a < 0xd0000000) ||
    (a >= 0x1f000000 && a < 0x20000000);
  const at = (a: number, size: number) => {
    if (a % size || missing(a)) throw new Fault();
    if (a >= CODE && a < CODE + code.length) return -1;
    if (!mapped(a) || !mapped(a + size - 1)) throw new Skip();
    return a - DATA;
  };
  // The code: nops, but for the instruction. Written through the bus, so what was decoded there is forgotten.
  const code = Buffer.alloc(1040);
  const put = (a: number, v: number) => {
    code.writeUInt16LE(v, a - CODE);
    chip.write(a, v, 2);
  };
  for (let i = 0; i < code.length; i += 2) put(CODE + i, 0xbf00);
  const memory = {
    read(a: number, size: 1 | 2 | 4) {
      const o = at(a, size);
      return o < 0 ? code.readUIntLE(a - CODE, size) : mine.readUIntLE(o, size);
    },
    write(a: number, size: 1 | 2 | 4, v: number) {
      const o = at(a, size);
      if (o < 0) throw new Skip();
      mine.writeUIntLE(v, o, size);
    },
    singleCycle: () => false,
  };
  const wrong: string[] = [];
  let compared = 0;
  let faulted = 0;
  for (let h = 0; h < 0x10000; h++)
    for (let t = 0; t < PER_ENCODING; t++) {
      const h2 = h >>> 11 === 0b11110 ? pick([0xf800 | rnd(), 0xd000 | rnd(), rnd()]) & 0xffff : 0xbf00;
      const s: State = {
        r: Array.from({ length: 16 }, value),
        n: !!(rnd() & 1), z: false, c: !!(rnd() & 1), v: !!(rnd() & 1),
      };
      s.z = !s.n && !!(rnd() & 1);
      s.r[13] = DATA + 0x200 + (rnd() & 0x3fc);
      s.r[14] = (s.r[14] | 1) >>> 0;
      s.r[15] = CODE + 2 * (rnd() & 1);
      const before = { ...s, r: [...s.r] };
      put(CODE, 0xbf00);
      put(CODE + 4, 0xbf00);
      put(s.r[15], h);
      put(s.r[15] + 2, h2);
      const saved = Buffer.from(mine);
      let fault = false;
      let cycles = 0;
      try {
        cycles = execute(s, memory, h, h2);
      } catch (e) {
        if (e instanceof Skip) {
          saved.copy(mine);
          continue;
        }
        if (!(e instanceof Fault)) throw e;
        fault = true;
        // Registers as they were, and the exception entry for a HardFault (B1.5.6).
        s.r = [...before.r];
        Object.assign(s, { n: before.n, z: before.z, c: before.c, v: before.v });
        const sp = (s.r[13] - 32) & ~7;
        const xpsr = (s.n ? 1 << 31 : 0) | (s.z ? 1 << 30 : 0) | (s.c ? 1 << 29 : 0) | (s.v ? 1 << 28 : 0);
        const frame = [s.r[0], s.r[1], s.r[2], s.r[3], s.r[12], s.r[14], s.r[15], xpsr | (1 << 24) | ((s.r[13] & 4) << 7)];
        frame.forEach((v, i) => mine.writeUInt32LE(v >>> 0, sp - DATA + 4 * i));
        s.r[13] = sp;
        s.r[14] = 0xfffffff9;
        s.r[15] = HANDLER + 12;
      }
      for (let i = 0; i < 16; i++) chip.setReg(i, before.r[i]);
      const flags = (q: State) => ((q.n ? 8 : 0) | (q.z ? 4 : 0) | (q.c ? 2 : 0) | (q.v ? 1 : 0)) >>> 0;
      x.rp_dbg_set(0, REG.xPSR, (flags(before) << 28) >>> 0);
      x.rp_dbg_halt(0, 0);
      const from = x.rp_test_cycles();
      chip.step();
      const took = (x.rp_test_cycles() - from) >>> 0;
      compared++;
      if (fault) faulted++;
      const bad: string[] = [];
      for (let i = 0; i < 16; i++)
        if (chip.reg(i) !== s.r[i]) bad.push(`r${i} ${chip.reg(i).toString(16)}, not ${s.r[i].toString(16)}`);
      const psr = chip.reg(REG.xPSR);
      if (psr >>> 28 !== flags(s)) bad.push(`flags ${(psr >>> 28).toString(2)}, not ${flags(s).toString(2)}`);
      if ((psr & 0x3f) !== (fault ? 3 : 0)) bad.push(`exception ${psr & 0x3f}`);
      if (!fault && took !== cycles) bad.push(`${took} cycles, not ${cycles}`);
      if (!real.equals(mine)) {
        bad.push('memory');
        mine.copy(real);
      }
      if (bad.length) wrong.push(`${h.toString(16)}${fault ? ' (should fault)' : ''}: ${bad.join('; ')}`);
      if (psr & 0x3f) chip.step(); // back from the handler
    }
  expect(wrong.slice(0, 10)).toEqual([]);
  expect(compared - faulted).toBeGreaterThan(40_000 * PER_ENCODING);
  expect(faulted).toBeGreaterThan(10_000 * PER_ENCODING);
});

it('times the single-cycle port, a loop and an interrupt as the datasheet does', () => {
  const chip = new Chip();
  const { x } = chip;
  chip.halt(1);
  const cycles = (ops: number[], r: Record<number, number> = {}, steps = ops.length) => {
    ops.forEach((h, i) => chip.write(CODE + 2 * i, h, 2));
    for (const [i, v] of Object.entries(r)) chip.setReg(+i, v);
    chip.setReg(15, CODE);
    chip.setReg(13, DATA);
    const from = x.rp_test_cycles();
    for (let i = 0; i < steps; i++) chip.step();
    return (x.rp_test_cycles() - from) >>> 0;
  };
  const SIO = 0xd0000000;
  expect(cycles([0x6801], { 0: SIO })).toBe(1); // ldr r1, [r0]
  expect(cycles([0x6101], { 0: SIO, 1: 0 })).toBe(1); // str r1, [r0, #16]
  expect(cycles([0x6801], { 0: 0x40054028 })).toBe(2); // a peripheral
  expect(cycles([0xe000 | 0x7fe], {}, 3)).toBe(6); // b .
  expect(cycles([0x3801, 0xd2fd], { 0: 9 }, 20)).toBe(9 * 3 + 2); // subs r0, #1; bcs .-2: the SDK's delay loop
  // an SVC: its own cycle, and 15 to the handler's first instruction
  chip.write(VECTORS + 4 * 11, HANDLER + 1);
  chip.write(HANDLER, 0xbf00, 2);
  chip.write(0xe000ed08, VECTORS);
  expect(cycles([0xdf00])).toBe(16);
});
