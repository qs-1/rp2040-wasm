// One CPU-bound loop in SRAM (adds, eors, shifts, a store, a load, a multiply, a branch: 9 instructions), run on
// this core interpreted and with the JIT, and on rp2040js (from tests/rp2040js, after npm test has fetched it;
// its classes need its own tsconfig, which the npm script passes).
//   npm run bench
import { existsSync, readFileSync } from 'node:fs';
import { RP2040 } from '../src/index.mjs';

const prog = [0x1840, 0x4041, 0x00ca, 0x1889, 0x6020, 0x6823, 0x434b, 0x3d01, 0xd1f6, 0xe7fe];
const PER = 9;
const N = 5_000_000;
const DONE = 0x20000012;
const rom = readFileSync('dist/bootrom-b2.bin');

async function ours(jit: boolean) {
  const chip = await RP2040.create({ rom, jit });
  chip.reset();
  chip.halt(1);
  prog.forEach((h, i) => chip.write(0x20000000 + 2 * i, h, 2));
  chip.setReg(0, 15, 0x20000000);
  chip.setReg(0, 4, 0x20001000);
  chip.setReg(0, 5, N);
  chip.setReg(0, 1, 1);
  const t = performance.now();
  while (chip.reg(0, 15) !== DONE) chip.runCycles(1_000_000);
  return { s: (performance.now() - t) / 1000, r0: chip.reg(0, 0) };
}

async function rp2040js() {
  const at = new URL('../tests/rp2040js/rp2040js/src/rp2040.ts', import.meta.url);
  if (!existsSync(at)) return null;
  const { RP2040: JS } = await import(at.href);
  const m = new JS();
  prog.forEach((h, i) => m.writeUint16(0x20000000 + 2 * i, h));
  const c = m.core;
  c.PC = 0x20000000;
  c.registers[4] = 0x20001000;
  c.registers[5] = N;
  c.registers[1] = 1;
  const t = performance.now();
  while (c.PC !== DONE) c.executeInstruction();
  return { s: (performance.now() - t) / 1000, r0: c.registers[0] >>> 0 };
}

const rows: [string, { s: number; r0: number } | null][] = [
  ['interpreter', await ours(false)],
  ['JIT', await ours(true)],
  ['rp2040js', await rp2040js()],
];
const r0 = rows[0][1]!.r0;
for (const [name, r] of rows) {
  if (!r) console.log(`${name.padEnd(12)} (run npm test first to fetch it)`);
  else console.log(`${name.padEnd(12)} ${((N * PER) / r.s / 1e6).toFixed(0).padStart(4)} MIPS${r.r0 === r0 ? '' : '  WRONG RESULT'}`);
}
