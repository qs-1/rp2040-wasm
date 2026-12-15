// Differential test: compiled blocks vs the interpreter on random Thumb blocks.
import { readFileSync } from 'node:fs';
import { pathToFileURL } from 'node:url';
const [wasmPath, jitPath, N = '3000'] = process.argv.slice(2);
const { createJit } = await import(pathToFileURL(jitPath).href);
const bytes = readFileSync(wasmPath);
const mk = async () => (await WebAssembly.instantiate(bytes, {})).instance;
const A = await mk(),
  B = await mk();
const xa = A.exports,
  xb = B.exports;
xa.rp_reset();
xb.rp_reset();
const jit = createJit(B);
xb.rp_jit_enable(0);
let seed = 99;
const rnd = () => {
  seed ^= seed << 13;
  seed ^= seed >>> 17;
  seed ^= seed << 5;
  return seed >>> 0;
};
const pick = (a) => a[rnd() % a.length];
const PC0 = 0x20000100,
  DATA = 0x20002000;
const d3 = () => rnd() % 6; // destinations r0..r5; r6 = small offset, r7 = base
const any = () => rnd() % 8;
const gens = [
  () => ((rnd() % 3) << 11) | ((rnd() % 32) << 6) | (any() << 3) | d3(), // shifts imm
  () => 0x1800 | ((rnd() % 4) << 9) | (any() << 6) | (any() << 3) | d3(), // add/sub reg/imm3
  () => 0x2000 | ((rnd() % 4) << 11) | (d3() << 8) | (rnd() & 0xff), // mov/cmp/add/sub imm8
  () => {
    const o = rnd() % 16;
    return 0x4000 | (o << 6) | (any() << 3) | (o === 8 || o === 10 || o === 11 ? any() : d3());
  }, // ALU
  () => 0x4400 | ((rnd() % 2) << 8) | (rnd() % 2 ? 0x80 : 0) | (rnd() % 2 ? 0x40 : 0) | ((rnd() % 7) << 3) | d3(), // add/cmp hi (no pc/sp dest)
  () => 0x4600 | ((rnd() % 7) << 3) | d3(), // mov hi -> low
  () => 0x5000 | ((rnd() % 8) << 9) | (6 << 6) | (7 << 3) | d3(), // ld/st [r7, r6]
  () => 0x6000 | ((rnd() % 4) << 11) | ((rnd() % 16) << 6) | (7 << 3) | d3(), // ld/st imm
  () => 0x8000 | ((rnd() % 2) << 11) | ((rnd() % 16) << 6) | (7 << 3) | d3(), // ldrh/strh imm
  () => 0x9000 | ((rnd() % 2) << 11) | (d3() << 8) | (rnd() % 32), // sp relative
  () => 0xa000 | ((rnd() % 2) << 11) | (d3() << 8) | (rnd() & 0xff), // adr / add sp
  () => pick([0xb000 | (rnd() % 16), 0xb080 | (rnd() % 16)]), // add/sub sp
  () => 0xb200 | ((rnd() % 4) << 6) | (any() << 3) | d3(), // extend
  () => 0xba00 | (pick([0, 1, 3]) << 6) | (any() << 3) | d3(), // rev
  () => 0xb400 | (rnd() & 0x3f) | (rnd() % 2 ? 0x100 : 0) | 1, // push
  () => 0xbc00 | (rnd() & 0x3f) | 1, // pop (no pc)
  () => 0xc000 | (7 << 8) | (rnd() & 0x3f) | 1, // stm r7!
  () => 0xc800 | (7 << 8) | (rnd() & 0x3f) | 1, // ldm r7!
];
let fails = 0;
for (let t = 0; t < Number(N); t++) {
  const k = 2 + (rnd() % 14);
  const hs = [];
  for (let i = 0; i < k; i++) hs.push(pick(gens)());
  const endKind = rnd() % 4; // 0 fall into bkpt, 1 b forward, 2 bcond forward, 3 bcond loop
  if (endKind === 1) hs.push(0xe000 | 1);
  if (endKind === 2) hs.push(0xd000 | ((rnd() % 14) << 8) | 1);
  if (endKind === 3) {
    hs.splice(0, 0, 0x3d01);
    /* subs r5,#1 */ hs.push(0xd100 | (-(hs.length + 1) & 0xff));
  }
  hs.push(0xbe00, 0xbe00, 0xbe00);
  const regs = [];
  for (let i = 0; i < 8; i++) regs.push(rnd());
  regs[6] = (rnd() % 16) * 4;
  regs[7] = DATA + 0x200 + (rnd() % 16) * 4;
  if (endKind === 3) regs[5] = 1 + (rnd() % 20);
  const data = new Uint8Array(0x1000);
  for (let i = 0; i < data.length; i++) data[i] = rnd();
  const flags =
    ([0, 1, 2, 3, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15].map((v) => v << 28)[rnd() % 15] & ~0xc0000000) |
    ((rnd() % 3) << 30);
  const outs = [];
  for (const [inst, x, useJit] of [
    [A, xa, false],
    [B, xb, true],
  ]) {
    const m = new Uint8Array(x.memory.buffer, x.rp_sram(), 0x42000);
    m.fill(0, 0, 0x2000);
    hs.forEach((h, i) => {
      m[0x100 + 2 * i] = h & 0xff;
      m[0x101 + 2 * i] = h >> 8;
    });
    m.set(data, DATA - 0x20000000);
    for (let i = 0; i < 8; i++) x.rp_test_set_reg(i, regs[i]);
    for (let i = 8; i < 13; i++) x.rp_test_set_reg(i, 0x1000 * i);
    x.rp_test_set_reg(13, DATA + 0x800);
    x.rp_test_set_reg(14, 0x10000001);
    x.rp_test_set_pc(PC0);
    x.rp_test_set_flags((flags & 0xc0000000) === 0xc0000000 ? flags & ~0x80000000 : flags);
    // drop decode cache, then (B) compile the block at PC0
    x.rp_test_flush();
    const c0 = x.rp_test_cycles();
    if (useJit) {
      const { list, end } = jit.scan(PC0);
      const body = jit.genBlock(PC0, list, end);
      const mod = new WebAssembly.Module(jit.buildModule([body]));
      const fi = new WebAssembly.Instance(mod, jit.imports);
      const tbl = x.__indirect_function_table;
      const idx = tbl.grow(1);
      tbl.set(idx, fi.exports.f0);
      x.rp_jit_install(PC0, idx, end);
    }
    x.rp_test_run(2000);
    const st = x.rp_core_state(0);
    const r = [];
    for (let i = 0; i < 15; i++) r.push(x.rp_core_reg(0, i) >>> 0);
    const mm = new Uint8Array(x.memory.buffer, x.rp_sram() + (DATA - 0x20000000), 0x1000).slice();
    outs.push({
      r,
      pc: x.rp_core_pc(0) >>> 0,
      f: x.rp_test_flags() >>> 0,
      cyc: (x.rp_test_cycles() - c0) >>> 0,
      st,
      mm,
    });
  }
  const [a, b] = outs;
  const diffs = [];
  for (let i = 0; i < 15; i++)
    if (a.r[i] !== b.r[i]) diffs.push(`r${i} ${a.r[i].toString(16)} vs ${b.r[i].toString(16)}`);
  if (a.cyc !== b.cyc) diffs.push(`cycles ${a.cyc} vs ${b.cyc}`);
  if (a.st !== b.st) diffs.push(`state ${a.st.toString(16)} vs ${b.st.toString(16)}`);
  if (a.pc !== b.pc) diffs.push(`pc ${a.pc.toString(16)} vs ${b.pc.toString(16)}`);
  if (a.f !== b.f) diffs.push(`flags ${(a.f >>> 28).toString(2)} vs ${(b.f >>> 28).toString(2)}`);
  for (let i = 0; i < a.mm.length; i++)
    if (a.mm[i] !== b.mm[i]) {
      diffs.push(`mem +${i.toString(16)}`);
      break;
    }
  if (diffs.length) {
    if (fails++ < 8)
      console.log(
        `FAIL end=${endKind} [${hs
          .slice(0, -3)
          .map((h) => h.toString(16))
          .join(' ')}]: ${diffs.join(', ')}`,
      );
  }
}
console.log(`${N} blocks, ${fails} mismatches`);
