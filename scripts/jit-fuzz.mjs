// Differential test: compiled code vs the interpreter, on random Thumb blocks, then on whole random programs in flash,
// run for long enough that their blocks are made into traces, and then on programs in RAM and in flash that change their
// own code and fault as they go, with interrupts coming at any moment.
import { readFileSync } from 'node:fs';
import { pathToFileURL } from 'node:url';
const [wasmPath, jitPath, N = '3000', SEED = '99'] = process.argv.slice(2);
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
let seed = Number(SEED);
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

// ---- programs: an outer loop of blocks that skip, branch, call and loop, some reaching a peripheral's registers
// r0-r3 are worked with, r4 counts inner loops and r5 the outer one; r6 is a small offset, r7 a base that moves.
// r8 is where sp and r9 where r7 go back to each time round, r10 the peripheral and r11 a random number.
const PLACE = 0x2000, // each has its own, for a block is only compiled once it's hot
  SCRATCH = 0x4005800c; // the watchdog's scratch registers
const lo = () => rnd() % 4;
const simple = [
  () => ((rnd() % 3) << 11) | ((rnd() % 32) << 6) | (any() << 3) | lo(),
  () => 0x1800 | ((rnd() % 4) << 9) | (any() << 6) | (any() << 3) | lo(),
  () => 0x2000 | ((rnd() % 4) << 11) | (lo() << 8) | (rnd() & 0xff),
  () => 0x4000 | ((rnd() % 16) << 6) | (any() << 3) | lo(),
  () => 0x4400 | ((rnd() % 2) << 8) | 0x40 | ((rnd() % 5) << 3) | lo(),
  () => 0x5000 | ((rnd() % 8) << 9) | (6 << 6) | (7 << 3) | lo(),
  () => 0x6000 | ((rnd() % 4) << 11) | ((rnd() % 8) << 6) | (7 << 3) | lo(),
  () => 0x8000 | ((rnd() % 2) << 11) | ((rnd() % 16) << 6) | (7 << 3) | lo(),
  () => 0xb200 | ((rnd() % 4) << 6) | (any() << 3) | lo(),
  () => 0xba00 | (pick([0, 1, 3]) << 6) | (any() << 3) | lo(),
  () => 0x4800 | (lo() << 8) | (rnd() % 16), // ldr from the code
  () => 0x9800 | (lo() << 8) | (rnd() % 16), // ldr from the stack
];
// and what moves sp and r7, outside functions only
const moving = [
  () => 0x9000 | (lo() << 8) | (rnd() % 16),
  () => 0xb400 | (rnd() & 0x10f) | 1,
  () => pick([0xc700, 0xcf00]) | (rnd() & 0xf) | 1,
  () => 0xbc00 | (rnd() & 0xf) | 1,
  () => pick([0xb000, 0xb080]) | (rnd() % 8),
];
const MOV_R7 = { data: 0x464f, peripheral: 0x4657, nowhere: 0x4667 };
function program({ interrupted = false, patches = false, faults = false } = {}) {
  // Where exceptions come, sp only moves by PUSH: what's below it is theirs to write on.
  const outside = [...simple, ...(interrupted ? moving.slice(0, 3) : moving)];
  const code = [];
  const fix = []; // branches still to be filled in: { at, op, to } with `to` a label
  const labels = new Map();
  const some = (n, from) => {
    for (let i = 0; i < n; i++) code.push(pick(from)());
  };
  // flags that go one way more or less often
  const chance = () => {
    code.push(0x4658); // mov r0, r11
    if (rnd() % 2)
      code.push((1 + (rnd() % 30)) << 6); // lsls r0, #k
    else code.push(0x0800 | (27 << 6), 0x2800 | (rnd() % 33)); // lsrs r0, #27; cmp r0, #n
  };
  const cond = () => 0xd000 | ((rnd() % 14) << 8);
  const branch = (op, to) => {
    fix.push({ at: code.length, op, to });
    code.push(0);
    if (op === 'bl') code.push(0);
  };
  let names = 0;
  const part = (from, deep) => {
    some(rnd() % 6, from);
    const kind = rnd() % 8;
    if (patches && rnd() % 3 === 0) {
      // The number in a MOVS further on, in this block or the next, is changed now and then to what's in a register.
      const not = `over${names++}`;
      if (rnd() % 2) chance();
      branch(cond(), not);
      const adr = code.length;
      code.push(0, 0x7038 | lo()); // adr r7, target; strb lo, [r7]
      labels.set(not, code.length);
      some(rnd() % 6, simple.slice(0, 5));
      if (rnd() % 2) code.push(0xf3bf, 0x8f6f); // isb
      if (code.length % 2) code.push(0xbf00);
      code[adr] = 0xa700 | ((code.length - (((adr + 2) >> 1) << 1)) >> 1);
      code.push(0x2000 | (lo() << 8) | (rnd() & 0xff), MOV_R7.data);
    } else if (faults && rnd() % 4 === 0) {
      // An access that faults, always or at times: r12 is an address with nothing at it, or not aligned.
      const always = rnd() % 3 === 0,
        not = `over${names++}`;
      if (!always) {
        chance();
        branch(cond(), not);
      }
      code.push(MOV_R7.nowhere);
      some(rnd() % 3, simple.slice(0, 5));
      code.push(
        pick([
          () => pick([0x6800, 0x6000, 0x8800, 0x8000]) | ((rnd() % 4) << 6) | (7 << 3) | lo(),
          () => pick([0xc700, 0xcf00]) | (1 + (rnd() & 0xf)),
          () => pick([0xde00, 0xb600]), // not an instruction
        ])(),
      );
      if (!always) labels.set(not, code.length);
      code.push(MOV_R7.data);
    } else if (kind < 3) {
      // a few instructions skipped at times
      if (rnd() % 4) chance();
      const over = `over${names++}`;
      branch(cond(), over);
      some(1 + (rnd() % (rnd() % 4 ? 4 : 12)), from);
      labels.set(over, code.length);
    } else if (kind === 3) {
      // one way or the other
      const other = `over${names++}`,
        join = `over${names++}`;
      chance();
      branch(cond(), other);
      some(1 + (rnd() % 5), from);
      branch(0xe000, join);
      labels.set(other, code.length);
      some(1 + (rnd() % 5), from);
      labels.set(join, code.length);
    } else if (kind === 4) {
      // a loop
      code.push(0x2400 | (1 + (rnd() % 6))); // movs r4, #n
      const top = code.length;
      some(1 + (rnd() % 4), simple);
      if (rnd() % 2) {
        const over = `over${names++}`;
        branch(cond(), over);
        some(1 + (rnd() % 3), simple);
        labels.set(over, code.length);
      }
      code.push(0x3c01); // subs r4, #1
      code.push(0xd100 | ((top - code.length - 2) & 0xff));
    } else if (kind === 5) {
      // r7 at a peripheral, always or at times
      const always = rnd() % 2,
        not = `over${names++}`;
      if (!always) {
        chance();
        branch(cond(), not);
      }
      code.push(MOV_R7.peripheral);
      labels.set(not, code.length);
      for (let i = 1 + (rnd() % 3); i > 0; i--) {
        code.push(0x6000 | ((rnd() % 4) << 11) | ((rnd() % 2) << 6) | (7 << 3) | lo());
        some(rnd() % 2, simple.slice(0, 5));
      }
      code.push(MOV_R7.data);
    } else if (kind === 6 && deep) branch('bl', `fn${rnd() % 3}`);
  };
  code.push(0x46c5, MOV_R7.data); // mov sp, r8
  code.push(
    0x4658,
    0x2100 | (rnd() & 0xff) | 5,
    0x0209,
    0x3100 | (rnd() & 0xff) | 3,
    0x4348,
    0x3000 | (rnd() & 0xff) | 1,
    0x4683,
  ); // r11 = r11 * a + b
  for (let i = 2 + (rnd() % 5); i > 0; i--) part(outside, true);
  code.push(0x3d01); // subs r5, #1
  branch(0xd000, 'out');
  branch(0xe000, 'top');
  labels.set('top', 0);
  labels.set('out', code.length);
  code.push(0xbe00, 0xbe00);
  for (let f = 0; f < 3; f++) {
    labels.set(`fn${f}`, code.length);
    const saves = rnd() % 2;
    if (saves) code.push(0xb500 | (rnd() & 0xc));
    const saved = code[code.length - 1] & 0xc;
    if (rnd() % 3 === 0) {
      // back early at times
      const stay = `over${names++}`;
      chance();
      branch(cond(), stay);
      code.push(saves ? 0xbd00 | saved : 0x4770);
      labels.set(stay, code.length);
    }
    for (let i = rnd() % 3; i > 0; i--) part(simple, false);
    some(1, simple);
    code.push(saves ? 0xbd00 | saved : 0x4770);
  }
  for (let i = 0; i < 20; i++) code.push(rnd() & 0xffff); // for what's read from the code
  for (const { at, op, to } of fix) {
    const off = labels.get(to) - at - 2;
    if (op === 'bl') {
      code[at] = 0xf000 | ((off >> 11) & 0x3ff) | (off < 0 ? 0x400 : 0);
      code[at + 1] = 0xf800 | (off & 0x7ff);
    } else code[at] = op === 0xe000 ? op | (off & 0x7ff) : op | (off & 0xff);
  }
  return code;
}
const M = Math.ceil(Number(N) / 10);
const CHIP = 100; // programs on each pair of chips
let wrong = 0,
  bad = 0,
  blocks = 0,
  traces = 0;
let plain, fast;
for (let t = 0; t < M; t++) {
  if (t % CHIP === 0) {
    plain = { x: (await mk()).exports };
    const inst = await mk();
    fast = { x: inst.exports };
    plain.x.rp_reset();
    fast.x.rp_reset();
    fast.jit = createJit(inst);
  }
  const at = PLACE * (1 + (t % CHIP)),
    pc0 = 0x10000000 + at;
  const code = program();
  const regs = Array.from({ length: 8 }, rnd);
  regs[5] = 3000 + (rnd() % 3000);
  regs[6] = (rnd() % 16) * 4;
  regs[7] = DATA + 0x200 + (rnd() % 16) * 4;
  const hi = [DATA + 0x800, regs[7], SCRATCH, rnd(), rnd()];
  const data = Uint8Array.from({ length: 0x1000 }, rnd);
  const chunks = 200 + (rnd() % 30000);
  const outs = [];
  for (const { x, jit } of [plain, fast]) {
    const bytes = new Uint8Array(new Uint16Array(code).buffer);
    new Uint8Array(x.memory.buffer, x.rp_flash() + at, bytes.length).set(bytes);
    x.rp_flash_changed(at, bytes.length);
    new Uint8Array(x.memory.buffer, x.rp_sram() + (DATA - 0x20000000), data.length).set(data);
    for (let i = 0; i < 2; i++) x.rp_dbg_write(0, SCRATCH + 4 * i, i, 4);
    regs.forEach((v, i) => x.rp_test_set_reg(i, v));
    hi.forEach((v, i) => x.rp_test_set_reg(8 + i, v));
    x.rp_test_set_pc(pc0);
    x.rp_test_set_flags(0);
    const c0 = x.rp_test_instr();
    for (let i = 0; i < 100000 && (x.rp_core_state(0) & 0xff) === 0; i++) {
      x.rp_test_run(chunks);
      jit?.pump();
    }
    const out = { instructions: (x.rp_test_instr() - c0) >>> 0, state: x.rp_core_state(0), pc: x.rp_core_pc(0) >>> 0 };
    out.flags = x.rp_test_flags() >>> 0;
    for (let i = 0; i < 15; i++) out[`r${i}`] = x.rp_core_reg(0, i) >>> 0;
    for (let i = 0; i < 2; i++) out[`scratch${i}`] = x.rp_dbg_read(0, SCRATCH + 4 * i, 4) >>> 0;
    const mem = new Uint32Array(x.memory.buffer, x.rp_sram() + (DATA - 0x20000000), 0x400);
    out.memory = mem.reduce((h, v) => (Math.imul(h, 31) + v) >>> 0, 0);
    outs.push(out);
  }
  const [a, b] = outs;
  if ((a.state & 0xff) === 0 || a.pc < pc0 || a.pc > pc0 + code.length * 2) bad++;
  const diffs = Object.keys(a).filter((k) => a[k] !== b[k]);
  if (diffs.length && wrong++ < 8)
    console.log(
      `FAIL program ${t}: ${diffs.map((k) => `${k} ${a[k].toString(16)} vs ${b[k].toString(16)}`).join(', ')}`,
    );
  if (t % CHIP === CHIP - 1 || t === M - 1) {
    blocks += fast.jit.stats.blocks;
    traces += fast.jit.stats.traces;
  }
}
console.log(`${M} programs (${blocks} blocks, ${traces} traces), ${wrong} mismatches`);

// ---- programs that change their code, fault and are interrupted. An interrupt can come at another moment in compiled
// code (at the end of a block, not in the middle), and must make no difference: SysTick's handler, and HardFault's, which
// goes on after what faulted, use the registers an exception saves and leave the flags anyhow.
const VECTORS = 0x20000000,
  RAMCODE = 0x20020000,
  COUNTS = 0x20001000;
const SYSTICK = [0x4a05, 0x6813, 0x3301, 0x6013, 0x2000, 0x43c1, 0x4249, 0x4770]; // ldr r2, =COUNTS; [r2]++; clobber; bx lr
const HARDFAULT = [0x9806, 0x3002, 0x9006, 0x4a02, 0x6853, 0x3301, 0x6053, 0x4770]; // stacked pc += 2; COUNTS[1]++; bx lr
let odd = 0,
  took = 0,
  faulted = 0,
  compiled = 0;
for (let t = 0; t < M; t++) {
  const inRam = t % 2 === 0;
  const code = program({ interrupted: true, patches: inRam, faults: t % 4 < 2 });
  const pc0 = inRam ? RAMCODE : 0x10000000 + PLACE;
  const regs = Array.from({ length: 8 }, rnd);
  regs[5] = 500 + (rnd() % 1500);
  regs[6] = (rnd() % 16) * 4;
  regs[7] = DATA + 0x200 + (rnd() % 16) * 4;
  const hi = [DATA + 0x800, regs[7], SCRATCH, rnd(), pick([0x30000000, 0x20042000, 0x1f000004, DATA + 1, DATA + 2])];
  const data = Uint8Array.from({ length: 0x1000 }, rnd);
  const every = pick([0, 37, 150, 1000, 5000]);
  const outs = [];
  for (const [useJit, tick] of [
    [false, 0],
    [false, every],
    [true, every],
  ]) {
    const inst = await mk(),
      x = inst.exports;
    x.rp_reset();
    x.rp_dbg_halt(1, 1);
    const jit = useJit ? createJit(inst) : null;
    const wr = (a, v, size = 4) => x.rp_dbg_write(0, a, v, size);
    const half = new Uint8Array(new Uint16Array(code).buffer);
    if (inRam) new Uint8Array(x.memory.buffer, x.rp_sram() + (pc0 - 0x20000000), half.length).set(half);
    else new Uint8Array(x.memory.buffer, x.rp_flash() + PLACE, half.length).set(half);
    if (!inRam) x.rp_flash_changed(PLACE, half.length);
    new Uint8Array(x.memory.buffer, x.rp_sram() + (DATA - 0x20000000), data.length).set(data);
    SYSTICK.forEach((h, i) => wr(0x20000200 + 2 * i, h, 2));
    HARDFAULT.forEach((h, i) => wr(0x20000300 + 2 * i, h, 2));
    wr(0x20000218, COUNTS);
    wr(0x20000310, COUNTS);
    wr(VECTORS + 4 * 15, 0x20000201);
    wr(VECTORS + 4 * 3, 0x20000301);
    wr(0xe000ed08, VECTORS);
    regs.forEach((v, i) => x.rp_test_set_reg(i, v));
    hi.forEach((v, i) => x.rp_test_set_reg(8 + i, v));
    x.rp_test_set_pc(pc0);
    x.rp_test_set_flags(0);
    x.rp_dbg_set(0, 19, 0);
    if (tick) {
      wr(0xe000e014, tick);
      wr(0xe000e018, 0);
      wr(0xe000e010, 7);
    }
    for (let i = 0; i < 4000 && (x.rp_core_state(0) & 0xff) === 0; i++) {
      x.rp_run(i < 100 ? 500 : 20000);
      jit?.pump();
    }
    const out = { state: x.rp_core_state(0), pc: x.rp_core_pc(0) >>> 0, flags: x.rp_test_flags() >>> 0 };
    for (let i = 0; i < 15; i++) out[`r${i}`] = x.rp_core_reg(0, i) >>> 0;
    const mem = new Uint8Array(x.memory.buffer, x.rp_sram(), 0x42000);
    const sum = (from, to) => mem.subarray(from - 0x20000000, to - 0x20000000).reduce((h, v) => (Math.imul(h, 31) + v) >>> 0, 0);
    // (Below the stack pointer, and only there, an exception leaves things.)
    const sp = out.r13;
    out.memory = sp > DATA && sp < DATA + 0x1000 ? sum(sp, DATA + 0x1000) + sum(DATA + 0x200, DATA + 0x400) : 0;
    out.code = inRam ? sum(pc0, pc0 + half.length) : 0;
    out.faults = x.rp_dbg_read(0, COUNTS + 4, 4);
    if (useJit) {
      took += x.rp_dbg_read(0, COUNTS, 4);
      faulted += out.faults;
      compiled += jit.stats.blocks + jit.stats.traces;
    }
    outs.push(out);
  }
  const [a] = outs;
  if ((a.state & 0xff) === 0 || a.state >> 8 !== 0x200) bad++;
  outs.slice(1).forEach((b, k) => {
    const diffs = Object.keys(a).filter((key) => a[key] !== b[key]);
    if (diffs.length && odd++ < 8)
      console.log(
        `FAIL program ${t}, ${k ? 'compiled' : 'interpreted'}, SysTick ${every}: ${diffs
          .map((key) => `${key} ${a[key].toString(16)} vs ${b[key].toString(16)}`)
          .join(', ')}`,
      );
  });
}
console.log(`${M} more (${compiled} blocks and traces, ${took} interrupts, ${faulted} faults), ${odd} mismatches`);
if (bad) console.log(`${bad} didn't end as they should`);
process.exitCode = fails || wrong || odd || bad ? 1 : 0;
