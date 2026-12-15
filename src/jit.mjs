// Block compiler for the RP2040 core (rp2040.wasm): turns hot Thumb blocks into
// WebAssembly functions that share the core's memory and function table.
//
// The core counts how often each block start is entered and queues hot ones;
// pump() compiles the queue into one module and installs each function as an
// OP_JIT entry in the core's decode cache. A compiled block runs straight
// through with registers and flags in locals, RAM and flash accesses inline,
// peripherals through the core's own slow paths, and a branch back to its own
// start as a native loop that stops at the end of the scheduler's slice.
// Semantics follow run_core in native/rp2040/rp2040.c exactly.
import * as O from './rp2040-ops.mjs';

const MAX_INSNS = 48;

// ---- wasm encoding
const uleb = (out, v) => {
  v >>>= 0;
  do {
    let b = v & 0x7f;
    v >>>= 7;
    if (v) b |= 0x80;
    out.push(b);
  } while (v);
};
const sleb = (out, v) => {
  v |= 0;
  for (;;) {
    const b = v & 0x7f;
    v >>= 7;
    if ((v === 0 && !(b & 0x40)) || (v === -1 && b & 0x40)) {
      out.push(b);
      return;
    }
    out.push(b | 0x80);
  }
};
const sleb64 = (out, v) => {
  v = BigInt.asIntN(64, BigInt(v));
  for (;;) {
    const b = Number(v & 0x7fn);
    v >>= 7n;
    if ((v === 0n && !(b & 0x40)) || (v === -1n && b & 0x40)) {
      out.push(b);
      return;
    }
    out.push(b | 0x80);
  }
};
const append = (out, arr) => {
  for (let i = 0; i < arr.length; i++) out.push(arr[i]);
};
const section = (out, id, body) => {
  out.push(id);
  uleb(out, body.length);
  append(out, body);
};
const str = (out, s) => {
  uleb(out, s.length);
  for (const ch of s) out.push(ch.charCodeAt(0));
};

// opcodes
const I32 = 0x7f,
  I64 = 0x7e,
  VOID = 0x40;
const W = {
  block: 0x02,
  loop: 0x03,
  if: 0x04,
  else: 0x05,
  end: 0x0b,
  br: 0x0c,
  br_if: 0x0d,
  return: 0x0f,
  call: 0x10,
  get: 0x20,
  set: 0x21,
  tee: 0x22,
  ld: 0x28,
  ld64: 0x29,
  ld8s: 0x2c,
  ld8u: 0x2d,
  ld16s: 0x2e,
  ld16u: 0x2f,
  st: 0x36,
  st64: 0x37,
  st8: 0x3a,
  st16: 0x3b,
  c32: 0x41,
  c64: 0x42,
  eqz: 0x45,
  eq: 0x46,
  ne: 0x47,
  lt_s: 0x48,
  lt_u: 0x49,
  gt_u: 0x4b,
  le_u: 0x4d,
  ge_s: 0x4e,
  lt_u64: 0x54,
  le_u64: 0x58,
  add: 0x6a,
  sub: 0x6b,
  mul: 0x6c,
  and: 0x71,
  or: 0x72,
  xor: 0x73,
  shl: 0x74,
  shr_s: 0x75,
  shr_u: 0x76,
  rotr: 0x78,
  add64: 0x7c,
  shr_u64: 0x88,
  wrap: 0xa7,
  ext_u: 0xad,
  ext8s: 0xc0,
  ext16s: 0xc1,
};

// imported functions (indices)
const F = { rd32: 0, rd16: 1, rd8: 2, wr32: 3, wr16: 4, wr8: 5, inval: 6, bx: 7, sev: 8 };
const N_IMPORTS = 9;
// types
const T_BLOCK = 0,
  T_RD = 1,
  T_WR = 2,
  T_VOID = 3;

// locals: 0 = core pointer, 1..15 = r0..r14, then flags, temps, cycles
const L = {
  c: 0,
  NZ: 16,
  CF: 17,
  VF: 18,
  A: 19,
  T: 20,
  X: 21,
  Y: 22,
  V: 23,
  P: 24,
  EARLY: 25,
  LV: 26,
  CYC: 27,
  W64: 28,
};
const R = (i) => 1 + i;

export function createJit(instance, opts = {}) {
  const x = instance.exports;
  const table = x.__indirect_function_table;
  const lay = (k) => x.rp_layout(k) >>> 0;
  const OFF = {
    r: lay(0),
    pc: lay(1),
    nz: lay(2),
    cf: lay(3),
    vf: lay(4),
    cycles: lay(5),
    limit: lay(6),
    check: lay(7),
    state: lay(13),
    stores: lay(16),
    skip: lay(17),
  };
  const SRAM = lay(8),
    SRAM_SIZE = lay(9),
    FLASH = lay(10),
    FLASH_SIZE = lay(11),
    CODE_PAGE = lay(12),
    CODE_SHIFT = lay(15);
  const imports = {
    e: {
      mem: x.memory,
      rd32: x.rp_jit_rd32,
      rd16: x.rp_jit_rd16,
      rd8: x.rp_jit_rd8,
      wr32: x.rp_jit_wr32,
      wr16: x.rp_jit_wr16,
      wr8: x.rp_jit_wr8,
      inval: x.rp_jit_inval,
      bx: x.rp_jit_bx,
      sev: x.rp_jit_sev,
    },
  };
  const failed = new Set();
  const stats = { blocks: 0, modules: 0, failed: 0, ms: 0 };
  const view = () => new DataView(x.memory.buffer);

  function decodeAt(pc) {
    const p = x.rp_jit_decode(pc) >>> 0;
    if (!p) return null;
    const dv = view();
    return {
      op: dv.getUint8(p),
      a: dv.getUint8(p + 1),
      b: dv.getUint8(p + 2),
      c: dv.getUint8(p + 3),
      imm: dv.getUint32(p + 4, true),
      pc,
    };
  }

  // instructions a block can contain; anything else ends the block before it
  const BODY = new Set([
    O.OP_MOVS_R,
    O.OP_LSL_I,
    O.OP_LSR_I,
    O.OP_ASR_I,
    O.OP_ADD_R,
    O.OP_SUB_R,
    O.OP_ADD_I3,
    O.OP_SUB_I3,
    O.OP_MOV_I,
    O.OP_CMP_I,
    O.OP_ADD_I8,
    O.OP_SUB_I8,
    O.OP_AND,
    O.OP_EOR,
    O.OP_LSL_R,
    O.OP_LSR_R,
    O.OP_ASR_R,
    O.OP_ADC,
    O.OP_SBC,
    O.OP_ROR,
    O.OP_TST,
    O.OP_RSB,
    O.OP_CMP_R,
    O.OP_CMN,
    O.OP_ORR,
    O.OP_MUL,
    O.OP_BIC,
    O.OP_MVN,
    O.OP_ADD_HI,
    O.OP_CMP_HI,
    O.OP_MOV_HI,
    O.OP_BX,
    O.OP_BLX,
    O.OP_LDR_LIT,
    O.OP_STR_R,
    O.OP_STRH_R,
    O.OP_STRB_R,
    O.OP_LDRSB_R,
    O.OP_LDR_R,
    O.OP_LDRH_R,
    O.OP_LDRB_R,
    O.OP_LDRSH_R,
    O.OP_STR_I,
    O.OP_LDR_I,
    O.OP_STRB_I,
    O.OP_LDRB_I,
    O.OP_STRH_I,
    O.OP_LDRH_I,
    O.OP_STR_SP,
    O.OP_LDR_SP,
    O.OP_ADR,
    O.OP_ADD_SPI,
    O.OP_ADDSP,
    O.OP_SUBSP,
    O.OP_SXTH,
    O.OP_SXTB,
    O.OP_UXTH,
    O.OP_UXTB,
    O.OP_PUSH,
    O.OP_POP,
    O.OP_REV,
    O.OP_REV16,
    O.OP_REVSH,
    O.OP_NOP,
    O.OP_SEV,
    O.OP_STM,
    O.OP_LDM,
    O.OP_BCOND,
    O.OP_B,
    O.OP_BL,
    O.OP_BARRIER,
  ]);
  const isWide = (op) => op === O.OP_BL || op === O.OP_BARRIER || op === O.OP_MSR || op === O.OP_MRS;
  // does this instruction end the block (control flow)?
  const ends = (d) => {
    switch (d.op) {
      case O.OP_B:
      case O.OP_BL:
      case O.OP_BCOND:
      case O.OP_BX:
      case O.OP_BLX:
        return true;
      case O.OP_POP:
        return !!(d.imm & 0x8000);
      case O.OP_MOV_HI:
      case O.OP_ADD_HI:
        return d.a === 15;
      case O.OP_SEV:
        return true; // let the other core see the event promptly
      default:
        return false;
    }
  };

  function scan(start) {
    const list = [];
    let pc = start;
    while (list.length < MAX_INSNS) {
      const d = decodeAt(pc);
      if (!d || !BODY.has(d.op)) break;
      list.push(d);
      pc += isWide(d.op) ? 4 : 2;
      if (ends(d)) break;
    }
    return { list, end: pc };
  }

  // ---- code generation for one block; returns function body bytes
  function genBlock(start, list, end) {
    const b = [];
    // how deep in blocks, loops and ifs the code being written is, so an early exit
    // can branch out to the block around the whole body
    let depth = 0;
    const op = (...bytes) => {
      const o = bytes[0];
      if (o === W.block || o === W.loop || o === W.if) depth++;
      else if (o === W.end) depth--;
      b.push(...bytes);
    };
    const get = (l) => {
      op(W.get);
      uleb(b, l);
    };
    const set = (l) => {
      op(W.set);
      uleb(b, l);
    };
    const tee = (l) => {
      op(W.tee);
      uleb(b, l);
    };
    const c32 = (v) => {
      op(W.c32);
      sleb(b, v);
    };
    const c64 = (v) => {
      op(W.c64);
      sleb64(b, v);
    };
    const mem = (code, offset) => {
      op(code, 0);
      uleb(b, offset);
    };
    const call = (f) => {
      op(W.call);
      uleb(b, f);
    };

    // register and flag usage
    const rd = new Set(),
      wr = new Set();
    let flagsRead = false;
    const flagsWr = { NZ: false, CF: false, VF: false };
    const setsNZ = (f) => {
      flagsWr.NZ = true;
      if (f > 1) flagsWr.CF = true;
      if (f > 2) flagsWr.VF = true;
    };
    for (const d of list) {
      const { a, b: bb, c } = d;
      switch (d.op) {
        case O.OP_MOVS_R:
        case O.OP_SXTH:
        case O.OP_SXTB:
        case O.OP_UXTH:
        case O.OP_UXTB:
        case O.OP_REV:
        case O.OP_REV16:
        case O.OP_REVSH:
        case O.OP_MVN:
          rd.add(bb);
          wr.add(a);
          break;
        case O.OP_LSL_I:
        case O.OP_LSR_I:
        case O.OP_ASR_I:
        case O.OP_ADD_I3:
        case O.OP_SUB_I3:
        case O.OP_RSB:
          rd.add(bb);
          wr.add(a);
          break;
        case O.OP_ADD_R:
        case O.OP_SUB_R:
          rd.add(bb);
          rd.add(c);
          wr.add(a);
          break;
        case O.OP_MOV_I:
        case O.OP_ADR:
        case O.OP_LDR_LIT:
          wr.add(a);
          break;
        case O.OP_CMP_I:
          rd.add(a);
          break;
        case O.OP_ADD_I8:
        case O.OP_SUB_I8:
          rd.add(a);
          wr.add(a);
          break;
        case O.OP_TST:
        case O.OP_CMP_R:
        case O.OP_CMN:
          rd.add(a);
          rd.add(bb);
          break;
        case O.OP_AND:
        case O.OP_EOR:
        case O.OP_LSL_R:
        case O.OP_LSR_R:
        case O.OP_ASR_R:
        case O.OP_ADC:
        case O.OP_SBC:
        case O.OP_ROR:
        case O.OP_ORR:
        case O.OP_MUL:
        case O.OP_BIC:
          rd.add(a);
          rd.add(bb);
          wr.add(a);
          break;
        case O.OP_ADD_HI:
          if (a !== 15) {
            rd.add(a);
            wr.add(a);
          }
          if (bb !== 15) rd.add(bb);
          break;
        case O.OP_CMP_HI:
          if (a !== 15) rd.add(a);
          if (bb !== 15) rd.add(bb);
          break;
        case O.OP_MOV_HI:
          if (bb !== 15) rd.add(bb);
          if (a !== 15) wr.add(a);
          break;
        case O.OP_BX:
          if (bb !== 15) rd.add(bb);
          break;
        case O.OP_BLX:
          rd.add(bb);
          wr.add(14);
          break;
        case O.OP_STR_R:
        case O.OP_STRH_R:
        case O.OP_STRB_R:
          rd.add(a);
          rd.add(bb);
          rd.add(c);
          break;
        case O.OP_LDRSB_R:
        case O.OP_LDR_R:
        case O.OP_LDRH_R:
        case O.OP_LDRB_R:
        case O.OP_LDRSH_R:
          rd.add(bb);
          rd.add(c);
          wr.add(a);
          break;
        case O.OP_STR_I:
        case O.OP_STRB_I:
        case O.OP_STRH_I:
          rd.add(a);
          rd.add(bb);
          break;
        case O.OP_LDR_I:
        case O.OP_LDRB_I:
        case O.OP_LDRH_I:
          rd.add(bb);
          wr.add(a);
          break;
        case O.OP_STR_SP:
          rd.add(a);
          rd.add(13);
          break;
        case O.OP_LDR_SP:
          rd.add(13);
          wr.add(a);
          break;
        case O.OP_ADD_SPI:
          rd.add(13);
          wr.add(a);
          break;
        case O.OP_ADDSP:
        case O.OP_SUBSP:
          rd.add(13);
          wr.add(13);
          break;
        case O.OP_PUSH:
          rd.add(13);
          wr.add(13);
          for (let i = 0; i < 8; i++) if (d.imm & (1 << i)) rd.add(i);
          if (d.imm & 0x4000) rd.add(14);
          break;
        case O.OP_POP:
          rd.add(13);
          wr.add(13);
          for (let i = 0; i < 8; i++) if (d.imm & (1 << i)) wr.add(i);
          break;
        case O.OP_STM:
          rd.add(a);
          wr.add(a);
          for (let i = 0; i < 8; i++) if (d.imm & (1 << i)) rd.add(i);
          break;
        case O.OP_LDM:
          rd.add(a);
          wr.add(a);
          for (let i = 0; i < 8; i++) if (d.imm & (1 << i)) wr.add(i);
          break;
        case O.OP_BL:
          wr.add(14);
          break;
      }
      switch (d.op) {
        case O.OP_ADC:
        case O.OP_SBC:
        case O.OP_BCOND:
          flagsRead = true;
          break;
        // shifts by register leave C alone for a zero count; ROR likewise
        case O.OP_LSL_R:
        case O.OP_LSR_R:
        case O.OP_ASR_R:
        case O.OP_ROR:
          flagsRead = true;
          break;
      }
      switch (d.op) {
        case O.OP_MOVS_R:
        case O.OP_MOV_I:
        case O.OP_AND:
        case O.OP_EOR:
        case O.OP_TST:
        case O.OP_ORR:
        case O.OP_MUL:
        case O.OP_BIC:
        case O.OP_MVN:
          setsNZ(1);
          break;
        case O.OP_LSL_I:
        case O.OP_LSR_I:
        case O.OP_ASR_I:
        case O.OP_LSL_R:
        case O.OP_LSR_R:
        case O.OP_ASR_R:
        case O.OP_ROR:
          setsNZ(2);
          break;
        case O.OP_ADD_R:
        case O.OP_SUB_R:
        case O.OP_ADD_I3:
        case O.OP_SUB_I3:
        case O.OP_CMP_I:
        case O.OP_ADD_I8:
        case O.OP_SUB_I8:
        case O.OP_ADC:
        case O.OP_SBC:
        case O.OP_RSB:
        case O.OP_CMP_R:
        case O.OP_CMN:
        case O.OP_CMP_HI:
          setsNZ(3);
          break;
      }
    }
    rd.delete(15);
    wr.delete(15);

    const last = list[list.length - 1];
    const lastLen = isWide(last.op) ? 4 : 2;
    const isLoop = (last.op === O.OP_B || last.op === O.OP_BCOND) && last.imm === start;

    // prologue: every register the block reads or writes, so a block left early
    // writes back the values it had then
    for (const i of new Set([...rd, ...wr])) {
      get(L.c);
      mem(W.ld, OFF.r + 4 * i);
      set(R(i));
    }
    if (flagsRead || flagsWr.NZ || flagsWr.CF || flagsWr.VF) {
      get(L.c);
      mem(W.ld, OFF.nz);
      set(L.NZ);
      get(L.c);
      mem(W.ld, OFF.cf);
      set(L.CF);
      get(L.c);
      mem(W.ld, OFF.vf);
      set(L.VF);
    }
    get(L.c);
    mem(W.ld64, OFF.cycles);
    set(L.CYC);

    // publish pc, cycle count, registers and flags before calling into the peripheral models (a read there
    // looks at them to tell a loop that waits: idle_seen in the core)
    let slow = false; // the instruction being written has a path into the peripherals
    const live = [...new Set([...rd, ...wr])];
    const flagsLive = flagsRead || flagsWr.NZ || flagsWr.CF || flagsWr.VF;
    const sync = (d, idx) => {
      slow = true;
      c32(1);
      set(L.LV);
      get(L.c);
      c32(d.pc);
      mem(W.st, OFF.pc);
      get(L.c);
      get(L.CYC);
      c64(idx + 1);
      op(W.add64);
      mem(W.st64, OFF.cycles);
      for (const i of live) {
        get(L.c);
        get(R(i));
        mem(W.st, OFF.r + 4 * i);
      }
      if (flagsLive) {
        for (const [l, o] of [
          [L.NZ, OFF.nz],
          [L.CF, OFF.cf],
          [L.VF, OFF.vf],
        ]) {
          get(L.c);
          get(l);
          mem(W.st, o);
        }
      }
    };
    // after a read from the peripherals: on by the cycles a loop that waits skipped
    const skipped = () => {
      get(L.CYC);
      get(L.c);
      mem(W.ld64, OFF.skip);
      op(W.add64);
      set(L.CYC);
      get(L.c);
      c64(0);
      mem(W.st64, OFF.skip);
    };
    // every store is counted, so the core can tell a loop that changes nothing
    const counted = (n = 1) => {
      get(L.c);
      get(L.c);
      mem(W.ld, OFF.stores);
      c32(n);
      op(W.add);
      mem(W.st, OFF.stores);
    };
    // After a call into the peripherals: if it cut the core's run short (a pin the
    // circuit watches changed, or something is due), leave the block after this
    // instruction rather than at the next loop back-edge.
    const early = (d, idx) => {
      get(L.c);
      mem(W.ld64, OFF.limit);
      get(L.CYC);
      c64(idx + 1);
      op(W.add64);
      op(W.le_u64);
      op(W.if, VOID);
      get(L.CYC);
      c64(idx + 1);
      op(W.add64);
      set(L.CYC);
      c32(d.pc + (isWide(d.op) ? 4 : 2));
      set(L.P);
      c32(1);
      set(L.EARLY);
      op(W.br, depth - 1);
      op(W.end);
    };
    // load from address in A
    const load = (size, signed, d, idx) => {
      const ldop = size === 4 ? W.ld : size === 2 ? (signed ? W.ld16s : W.ld16u) : signed ? W.ld8s : W.ld8u;
      get(L.A);
      c32(0x20000000);
      op(W.sub);
      tee(L.T);
      c32(SRAM_SIZE);
      op(W.lt_u);
      op(W.if, I32);
      get(L.T);
      mem(ldop, SRAM);
      op(W.else);
      get(L.A);
      c32(0x10000000);
      op(W.sub);
      tee(L.T);
      c32(FLASH_SIZE);
      op(W.lt_u);
      op(W.if, I32);
      get(L.T);
      mem(ldop, FLASH);
      op(W.else);
      sync(d, idx);
      get(L.A);
      call(size === 4 ? F.rd32 : size === 2 ? F.rd16 : F.rd8);
      if (signed) op(size === 2 ? W.ext16s : W.ext8s);
      skipped();
      op(W.end);
      op(W.end);
    };
    // store V to address in A
    const store = (size, d, idx) => {
      const stop = size === 4 ? W.st : size === 2 ? W.st16 : W.st8;
      counted();
      get(L.A);
      c32(0x20000000);
      op(W.sub);
      tee(L.T);
      c32(SRAM_SIZE);
      op(W.lt_u);
      op(W.if, VOID);
      get(L.T);
      get(L.V);
      mem(stop, SRAM);
      get(L.T);
      c32(CODE_SHIFT);
      op(W.shr_u);
      mem(W.ld8u, CODE_PAGE);
      op(W.if, VOID);
      get(L.T);
      call(F.inval);
      op(W.end);
      op(W.else);
      sync(d, idx);
      get(L.A);
      get(L.V);
      call(size === 4 ? F.wr32 : size === 2 ? F.wr16 : F.wr8);
      op(W.end);
    };
    // x + y + carry with flags; operands already pushed by emitX / emitY
    const addf = (emitX, emitY, carry) => {
      emitX();
      set(L.X);
      emitY();
      set(L.Y);
      get(L.X);
      op(W.ext_u);
      get(L.Y);
      op(W.ext_u);
      op(W.add64);
      if (carry === 'cf') {
        get(L.CF);
        op(W.ext_u);
        op(W.add64);
      } else if (carry) {
        c64(1);
        op(W.add64);
      }
      tee(L.W64);
      op(W.wrap);
      set(L.NZ);
      get(L.W64);
      c64(32);
      op(W.shr_u64);
      op(W.wrap);
      set(L.CF);
      get(L.X);
      get(L.Y);
      op(W.xor);
      c32(-1);
      op(W.xor);
      get(L.X);
      get(L.NZ);
      op(W.xor);
      op(W.and);
      c32(31);
      op(W.shr_u);
      set(L.VF);
    };
    const notReg = (i) => () => {
      get(R(i));
      c32(-1);
      op(W.xor);
    };
    const reg = (i) => () => get(R(i));
    const konst = (v) => () => c32(v);
    const hi = (i, pc) => () => (i === 15 ? c32((pc + 4) | 0) : get(R(i)));
    const cond = (cc) => {
      switch (cc) {
        case 0:
          get(L.NZ);
          op(W.eqz);
          break;
        case 1:
          get(L.NZ);
          c32(0);
          op(W.ne);
          break;
        case 2:
          get(L.CF);
          break;
        case 3:
          get(L.CF);
          op(W.eqz);
          break;
        case 4:
          get(L.NZ);
          c32(0);
          op(W.lt_s);
          break;
        case 5:
          get(L.NZ);
          c32(0);
          op(W.ge_s);
          break;
        case 6:
          get(L.VF);
          break;
        case 7:
          get(L.VF);
          op(W.eqz);
          break;
        case 8:
          get(L.CF);
          get(L.NZ);
          c32(0);
          op(W.ne);
          op(W.and);
          break;
        case 9:
          get(L.CF);
          op(W.eqz);
          get(L.NZ);
          op(W.eqz);
          op(W.or);
          break;
        case 10:
          get(L.NZ);
          c32(31);
          op(W.shr_u);
          get(L.VF);
          op(W.eq);
          break;
        case 11:
          get(L.NZ);
          c32(31);
          op(W.shr_u);
          get(L.VF);
          op(W.ne);
          break;
        case 12:
          get(L.NZ);
          c32(0);
          op(W.ne);
          get(L.NZ);
          c32(31);
          op(W.shr_u);
          get(L.VF);
          op(W.eq);
          op(W.and);
          break;
        default:
          get(L.NZ);
          op(W.eqz);
          get(L.NZ);
          c32(31);
          op(W.shr_u);
          get(L.VF);
          op(W.ne);
          op(W.or);
          break;
      }
    };
    const setNZ = (dst) => {
      tee(L.NZ);
      set(R(dst));
    };
    // multi-register transfers: fast path when the whole range is in SRAM
    const multiStore = (regs, d, idx) => {
      // address in A, registers ascending
      const n = regs.length;
      counted(n);
      get(L.A);
      c32(0x20000000);
      op(W.sub);
      tee(L.T);
      c32(SRAM_SIZE - 4 * n);
      op(W.le_u);
      op(W.if, VOID);
      regs.forEach((rr, k) => {
        get(L.T);
        get(R(rr));
        mem(W.st, SRAM + 4 * k);
      });
      get(L.T);
      c32(CODE_SHIFT);
      op(W.shr_u);
      mem(W.ld8u, CODE_PAGE);
      get(L.T);
      c32(4 * n - 1);
      op(W.add);
      c32(CODE_SHIFT);
      op(W.shr_u);
      mem(W.ld8u, CODE_PAGE);
      op(W.or);
      op(W.if, VOID);
      get(L.T);
      call(F.inval);
      get(L.T);
      c32(4 * n - 1);
      op(W.add);
      call(F.inval);
      op(W.end);
      op(W.else);
      sync(d, idx);
      regs.forEach((rr, k) => {
        get(L.A);
        c32(4 * k);
        op(W.add);
        get(R(rr));
        call(F.wr32);
      });
      op(W.end);
    };
    const multiLoad = (dsts, d, idx) => {
      // address in A; dsts are local indices
      const n = dsts.length;
      get(L.A);
      c32(0x20000000);
      op(W.sub);
      tee(L.T);
      c32(SRAM_SIZE - 4 * n);
      op(W.le_u);
      op(W.if, VOID);
      dsts.forEach((l, k) => {
        get(L.T);
        mem(W.ld, SRAM + 4 * k);
        set(l);
      });
      op(W.else);
      sync(d, idx);
      dsts.forEach((l, k) => {
        get(L.A);
        c32(4 * k);
        op(W.add);
        call(F.rd32);
        set(l);
        skipped();
      });
      op(W.end);
    };

    // the body, in a block an early exit branches out of
    op(W.block, VOID);
    if (isLoop) op(W.loop, VOID);
    let exit = null; // how the block leaves: { kind, ... }
    list.forEach((d, idx) => {
      slow = false;
      instr(d, idx);
      // once the instruction is complete: if its call into the peripherals cut the run
      // short, leave the block here
      if (slow && !exit) {
        get(L.LV);
        op(W.if, VOID);
        c32(0);
        set(L.LV);
        early(d, idx);
        op(W.end);
      }
    });
    function instr(d, idx) {
      const { a, b: bb, c } = d;
      const pc = d.pc;
      switch (d.op) {
        case O.OP_MOVS_R:
          get(R(bb));
          setNZ(a);
          break;
        case O.OP_LSL_I: // s in 1..31
          get(R(bb));
          c32(32 - d.imm);
          op(W.shr_u);
          c32(1);
          op(W.and);
          set(L.CF);
          get(R(bb));
          c32(d.imm);
          op(W.shl);
          setNZ(a);
          break;
        case O.OP_LSR_I:
          if (!d.imm) {
            get(R(bb));
            c32(31);
            op(W.shr_u);
            set(L.CF);
            c32(0);
            setNZ(a);
          } else {
            get(R(bb));
            c32(d.imm - 1);
            op(W.shr_u);
            c32(1);
            op(W.and);
            set(L.CF);
            get(R(bb));
            c32(d.imm);
            op(W.shr_u);
            setNZ(a);
          }
          break;
        case O.OP_ASR_I:
          if (!d.imm) {
            get(R(bb));
            c32(31);
            op(W.shr_u);
            set(L.CF);
            get(R(bb));
            c32(31);
            op(W.shr_s);
            setNZ(a);
          } else {
            get(R(bb));
            c32(d.imm - 1);
            op(W.shr_u);
            c32(1);
            op(W.and);
            set(L.CF);
            get(R(bb));
            c32(d.imm);
            op(W.shr_s);
            setNZ(a);
          }
          break;
        case O.OP_ADD_R:
          addf(reg(bb), reg(c), 0);
          get(L.NZ);
          set(R(a));
          break;
        case O.OP_SUB_R:
          addf(reg(bb), notReg(c), 1);
          get(L.NZ);
          set(R(a));
          break;
        case O.OP_ADD_I3:
          addf(reg(bb), konst(d.imm), 0);
          get(L.NZ);
          set(R(a));
          break;
        case O.OP_SUB_I3:
          addf(reg(bb), konst(~d.imm), 1);
          get(L.NZ);
          set(R(a));
          break;
        case O.OP_MOV_I:
          c32(d.imm);
          setNZ(a);
          break;
        case O.OP_CMP_I:
          addf(reg(a), konst(~d.imm), 1);
          break;
        case O.OP_ADD_I8:
          addf(reg(a), konst(d.imm), 0);
          get(L.NZ);
          set(R(a));
          break;
        case O.OP_SUB_I8:
          addf(reg(a), konst(~d.imm), 1);
          get(L.NZ);
          set(R(a));
          break;
        case O.OP_AND:
          get(R(a));
          get(R(bb));
          op(W.and);
          setNZ(a);
          break;
        case O.OP_EOR:
          get(R(a));
          get(R(bb));
          op(W.xor);
          setNZ(a);
          break;
        case O.OP_ORR:
          get(R(a));
          get(R(bb));
          op(W.or);
          setNZ(a);
          break;
        case O.OP_BIC:
          get(R(a));
          get(R(bb));
          c32(-1);
          op(W.xor);
          op(W.and);
          setNZ(a);
          break;
        case O.OP_MVN:
          get(R(bb));
          c32(-1);
          op(W.xor);
          setNZ(a);
          break;
        case O.OP_MUL:
          get(R(a));
          get(R(bb));
          op(W.mul);
          setNZ(a);
          break;
        case O.OP_TST:
          get(R(a));
          get(R(bb));
          op(W.and);
          set(L.NZ);
          break;
        case O.OP_ADC:
          addf(reg(a), reg(bb), 'cf');
          get(L.NZ);
          set(R(a));
          break;
        case O.OP_SBC:
          addf(reg(a), notReg(bb), 'cf');
          get(L.NZ);
          set(R(a));
          break;
        case O.OP_RSB:
          addf(konst(0), notReg(bb), 1);
          get(L.NZ);
          set(R(a));
          break;
        case O.OP_CMP_R:
          addf(reg(a), notReg(bb), 1);
          break;
        case O.OP_CMN:
          addf(reg(a), reg(bb), 0);
          break;
        case O.OP_LSL_R:
        case O.OP_LSR_R:
        case O.OP_ASR_R: {
          // s = r[b] & 0xff in X, value in V
          get(R(bb));
          c32(0xff);
          op(W.and);
          set(L.X);
          get(R(a));
          set(L.V);
          get(L.X);
          op(W.if, VOID);
          get(L.X);
          c32(32);
          op(W.lt_u);
          op(W.if, VOID);
          if (d.op === O.OP_LSL_R) {
            get(L.V);
            c32(32);
            get(L.X);
            op(W.sub);
            op(W.shr_u);
            c32(1);
            op(W.and);
            set(L.CF);
            get(L.V);
            get(L.X);
            op(W.shl);
            set(L.V);
          } else {
            get(L.V);
            get(L.X);
            c32(1);
            op(W.sub);
            op(W.shr_u);
            c32(1);
            op(W.and);
            set(L.CF);
            get(L.V);
            get(L.X);
            op(d.op === O.OP_LSR_R ? W.shr_u : W.shr_s);
            set(L.V);
          }
          op(W.else);
          if (d.op === O.OP_LSL_R) {
            get(L.X);
            c32(32);
            op(W.eq);
            get(L.V);
            op(W.and);
            c32(1);
            op(W.and);
            set(L.CF);
            c32(0);
            set(L.V);
          } else if (d.op === O.OP_LSR_R) {
            get(L.X);
            c32(32);
            op(W.eq);
            get(L.V);
            c32(31);
            op(W.shr_u);
            op(W.and);
            set(L.CF);
            c32(0);
            set(L.V);
          } else {
            get(L.V);
            c32(31);
            op(W.shr_u);
            set(L.CF);
            get(L.V);
            c32(31);
            op(W.shr_s);
            set(L.V);
          }
          op(W.end);
          op(W.end);
          get(L.V);
          setNZ(a);
          break;
        }
        case O.OP_ROR:
          get(R(bb));
          c32(0xff);
          op(W.and);
          set(L.X);
          get(R(a));
          set(L.V);
          get(L.X);
          op(W.if, VOID);
          get(L.V);
          get(L.X);
          c32(31);
          op(W.and);
          op(W.rotr);
          tee(L.V);
          c32(31);
          op(W.shr_u);
          set(L.CF);
          op(W.end);
          get(L.V);
          setNZ(a);
          break;
        case O.OP_ADD_HI:
          hi(a, pc)();
          hi(bb, pc)();
          op(W.add);
          if (a === 15) {
            c32(~1);
            op(W.and);
            set(L.P);
            exit = { kind: 'p' };
          } else if (a === 13) {
            c32(~3);
            op(W.and);
            set(R(13));
          } else set(R(a));
          break;
        case O.OP_CMP_HI:
          addf(
            hi(a, pc),
            () => {
              hi(bb, pc)();
              c32(-1);
              op(W.xor);
            },
            1,
          );
          break;
        case O.OP_MOV_HI:
          hi(bb, pc)();
          if (a === 15) {
            c32(~1);
            op(W.and);
            set(L.P);
            exit = { kind: 'p' };
          } else if (a === 13) {
            c32(~3);
            op(W.and);
            set(R(13));
          } else set(R(a));
          break;
        case O.OP_BX:
          hi(bb, pc)();
          set(L.P);
          exit = { kind: 'interwork' };
          break;
        case O.OP_BLX:
          get(R(bb));
          c32(~1);
          op(W.and);
          set(L.P);
          c32((pc + 2) | 1);
          set(R(14));
          exit = { kind: 'p' };
          break;
        case O.OP_LDR_LIT:
          if ((d.imm - 0x10000000) >>> 0 < FLASH_SIZE - 3) {
            c32(FLASH + (d.imm - 0x10000000));
            mem(W.ld, 0);
            set(R(a));
          } else {
            c32(d.imm);
            set(L.A);
            load(4, false, d, idx);
            set(R(a));
          }
          break;
        case O.OP_STR_R:
        case O.OP_STRH_R:
        case O.OP_STRB_R:
          get(R(bb));
          get(R(c));
          op(W.add);
          set(L.A);
          get(R(a));
          set(L.V);
          store(d.op === O.OP_STR_R ? 4 : d.op === O.OP_STRH_R ? 2 : 1, d, idx);
          break;
        case O.OP_LDR_R:
        case O.OP_LDRH_R:
        case O.OP_LDRB_R:
        case O.OP_LDRSB_R:
        case O.OP_LDRSH_R:
          get(R(bb));
          get(R(c));
          op(W.add);
          set(L.A);
          load(
            d.op === O.OP_LDR_R ? 4 : d.op === O.OP_LDRH_R || d.op === O.OP_LDRSH_R ? 2 : 1,
            d.op === O.OP_LDRSB_R || d.op === O.OP_LDRSH_R,
            d,
            idx,
          );
          set(R(a));
          break;
        case O.OP_STR_I:
        case O.OP_STRB_I:
        case O.OP_STRH_I:
          get(R(bb));
          c32(d.imm);
          op(W.add);
          set(L.A);
          get(R(a));
          set(L.V);
          store(d.op === O.OP_STR_I ? 4 : d.op === O.OP_STRH_I ? 2 : 1, d, idx);
          break;
        case O.OP_LDR_I:
        case O.OP_LDRB_I:
        case O.OP_LDRH_I:
          get(R(bb));
          c32(d.imm);
          op(W.add);
          set(L.A);
          load(d.op === O.OP_LDR_I ? 4 : d.op === O.OP_LDRH_I ? 2 : 1, false, d, idx);
          set(R(a));
          break;
        case O.OP_STR_SP:
          get(R(13));
          c32(d.imm);
          op(W.add);
          set(L.A);
          get(R(a));
          set(L.V);
          store(4, d, idx);
          break;
        case O.OP_LDR_SP:
          get(R(13));
          c32(d.imm);
          op(W.add);
          set(L.A);
          load(4, false, d, idx);
          set(R(a));
          break;
        case O.OP_ADR:
          c32(d.imm);
          set(R(a));
          break;
        case O.OP_ADD_SPI:
          get(R(13));
          c32(d.imm);
          op(W.add);
          set(R(a));
          break;
        case O.OP_ADDSP:
          get(R(13));
          c32(d.imm);
          op(W.add);
          set(R(13));
          break;
        case O.OP_SUBSP:
          get(R(13));
          c32(d.imm);
          op(W.sub);
          set(R(13));
          break;
        case O.OP_SXTH:
          get(R(bb));
          op(W.ext16s);
          set(R(a));
          break;
        case O.OP_SXTB:
          get(R(bb));
          op(W.ext8s);
          set(R(a));
          break;
        case O.OP_UXTH:
          get(R(bb));
          c32(0xffff);
          op(W.and);
          set(R(a));
          break;
        case O.OP_UXTB:
          get(R(bb));
          c32(0xff);
          op(W.and);
          set(R(a));
          break;
        case O.OP_REV: // byte swap
          get(R(bb));
          c32(24);
          op(W.shl);
          get(R(bb));
          c32(0xff00);
          op(W.and);
          c32(8);
          op(W.shl);
          op(W.or);
          get(R(bb));
          c32(8);
          op(W.shr_u);
          c32(0xff00);
          op(W.and);
          op(W.or);
          get(R(bb));
          c32(24);
          op(W.shr_u);
          op(W.or);
          set(R(a));
          break;
        case O.OP_REV16:
          get(R(bb));
          c32(0x00ff00ff);
          op(W.and);
          c32(8);
          op(W.shl);
          get(R(bb));
          c32(8);
          op(W.shr_u);
          c32(0x00ff00ff);
          op(W.and);
          op(W.or);
          set(R(a));
          break;
        case O.OP_REVSH:
          get(R(bb));
          c32(0xff);
          op(W.and);
          c32(8);
          op(W.shl);
          get(R(bb));
          c32(8);
          op(W.shr_u);
          c32(0xff);
          op(W.and);
          op(W.or);
          op(W.ext16s);
          set(R(a));
          break;
        case O.OP_PUSH: {
          const regs = [];
          for (let i = 0; i < 8; i++) if (d.imm & (1 << i)) regs.push(i);
          if (d.imm & 0x4000) regs.push(14);
          get(R(13));
          c32(4 * regs.length);
          op(W.sub);
          set(L.A);
          multiStore(regs, d, idx);
          get(L.A);
          set(R(13));
          break;
        }
        case O.OP_POP: {
          const dsts = [];
          for (let i = 0; i < 8; i++) if (d.imm & (1 << i)) dsts.push(R(i));
          const withPc = !!(d.imm & 0x8000);
          if (withPc) dsts.push(L.P);
          get(R(13));
          set(L.A);
          multiLoad(dsts, d, idx);
          get(L.A);
          c32(4 * dsts.length);
          op(W.add);
          set(R(13));
          if (withPc) exit = { kind: 'interwork' };
          break;
        }
        case O.OP_STM: {
          const regs = [];
          for (let i = 0; i < 8; i++) if (d.imm & (1 << i)) regs.push(i);
          get(R(a));
          set(L.A);
          multiStore(regs, d, idx);
          get(L.A);
          c32(4 * regs.length);
          op(W.add);
          set(R(a));
          break;
        }
        case O.OP_LDM: {
          const regs = [];
          for (let i = 0; i < 8; i++) if (d.imm & (1 << i)) regs.push(i);
          get(R(a));
          set(L.A);
          multiLoad(regs.map(R), d, idx);
          if (!(d.imm & (1 << a))) {
            get(L.A);
            c32(4 * regs.length);
            op(W.add);
            set(R(a));
          }
          break;
        }
        case O.OP_NOP:
        case O.OP_BARRIER:
          break;
        case O.OP_SEV:
          call(F.sev);
          break;
        case O.OP_B:
          exit = { kind: 'const', pc: d.imm };
          break;
        case O.OP_BL:
          c32((pc + 4) | 1);
          set(R(14));
          exit = { kind: 'const', pc: d.imm };
          break;
        case O.OP_BCOND:
          exit = { kind: 'cond', cc: a, taken: d.imm, fall: pc + 2 };
          break;
        default:
          throw new Error('jit: unhandled op ' + d.op);
      }
    }

    const n = list.length;
    // cycles for the whole block
    get(L.CYC);
    c64(n);
    op(W.add64);
    set(L.CYC);
    if (!exit) exit = { kind: 'const', pc: end };
    if (isLoop) {
      // keep looping while the slice lasts and nothing is pending
      const budget = () => {
        get(L.CYC);
        get(L.c);
        mem(W.ld64, OFF.limit);
        op(W.lt_u64);
        get(L.c);
        mem(W.ld, OFF.check);
        op(W.eqz);
        op(W.and);
      };
      if (exit.kind === 'cond') {
        cond(exit.cc);
        op(W.if, VOID);
        budget();
        op(W.br_if, 1);
        c32(start);
        set(L.P);
        op(W.else);
        c32(exit.fall);
        set(L.P);
        op(W.end);
      } else {
        budget();
        op(W.br_if, 0);
        c32(start);
        set(L.P);
      }
      op(W.end); // loop
      exit = { kind: 'p' };
    }
    op(W.end); // the body's block
    // epilogue: registers, flags, cycles back to the core
    for (const i of wr) {
      get(L.c);
      get(R(i));
      mem(W.st, OFF.r + 4 * i);
    }
    if (flagsWr.NZ) {
      get(L.c);
      get(L.NZ);
      mem(W.st, OFF.nz);
    }
    if (flagsWr.CF) {
      get(L.c);
      get(L.CF);
      mem(W.st, OFF.cf);
    }
    if (flagsWr.VF) {
      get(L.c);
      get(L.VF);
      mem(W.st, OFF.vf);
    }
    get(L.c);
    get(L.CYC);
    mem(W.st64, OFF.cycles);
    // left early: on from the instruction after the one that stopped it
    get(L.EARLY);
    op(W.if, VOID);
    get(L.c);
    get(L.P);
    mem(W.st, OFF.pc);
    op(W.else);
    switch (exit.kind) {
      case 'const':
        get(L.c);
        c32(exit.pc);
        mem(W.st, OFF.pc);
        break;
      case 'cond':
        get(L.c);
        c32(exit.taken);
        c32(exit.fall);
        cond(exit.cc);
        op(0x1b);
        mem(W.st, OFF.pc);
        break;
      case 'p':
        get(L.c);
        get(L.P);
        mem(W.st, OFF.pc);
        break;
      case 'interwork':
        // EXC_RETURN values go through the core's exception return
        get(L.P);
        c32(28);
        op(W.shr_u);
        c32(15);
        op(W.eq);
        op(W.if, VOID);
        get(L.c);
        c32(pc32(lastPc(list) + lastLen));
        mem(W.st, OFF.pc);
        get(L.c);
        get(L.P);
        call(F.bx);
        op(W.else);
        get(L.c);
        get(L.P);
        c32(~1);
        op(W.and);
        mem(W.st, OFF.pc);
        op(W.end);
        break;
    }
    op(W.end); // early or not
    op(W.end);
    // locals: 26 x i32 (1..26 after the param), i64 cycles, i64 temp
    const fn = [];
    const decls = [2, 26, I32, 2, I64];
    append(fn, decls);
    append(fn, b);
    const sized = [];
    uleb(sized, fn.length);
    append(sized, fn);
    return sized;
  }
  const pc32 = (v) => v | 0;
  const lastPc = (list) => list[list.length - 1].pc;

  function buildModule(bodies) {
    const out = [0x00, 0x61, 0x73, 0x6d, 0x01, 0x00, 0x00, 0x00];
    // types
    const types = [];
    uleb(types, 4);
    types.push(0x60, 1, I32, 0); // (i32) -> ()
    types.push(0x60, 1, I32, 1, I32); // (i32) -> i32
    types.push(0x60, 2, I32, I32, 0); // (i32, i32) -> ()
    types.push(0x60, 0, 0); // () -> ()
    section(out, 1, types);
    // imports
    const imp = [];
    uleb(imp, 1 + N_IMPORTS);
    str(imp, 'e');
    str(imp, 'mem');
    imp.push(0x02, 0x00);
    uleb(imp, 1);
    const fimp = [
      ['rd32', T_RD],
      ['rd16', T_RD],
      ['rd8', T_RD],
      ['wr32', T_WR],
      ['wr16', T_WR],
      ['wr8', T_WR],
      ['inval', T_BLOCK],
      ['bx', T_WR],
      ['sev', T_VOID],
    ];
    for (const [name, t] of fimp) {
      str(imp, 'e');
      str(imp, name);
      imp.push(0x00);
      uleb(imp, t);
    }
    section(out, 2, imp);
    // functions
    const fs = [];
    uleb(fs, bodies.length);
    for (let i = 0; i < bodies.length; i++) uleb(fs, T_BLOCK);
    section(out, 3, fs);
    // exports
    const ex = [];
    uleb(ex, bodies.length);
    bodies.forEach((_, i) => {
      str(ex, 'f' + i);
      ex.push(0x00);
      uleb(ex, N_IMPORTS + i);
    });
    section(out, 7, ex);
    // code
    const code = [];
    uleb(code, bodies.length);
    for (const body of bodies) for (const v of body) code.push(v);
    section(out, 10, code);
    return new Uint8Array(out);
  }

  // compile everything the core has queued; returns the number of new blocks
  function pump() {
    const n = x.rp_jit_req_n();
    if (!n) return 0;
    const t0 = performance.now();
    const reqs = new Uint32Array(x.memory.buffer, x.rp_jit_req_buf() >>> 0, n).slice();
    x.rp_jit_req_clear();
    const blocks = [];
    const seen = new Set();
    for (const pc of reqs) {
      if (seen.has(pc) || failed.has(pc)) continue;
      seen.add(pc);
      const hi = pc >>> 24;
      if (hi !== 0x10 && hi !== 0x20) {
        failed.add(pc);
        continue;
      }
      const { list, end } = scan(pc);
      if (list.length < 2 && !(list.length === 1 && ends(list[0]))) {
        failed.add(pc);
        stats.failed++;
        continue;
      }
      if (!list.length) {
        failed.add(pc);
        stats.failed++;
        continue;
      }
      blocks.push({ pc, end, body: genBlock(pc, list, end) });
    }
    if (!blocks.length) return 0;
    const mod = new WebAssembly.Module(buildModule(blocks.map((b) => b.body)));
    const inst = new WebAssembly.Instance(mod, imports);
    const base = table.grow(blocks.length);
    blocks.forEach((blk, i) => {
      table.set(base + i, inst.exports['f' + i]);
      x.rp_jit_install(blk.pc, base + i, blk.end);
    });
    stats.blocks += blocks.length;
    stats.modules++;
    stats.ms += performance.now() - t0;
    return blocks.length;
  }

  x.rp_jit_enable(1);
  return { pump, stats, scan, genBlock, buildModule, imports };
}
