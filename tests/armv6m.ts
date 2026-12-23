// The Thumb instructions of the Cortex-M0+, written straight from the pseudocode in the ARMv6-M Architecture Reference
// Manual (ARM DDI 0419E, chapter A6), to compare the core with. It's meant to be easy to check against the manual, not
// to be fast. Cycle counts are the RP2040 datasheet's (table "Cortex-M0+ instruction summary").

export interface State {
  /** r0-r12, sp, lr, and the address of the instruction. */
  r: number[];
  n: boolean;
  z: boolean;
  c: boolean;
  v: boolean;
}

export interface Memory {
  /** Both throw Fault for an address with nothing behind it, or one that isn't aligned to `size`. */
  read(address: number, size: 1 | 2 | 4): number;
  write(address: number, size: 1 | 2 | 4, value: number): void;
  /** Whether an address is SIO's, which takes a cycle less. */
  singleCycle(address: number): boolean;
}

/** The instruction ends in a HardFault. */
export class Fault extends Error {}
/** The manual says UNPREDICTABLE, or the instruction isn't about registers and memory: not compared. */
export class Skip extends Error {}

const u32 = (v: number) => v >>> 0;
const bits = (h: number, hi: number, lo: number) => (h >> lo) & ((1 << (hi - lo + 1)) - 1);
const signed = (v: number, width: number) => (v << (32 - width)) >> (32 - width);

/** AddWithCarry() (A2.2.1). */
function addWithCarry(x: number, y: number, carry: boolean) {
  const unsigned = BigInt(u32(x)) + BigInt(u32(y)) + (carry ? 1n : 0n);
  const sum = BigInt(x | 0) + BigInt(y | 0) + (carry ? 1n : 0n);
  const result = Number(unsigned & 0xffffffffn);
  return { result, c: BigInt(result) !== unsigned, v: BigInt(result | 0) !== sum };
}

type Shift = 'LSL' | 'LSR' | 'ASR' | 'ROR';
/** Shift_C() (A6.4.2), with the amount already decoded. */
function shiftC(value: number, type: Shift, amount: number, carry: boolean): { result: number; c: boolean } {
  if (amount === 0) return { result: u32(value), c: carry };
  const v = BigInt(u32(value));
  const n = BigInt(amount);
  switch (type) {
    case 'LSL': {
      const wide = v << n;
      return { result: Number(wide & 0xffffffffn), c: ((wide >> 32n) & 1n) === 1n };
    }
    case 'LSR':
      return { result: Number(v >> n), c: ((v >> (n - 1n)) & 1n) === 1n };
    case 'ASR': {
      const s = BigInt(value | 0);
      return { result: Number(BigInt.asUintN(32, s >> n)), c: ((s >> (n - 1n)) & 1n) === 1n };
    }
    case 'ROR': {
      const m = n % 32n;
      const r = ((v >> m) | (v << (32n - m))) & 0xffffffffn;
      return { result: Number(r), c: r >> 31n === 1n };
    }
  }
}

/** ConditionPassed() (A6.3.1). */
function passed(s: State, cond: number): boolean {
  const base = [s.z, s.c, s.n, s.v, s.c && !s.z, s.n === s.v, s.n === s.v && !s.z, true][cond >> 1];
  return cond & 1 && cond !== 15 ? !base : base;
}

/**
 * Runs the instruction `h` (and `h2`, its second half if it has 32 bits) at r[15], and returns the cycles it takes.
 * On a Fault the state is as before it, but for the memory a store-multiple had already written.
 */
export function execute(s: State, mem: Memory, h: number, h2: number): number {
  const { r } = s;
  const at = r[15];
  const PC = at + 4; // as an operand
  let next = at + 2;
  let cycles = 1;
  const R = (i: number) => (i === 15 ? PC : r[i]);
  const setNZ = (v: number) => {
    s.n = v >>> 31 === 1;
    s.z = u32(v) === 0;
  };
  const set = (d: number, v: number) => {
    r[d] = u32(v);
  };
  const logical = (d: number, v: number) => {
    set(d, v);
    setNZ(v);
  };
  const add = (d: number | null, x: number, y: number, carry: boolean) => {
    const a = addWithCarry(x, y, carry);
    if (d !== null) set(d, a.result);
    setNZ(a.result);
    s.c = a.c;
    s.v = a.v;
  };
  const shift = (d: number, value: number, type: Shift, amount: number) => {
    const a = shiftC(value, type, amount, s.c);
    logical(d, a.result);
    s.c = a.c;
  };
  const load = (d: number, address: number, size: 1 | 2 | 4, sign = false) => {
    const v = mem.read(u32(address), size);
    set(d, sign ? signed(v, size * 8) : v);
    cycles = mem.singleCycle(u32(address)) ? 1 : 2;
  };
  const store = (d: number, address: number, size: 1 | 2 | 4) => {
    mem.write(u32(address), size, size === 4 ? r[d] : r[d] & (2 ** (8 * size) - 1));
    cycles = mem.singleCycle(u32(address)) ? 1 : 2;
  };
  const branch = (address: number, takes: number) => {
    next = u32(address & ~1);
    cycles = takes;
  };
  /** BXWritePC() and BLXWritePC(): bit 0 clear would leave Thumb state, and the next instruction faults. */
  const interwork = (address: number, takes: number) => {
    if (address >>> 28 === 15) throw new Skip(); // EXC_RETURN in Handler mode, no memory there in Thread mode
    if (!(address & 1)) throw new Skip(); // the fault is the next instruction's
    branch(address, takes);
  };
  const [d, n, m] = [bits(h, 2, 0), bits(h, 5, 3), bits(h, 8, 6)];
  const d8 = bits(h, 10, 8);
  const imm5 = bits(h, 10, 6);
  const imm8 = h & 0xff;
  const listed = Array.from({ length: 8 }, (_, i) => i).filter((i) => (h >> i) & 1);

  const undefined32 = () => {
    throw new Fault();
  };

  if (h >>> 11 === 0b11110) {
    // 32-bit (A5.3): BL, MSR, MRS and the barriers
    if ((h2 & 0xd000) === 0xd000) {
      const sign = bits(h, 10, 10);
      const i1 = 1 ^ bits(h2, 13, 13) ^ sign;
      const i2 = 1 ^ bits(h2, 11, 11) ^ sign;
      const imm = (sign << 24) | (i1 << 23) | (i2 << 22) | (bits(h, 9, 0) << 12) | (bits(h2, 10, 0) << 1);
      r[14] = u32(PC | 1);
      branch(PC + signed(imm, 25), 3);
    } else if ((h2 & 0xd000) === 0x8000 && (h & 0x0780) === 0x0380) throw new Skip(); // MSR, MRS, barriers: elsewhere
    else undefined32();
  } else if (h >>> 11 > 0b11100) undefined32();
  else
    switch (h >>> 12) {
      case 0b0000:
      case 0b0001: {
        // Shift (immediate), add, subtract (A5.2.1)
        const op = bits(h, 12, 11);
        if (op === 0) {
          if (imm5) shift(d, r[n], 'LSL', imm5);
          else logical(d, r[n]); // MOVS Rd, Rm
        } else if (op === 1) shift(d, r[n], 'LSR', imm5 || 32);
        else if (op === 2) shift(d, r[n], 'ASR', imm5 || 32);
        else {
          const y = h & 0x400 ? m : r[m];
          if (h & 0x200) add(d, r[n], ~y, true);
          else add(d, r[n], y, false);
        }
        break;
      }
      case 0b0010:
        if (h & 0x800) add(null, r[d8], ~imm8, true); // CMP
        else logical(d8, imm8); // MOVS
        break;
      case 0b0011:
        if (h & 0x800) add(d8, r[d8], ~imm8, true);
        else add(d8, r[d8], imm8, false);
        break;
      case 0b0100:
        if (h & 0x800) {
          load(d8, (PC & ~3) + imm8 * 4, 4); // LDR (literal)
          break;
        }
        if (!(h & 0x400)) {
          // Data processing (A5.2.2)
          const x = r[d];
          const y = r[n];
          switch (bits(h, 9, 6)) {
            case 0: logical(d, x & y); break;
            case 1: logical(d, x ^ y); break;
            case 2: shift(d, x, 'LSL', y & 0xff); break;
            case 3: shift(d, x, 'LSR', y & 0xff); break;
            case 4: shift(d, x, 'ASR', y & 0xff); break;
            case 5: add(d, x, y, s.c); break;
            case 6: add(d, x, ~y, s.c); break;
            case 7: shift(d, x, 'ROR', y & 0xff); break;
            case 8: setNZ(x & y); break;
            case 9: add(d, ~y, 0, true); break; // RSBS Rd, Rn, #0
            case 10: add(null, x, ~y, true); break;
            case 11: add(null, x, y, false); break;
            case 12: logical(d, x | y); break;
            case 13: logical(d, Math.imul(x, y)); break;
            case 14: logical(d, x & ~y); break;
            case 15: logical(d, ~y); break;
          }
          break;
        }
        {
          // Special data instructions, branch and exchange (A5.2.3)
          const dn = d | (bits(h, 7, 7) << 3);
          const rm = bits(h, 6, 3);
          const op = bits(h, 9, 8);
          if (op === 0 || op === 2) {
            if (op === 0 && dn === 15 && rm === 15) throw new Skip();
            const v = op === 0 ? R(dn) + R(rm) : R(rm);
            if (dn === 15) branch(v, 2);
            else set(dn, dn === 13 ? v & ~3 : v);
          } else if (op === 1) {
            if ((dn < 8 && rm < 8) || dn === 15 || rm === 15) throw new Skip();
            add(null, r[dn], ~r[rm], true);
          } else {
            if (h & 7 || rm === 15) throw new Skip();
            const to = r[rm];
            if (h & 0x80) {
              interwork(to, 2);
              r[14] = u32((at + 2) | 1);
            } else interwork(to, 2);
          }
        }
        break;
      case 0b0101: {
        // Load and store, register offset (A5.2.4)
        const address = r[n] + r[m];
        switch (bits(h, 11, 9)) {
          case 0: store(d, address, 4); break;
          case 1: store(d, address, 2); break;
          case 2: store(d, address, 1); break;
          case 3: load(d, address, 1, true); break;
          case 4: load(d, address, 4); break;
          case 5: load(d, address, 2); break;
          case 6: load(d, address, 1); break;
          case 7: load(d, address, 2, true); break;
        }
        break;
      }
      case 0b0110:
        if (h & 0x800) load(d, r[n] + imm5 * 4, 4);
        else store(d, r[n] + imm5 * 4, 4);
        break;
      case 0b0111:
        if (h & 0x800) load(d, r[n] + imm5, 1);
        else store(d, r[n] + imm5, 1);
        break;
      case 0b1000:
        if (h & 0x800) load(d, r[n] + imm5 * 2, 2);
        else store(d, r[n] + imm5 * 2, 2);
        break;
      case 0b1001:
        if (h & 0x800) load(d8, r[13] + imm8 * 4, 4);
        else store(d8, r[13] + imm8 * 4, 4);
        break;
      case 0b1010:
        set(d8, (h & 0x800 ? r[13] : PC & ~3) + imm8 * 4);
        break;
      case 0b1011: {
        // Miscellaneous (A5.2.5)
        const op = bits(h, 11, 5);
        if (op >> 2 === 0) set(13, r[13] + (h & 0x7f) * 4);
        else if (op >> 2 === 1) set(13, r[13] - (h & 0x7f) * 4);
        else if (op >> 3 === 0b0010) {
          const v = r[n];
          set(d, [signed(v, 16), signed(v, 8), v & 0xffff, v & 0xff][bits(h, 7, 6)]);
        } else if (op >> 4 === 0b010 || op >> 4 === 0b110) {
          const other = !!(h & 0x100);
          const count = listed.length + (other ? 1 : 0);
          if (!count) throw new Skip();
          if (op >> 4 === 0b010) {
            const base = r[13] - 4 * count;
            [...listed, ...(other ? [14] : [])].forEach((i, k) => mem.write(u32(base + 4 * k), 4, r[i]));
            set(13, base);
            cycles = 1 + count;
          } else {
            const base = r[13];
            const got = Array.from({ length: count }, (_, k) => mem.read(u32(base + 4 * k), 4));
            if (other) interwork(got[count - 1], 3 + count);
            else cycles = 1 + count;
            listed.forEach((i, k) => set(i, got[k]));
            set(13, base + 4 * count);
          }
        } else if (op === 0b0110011) {
          throw new Skip(); // CPS
        } else if (op >> 3 === 0b1010) {
          const v = r[n];
          const swap16 = ((v & 0x00ff00ff) << 8) | ((v >>> 8) & 0x00ff00ff);
          const kind = bits(h, 7, 6);
          if (kind === 2) throw new Fault();
          set(d, [(swap16 << 16) | (swap16 >>> 16), swap16, 0, signed(swap16 & 0xffff, 16)][kind]);
        } else if (op >> 3 === 0b1110) throw new Skip(); // BKPT
        else if (op >> 3 === 0b1111) {
          if (h & 15) throw new Fault();
          const hint = bits(h, 7, 4);
          if (hint >= 2 && hint <= 4) throw new Skip(); // WFE, WFI, SEV
        } else throw new Fault();
        break;
      }
      case 0b1100: {
        if (!listed.length) throw new Skip();
        const base = r[d8];
        if (h & 0x800) {
          const got = listed.map((_, k) => mem.read(u32(base + 4 * k), 4));
          listed.forEach((i, k) => set(i, got[k]));
          if (!listed.includes(d8)) set(d8, base + 4 * listed.length);
        } else {
          if (listed.includes(d8) && listed[0] !== d8) throw new Skip(); // the base stored is UNKNOWN
          listed.forEach((i, k) => mem.write(u32(base + 4 * k), 4, r[i]));
          set(d8, base + 4 * listed.length);
        }
        cycles = 1 + listed.length;
        break;
      }
      case 0b1101: {
        const cond = bits(h, 11, 8);
        if (cond === 14) throw new Fault(); // UDF
        if (cond === 15) throw new Skip(); // SVC
        if (passed(s, cond)) branch(PC + signed(imm8, 8) * 2, 2);
        break;
      }
      case 0b1110:
        branch(PC + signed(h & 0x7ff, 11) * 2, 2);
        break;
    }
  if (h >>> 11 === 0b11110) cycles = 3;
  r[15] = next;
  return cycles;
}
