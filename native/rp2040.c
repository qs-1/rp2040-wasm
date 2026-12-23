// RP2040 emulator core, compiled to WebAssembly.
//
// Both Cortex-M0+ cores run the real boot ROM and then the program in flash. An
// instruction takes the cycles the datasheet gives it (op_cycles); waiting for the
// flash, or for a RAM bank something else is using, isn't modelled. The
// peripherals (chip/*.c) are timed in clk_sys
// cycles on one scheduler, and every change to what the pins drive is noted with
// its moment, so the circuit around the chip sees each edge when it happens. The
// host runs the chip a stretch at a time and it stops early where a pin the
// circuit is watching changes.


#include <stdint.h>

typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
typedef int8_t i8;
typedef int16_t i16;
typedef int32_t i32;
typedef int64_t i64;

#define EXPORT(name) __attribute__((export_name(#name)))
#define INLINE static inline __attribute__((always_inline))
#define NOINLINE __attribute__((noinline))

void *memset(void *d, int c, unsigned long n) {
  u8 *p = d;
  while (n--) *p++ = (u8)c;
  return d;
}
void *memcpy(void *d, const void *s, unsigned long n) {
  u8 *p = d;
  const u8 *q = s;
  while (n--) *p++ = *q++;
  return d;
}
void *memmove(void *d, const void *s, unsigned long n) {
  u8 *p = d;
  const u8 *q = s;
  if (p < q) {
    while (n--) *p++ = *q++;
  } else {
    p += n;
    q += n;
    while (n--) *--p = *--q;
  }
  return d;
}

// ---------------------------------------------------------------- memory

#define FLASH_SIZE (2u * 1024 * 1024)
#define SRAM_SIZE 0x42000u
#define ROM_SIZE 0x4000u
#define XIPRAM_SIZE 0x4000u
#define USBRAM_SIZE 0x1000u

static u8 flash[FLASH_SIZE];
static u8 sram[SRAM_SIZE];
static u8 rom[ROM_SIZE];
static u8 xipram[XIPRAM_SIZE];
static u8 usbram[USBRAM_SIZE];

INLINE u32 ld32(const u8 *p) { return *(const u32 *)p; }
INLINE u16 ld16(const u8 *p) { return *(const u16 *)p; }
INLINE void st32(u8 *p, u32 v) { *(u32 *)p = v; }
INLINE void st16(u8 *p, u16 v) { *(u16 *)p = v; }

// ---------------------------------------------------------------- decoded instructions

typedef struct {
  u8 op, a, b, c;
  u32 imm;
} Dec;

static Dec dflash[FLASH_SIZE / 2];
static Dec dsram[SRAM_SIZE / 2];
static Dec drom[ROM_SIZE / 2];
static Dec dxip[XIPRAM_SIZE / 2];

enum {
  OP_NONE = 0,  // not decoded yet
  OP_LSL_I, OP_LSR_I, OP_ASR_I, OP_ADD_R, OP_SUB_R, OP_ADD_I3, OP_SUB_I3,
  OP_MOV_I, OP_CMP_I, OP_ADD_I8, OP_SUB_I8,
  OP_AND, OP_EOR, OP_LSL_R, OP_LSR_R, OP_ASR_R, OP_ADC, OP_SBC, OP_ROR,
  OP_TST, OP_RSB, OP_CMP_R, OP_CMN, OP_ORR, OP_MUL, OP_BIC, OP_MVN,
  OP_ADD_HI, OP_CMP_HI, OP_MOV_HI, OP_BX, OP_BLX,
  OP_LDR_LIT,
  OP_STR_R, OP_STRH_R, OP_STRB_R, OP_LDRSB_R, OP_LDR_R, OP_LDRH_R, OP_LDRB_R, OP_LDRSH_R,
  OP_STR_I, OP_LDR_I, OP_STRB_I, OP_LDRB_I, OP_STRH_I, OP_LDRH_I,
  OP_STR_SP, OP_LDR_SP, OP_ADR, OP_ADD_SPI, OP_ADDSP, OP_SUBSP,
  OP_SXTH, OP_SXTB, OP_UXTH, OP_UXTB, OP_PUSH, OP_POP, OP_CPSIE, OP_CPSID,
  OP_REV, OP_REV16, OP_REVSH, OP_BKPT, OP_NOP, OP_WFE, OP_WFI, OP_SEV,
  OP_STM, OP_LDM, OP_BCOND, OP_SVC, OP_UDF, OP_B, OP_BL, OP_MSR, OP_MRS, OP_BARRIER,
  OP_MOVS_R, // LSL #0 alias: MOVS rd, rm
  OP_JIT,    // compiled block: imm = function table index, a = address top byte it was compiled for
};

// Cycles each takes (datasheet 2.4.3.3), where that's not 1. A conditional branch takes one more if it's taken, those
// with a list one more for each of it (Dec.c; three for a POP's pc), and a load or store one less at the single-cycle
// port (SIO).
static const u8 op_cycles[256] = {
  [OP_NONE ... OP_ADD_HI] = 1, [OP_CMP_HI ... OP_MOV_HI] = 1, [OP_BX] = 2, [OP_BLX] = 2,
  [OP_LDR_LIT ... OP_LDR_SP] = 2, [OP_ADR ... OP_NOP] = 1, [OP_WFE] = 2, [OP_WFI] = 2, [OP_SEV] = 1,
  [OP_STM ... OP_UDF] = 1, [OP_B] = 2, [OP_BL] = 3, [OP_MSR] = 3, [OP_MRS] = 3, [OP_BARRIER] = 3,
  [OP_MOVS_R] = 1, [OP_JIT] = 1,
};
#define EXCEPTION_CYCLES 15  // to a handler's first instruction

// ---------------------------------------------------------------- cores

enum { RUN = 0, SLEEP_WFI, SLEEP_WFE, HALTED };

typedef struct {
  u32 accum[2], base[3], ctrl[2];
} Interp;

typedef struct {
  u32 r[16];
  u32 pc;
  u32 nz;  // N = bit 31, Z = (nz == 0)
  u32 cf, vf;
  u32 msp, psp, primask, control, ipsr, vtor;
  u64 cycles, limit;
  u64 instructions;
  int state, event, check, id;
  // NVIC / SCB
  u32 nvic_enable, nvic_pending, ipr[8], shpr2, shpr3, scr;
  int pendsv, pendst;
  u64 active;  // bit per exception number
  u32 active_irq;
  // SysTick
  u32 syst_csr, syst_rvr, syst_cvr;
  u64 syst_at, syst_us;  // when it was last counted on to, in cycles and in microseconds
  // SIO per core
  u32 div_dividend, div_divisor, div_quot, div_rem, div_csr;
  Interp interp[2];
  // core 1 boot handshake
  int boot_seq;
  u32 boot_vals[3];
  u32 halt_reason;
  // Stores it has made, counted; and cycles to move on by once the read being served returns (idle_seen).
  u32 stores;
  u64 skip;
  // The read it keeps coming back to while waiting in a loop, and how things stood there the last time round.
  u32 idle_pc, idle_addr, idle_val, idle_stores, idle_have, idle_others;
  u32 idle_r[15], idle_nz, idle_cf, idle_vf;
  u32 lines;     // its interrupt lines, as update_irqs last found them
  u32 pendnmi;
  u32 no_thumb;  // it went to an even address: ARM code, which it can't run (EPSR.T is clear)
  u32 faulted;   // set for compiled code when an access it made faulted, and the exception has been taken
  u64 idle_t, idle_until;
  // Cycles it went past without running them, waiting in a loop; and the part of a cycle `slowed` is owed.
  u64 idled;
  u32 owed;
} Core;

static Core cores[2];

// ---------------------------------------------------------------- global state

static u64 now;  // cycles of the slowest core at the last slice boundary
static u32 clk_sys_hz = 12000000;
static u32 hz_override;
static u64 time_base_cycles, time_base_us;

static u32 apb[0x70000 / 4];     // backing store for plain APB registers
static u32 ahb_misc[0x10000 / 4];  // USB regs, PIO, misc

static u32 resets_reset = 0x01ffffff;
static u32 psm_frce_off;

// What made a core fault: the last time, and how often.
enum {
  FAULT_READ = 1, FAULT_WRITE, FAULT_ALIGN,  // a data access: nothing at the address, or it isn't aligned
  FAULT_FETCH, FAULT_UNDEFINED, FAULT_ARM,   // an instruction: nothing there, not one, or ARM code
  FAULT_SVC, FAULT_STACK, FAULT_VECTOR,      // SVC where it can't be taken; an exception's stacking; its vector
};
static struct { u32 n, core, pc, addr, why; } fault;
// Set (to one of the first three) by an access that goes nowhere, for whoever made it to look at and clear.
static u32 bus_error;

// unmapped access diagnostics
static u32 bad_count, bad_addr, bad_pc;

// short trace of recent PCs for debugging
static u32 trace_pc[64], trace_r[64][4];
static u32 trace_pos, trace_on;
static u32 watch_pc = 1, watch_n, watch_r[64][8];
static u32 prof_on, prof_n, prof_pc[65536];

// FIFOs: fifo[c] carries words from core c to the other core
static u32 fifo[2][8];
static u32 fifo_head[2], fifo_count[2];
static u32 fifo_err[2];  // per reading core: bit2 WOF, bit3 ROE
static u32 spinlocks;

// ---------------------------------------------------------------- time

INLINE u32 hz_eff(void) { return hz_override ? hz_override : clk_sys_hz; }

// The core that changes the clock can be a cycle or two past `now`, in the middle of an instruction: the time counted
// from starts there, and `now` may still be before it.
static u64 cycles_to_us(u64 cyc) {
  if (cyc <= time_base_cycles) return time_base_us;
  return time_base_us + (cyc - time_base_cycles) * 1000000ull / hz_eff();
}
static void rebase_time(u64 at) {
  time_base_us = cycles_to_us(at);
  time_base_cycles = at;
}
static u64 us_to_cycles(u64 us) {
  if (us <= time_base_us) return time_base_cycles;
  return time_base_cycles + ((us - time_base_us) * hz_eff() + 999999) / 1000000ull;
}

static Core *cur;  // core doing the current bus access (NULL for DMA and events)
#include "chip/chip.h"

// ---------------------------------------------------------------- bus

// SRAM chunks (32 bytes) holding decoded or compiled code. A write to one
// drops the decode cache from 256 bytes before it (a compiled block that
// starts there can run into the chunk) up to its end.
#define CODE_SHIFT 5
#define CODE_BACK 8
static u8 code_page[(SRAM_SIZE >> CODE_SHIFT) + 1];
static u32 code_inval_count, code_inval_hist[(SRAM_SIZE >> 8) + 1];
static NOINLINE void inval_code_page(u32 off) {
  u32 pg = off >> CODE_SHIFT;
  code_inval_hist[off >> 8]++;
  u32 from = pg >= CODE_BACK ? pg - CODE_BACK : 0;
  for (u32 p = from; p <= pg; p++) code_page[p] = 0;
  memset(&dsram[from << (CODE_SHIFT - 1)], 0, ((pg - from + 1) << (CODE_SHIFT - 1)) * sizeof(Dec));
  // A compiled block that wrote it stops there: what follows may be what it changed.
  cores[0].check = cores[1].check = 1;
  code_inval_count++;
}
INLINE void inval_sram(u32 off) {
  if (code_page[off >> CODE_SHIFT]) inval_code_page(off);
}

static u32 first_bad_addr, first_bad_pc, first_bad_lr, first_bad_core;
static u64 first_bad_instr;
static void bad(u32 a, u32 why) {
  bus_error = why;
  if (!bad_count) trace_on = 0;
  if (!bad_count && cur) {
    first_bad_addr = a;
    first_bad_pc = cur->pc;
    first_bad_lr = cur->r[14];
    first_bad_core = (u32)cur->id;
    first_bad_instr = cur->cycles;
  }
  bad_count++;
  bad_addr = a;
  bad_pc = cur ? cur->pc : 0;
}

// Where in `sram` address `a` is, or ~0. From 0x21000000 the first four banks are one after the other, where from
// 0x20000000 they take turns, a word each (2.6.2).
INLINE u32 sram_at(u32 a) {
  u32 off = a & 0xffffff;
  if (a >> 24 == 0x20) return off < SRAM_SIZE ? off : ~0u;
  if (a >> 24 == 0x21 && off < 0x40000) return (off & 0xfffc) << 2 | (off >> 16) << 2 | (off & 3);
  return ~0u;
}

static void idle_seen(Core *c, u32 a, u32 v);
// (Nothing waits on the interpolators: what they give is the core's own doing.)
INLINE void idle_look(Core *c, u32 a, u32 v) { if ((a ^ 0xd0000080u) >= 0x80u) idle_seen(c, a, v); }

INLINE u32 rotr(u32 v, u32 n) { return v >> n | v << ((32 - n) & 31); }
// Whether an access of 1 << `size` bytes at `off` is aligned and within the first `n`: both at once.
#define WITHIN(off, size, n) (rotr(off, size) < (n) >> (size))

// The flash's controller and its cache have the aliases that set, clear and flip bits, as the peripherals do.
static u32 xip_reg_read(u32 a) { return a >> 24 == 0x14 ? xip_ctrl_read(a & 0xff) : ssi_read(a & 0xff); }
static void xip_reg_write(u32 a, u32 v) {
  u32 alias = (a >> 12) & 3;
  if (alias) {
    u32 was = xip_reg_read(a);
    v = alias == 1 ? was ^ v : alias == 2 ? was | v : was & ~v;
  }
  if (a >> 24 == 0x14) xip_ctrl_write(a & 0xff, v);
  else ssi_write(a & 0xff, v);
}
// The cache is RAM at 0x15000000 while it isn't in use as a cache (CTRL.EN) and has power (POWER_DOWN).
static u32 xip_ram_off(void);
// Writes to the flash's addresses do nothing: to the first alias, or if CTRL.ERR_BADWRITE says so to the others too.
static u32 xip_writable(u32 a);

// Whether there's a peripheral at `a`, 0x4 or 0x5 at the top. DMA doesn't reach the cores' own (0xd and 0xe).
INLINE u32 periph_there(u32 a) { return a - 0x40000000u < 0x70000 || a - 0x50000000u < 0x500000; }
INLINE u32 ppb_there(u32 a) { return cur && a < 0xe0100000u && (cur->ipsr || !(cur->control & 1)); }

static NOINLINE u32 slow_read32(u32 a) {
  if (a & 3) {
    bad(a, FAULT_ALIGN);
    return 0;
  }
  switch (a >> 28) {
    case 0x0:
      if (a < ROM_SIZE) return ld32(rom + a);
      break;
    case 0x1: {
      u32 hi = a >> 24;
      if (hi <= 0x13) return ld32(flash + (a & (FLASH_SIZE - 1)));  // over again, past its size
      if (hi == 0x15 && !xip_ram_off()) return ld32(xipram + (a & (XIPRAM_SIZE - 1)));
      if (hi == 0x14 || hi == 0x18) return xip_reg_read(a);
      break;
    }
    case 0x2: {
      u32 off = sram_at(a);
      if (off != ~0u) return ld32(sram + off);
      break;
    }
    case 0x4:
    case 0x5:
      if (periph_there(a)) return periph_read(a);
      break;
    case 0xd:
      if (cur) return sio_read(cur, a);
      break;
    case 0xe:
      if (ppb_there(a)) return ppb_read(cur, a);
      break;
  }
  bad(a, FAULT_READ);
  return 0;
}

static NOINLINE void slow_write32(u32 a, u32 v) {
  if (cur) cur->stores++;
  if (a & 3) {
    bad(a, FAULT_ALIGN);
    return;
  }
  switch (a >> 28) {
    case 0x0:
      if (a < ROM_SIZE) return;  // no effect, and no fault (2.6.1)
      break;
    case 0x1: {
      u32 hi = a >> 24;
      if (hi == 0x15 && !xip_ram_off()) {
        u32 off = a & (XIPRAM_SIZE - 1);
        st32(xipram + off, v);
        dxip[off >> 1].op = 0;
        dxip[(off >> 1) + 1].op = 0;
        if (off >> 1) dxip[(off >> 1) - 1].op = 0;
        return;
      }
      if (hi == 0x14 || hi == 0x18) {
        xip_reg_write(a, v);
        return;
      }
      if (xip_writable(a)) return;
      break;
    }
    case 0x2: {
      u32 off = sram_at(a);
      if (off != ~0u) {
        st32(sram + off, v);
        inval_sram(off);
        return;
      }
      break;
    }
    case 0x4:
    case 0x5:
      if (!periph_there(a)) break;
      periph_write(a, v);
      return;
    case 0xd:
      if (!cur) break;
      sio_write(cur, a, v);
      return;
    case 0xe:
      if (!ppb_there(a)) break;
      ppb_write(cur, a, v);
      return;
  }
  bad(a, FAULT_WRITE);
}

static NOINLINE u32 slow_read16(u32 a) {
  if (a & 1) {
    bad(a, FAULT_ALIGN);
    return 0;
  }
  return (slow_read32(a & ~3u) >> ((a & 2) * 8)) & 0xffff;
}
static NOINLINE u32 slow_read8(u32 a) { return (slow_read32(a & ~3u) >> ((a & 3) * 8)) & 0xff; }

static NOINLINE void slow_write16(u32 a, u32 v) {
  if (cur) cur->stores++;
  if (a & 1) {
    bad(a, FAULT_ALIGN);
    return;
  }
  u32 t = a >> 28;
  if (t == 2) {
    u32 off = sram_at(a);
    if (off != ~0u) {
      st16(sram + off, (u16)v);
      inval_sram(off);
      return;
    }
  }
  if (a >> 24 == 0x15 && !xip_ram_off()) {
    u32 off = a & (XIPRAM_SIZE - 1);
    st16(xipram + off, (u16)v);
    dxip[off >> 1].op = 0;
    if (off >> 1) dxip[(off >> 1) - 1].op = 0;
    return;
  }
  if (a >= 0x50100000u && a < 0x50101000u) {
    st16(usbram + (a & 0xffe), (u16)v);
    usb_ram_stored(a & 0xffe);
    return;
  }
  if (t == 0xd || t == 0xe || t == 4 || t == 5) {
    // narrow writes to peripherals are replicated across the word
    v &= 0xffff;
    slow_write32(a & ~3u, v | (v << 16));
    return;
  }
  if (a < ROM_SIZE || xip_writable(a)) return;
  bad(a, FAULT_WRITE);
}

static NOINLINE void slow_write8(u32 a, u32 v) {
  if (cur) cur->stores++;
  u32 t = a >> 28;
  if (t == 2) {
    u32 off = sram_at(a);
    if (off != ~0u) {
      sram[off] = (u8)v;
      inval_sram(off & ~1u);
      return;
    }
  }
  if (a >> 24 == 0x15 && !xip_ram_off()) {
    u32 off = a & (XIPRAM_SIZE - 1);
    xipram[off] = (u8)v;
    dxip[off >> 1].op = 0;
    if (off >> 1) dxip[(off >> 1) - 1].op = 0;
    return;
  }
  if (a >= 0x50100000u && a < 0x50101000u) {
    usbram[a & 0xfff] = (u8)v;
    usb_ram_stored(a & 0xfff);
    return;
  }
  if (t == 0xd || t == 0xe || t == 4 || t == 5) {
    v &= 0xff;
    slow_write32(a & ~3u, v * 0x01010101u);
    return;
  }
  if (a < ROM_SIZE || xip_writable(a)) return;
  bad(a, FAULT_WRITE);
}

// Fast paths: SRAM (0x20xxxxxx) and flash (0x10xxxxxx) inline.
INLINE u32 rd32(u32 a) {
  u32 off = a - 0x20000000u;
  if (WITHIN(off, 2, SRAM_SIZE)) return ld32(sram + off);
  off = a - 0x10000000u;
  if (WITHIN(off, 2, FLASH_SIZE)) return ld32(flash + off);
  return slow_read32(a);
}
INLINE u32 rd16(u32 a) {
  u32 off = a - 0x20000000u;
  if (WITHIN(off, 1, SRAM_SIZE)) return ld16(sram + off);
  off = a - 0x10000000u;
  if (WITHIN(off, 1, FLASH_SIZE)) return ld16(flash + off);
  return slow_read16(a);
}
INLINE u32 rd8(u32 a) {
  u32 off = a - 0x20000000u;
  if (off < SRAM_SIZE) return sram[off];
  off = a - 0x10000000u;
  if (off < FLASH_SIZE) return flash[off];
  return slow_read8(a);
}
INLINE void wr32(u32 a, u32 v) {
  u32 off = a - 0x20000000u;
  if (WITHIN(off, 2, SRAM_SIZE)) {
    if (cur) cur->stores++;
    st32(sram + off, v);
    inval_sram(off);
    return;
  }
  slow_write32(a, v);
}
INLINE void wr16(u32 a, u32 v) {
  u32 off = a - 0x20000000u;
  if (WITHIN(off, 1, SRAM_SIZE)) {
    if (cur) cur->stores++;
    st16(sram + off, (u16)v);
    inval_sram(off);
    return;
  }
  slow_write16(a, v);
}
INLINE void wr8(u32 a, u32 v) {
  u32 off = a - 0x20000000u;
  if (off < SRAM_SIZE) {
    if (cur) cur->stores++;
    sram[off] = (u8)v;
    inval_sram(off & ~1u);
    return;
  }
  slow_write8(a, v);
}

// ---------------------------------------------------------------- SIO

static void fifo_push(int from, u32 v) {
  if (fifo_count[from] >= 8) {
    fifo_err[from] |= 4;  // WOF, seen by the writer
    update_irqs();
    return;
  }
  fifo[from][(fifo_head[from] + fifo_count[from]) & 7] = v;
  fifo_count[from]++;
  update_irqs();
}

// What a lane's shift and mask make of an accumulator, and whether the mask took any ones off its top (OVERF).
static u32 interp_lane(Interp *ip, int lane, u32 *over) {
  u32 ctrl = ip->ctrl[lane];
  u32 shifted = ip->accum[lane ^ ((ctrl >> 16) & 1)] >> (ctrl & 31);
  u32 lsb = (ctrl >> 5) & 31, msb = (ctrl >> 10) & 31;
  u32 above = msb == 31 ? 0 : ~0u << (msb + 1);
  u32 v = shifted & ~above & (~0u << lsb);
  *over = (shifted & above) != 0;
  if (((ctrl >> 15) & 1) && ((v >> msb) & 1)) v |= above;
  return v;
}

static void interp_results(Interp *ip, int is_interp1, u32 res[3], u32 sm[2]) {
  u32 over;
  u32 v0 = sm[0] = interp_lane(ip, 0, &over), v1 = sm[1] = interp_lane(ip, 1, &over);
  u32 c0 = ip->ctrl[0], c1 = ip->ctrl[1];
  int blend = !is_interp1 && ((c0 >> 21) & 1);
  int clamp = is_interp1 && ((c0 >> 22) & 1);
  if (blend) {
    u32 alpha = v1 & 0xff;
    i64 diff = ((c1 >> 15) & 1) ? (i64)(i32)ip->base[1] - (i64)(i32)ip->base[0] : (i64)ip->base[1] - (i64)ip->base[0];
    res[0] = alpha;
    res[1] = (u32)((i64)ip->base[0] + ((diff * (i64)alpha) >> 8));
    res[2] = ip->base[2] + v0;
    return;
  }
  res[0] = ip->base[0] + ((c0 >> 18) & 1 ? ip->accum[(c0 >> 16) & 1] : v0);
  res[1] = ip->base[1] + ((c1 >> 18) & 1 ? ip->accum[1 ^ ((c1 >> 16) & 1)] : v1);
  res[2] = ip->base[2] + v0 + v1;
  if (clamp) {
    if ((c0 >> 15) & 1)
      res[0] = (i32)v0 < (i32)ip->base[0] ? ip->base[0] : (i32)v0 > (i32)ip->base[1] ? ip->base[1] : v0;
    else
      res[0] = v0 < ip->base[0] ? ip->base[0] : v0 > ip->base[1] ? ip->base[1] : v0;
  }
}
// A result as a core reads it: FORCE_MSB is on the bus only, not in what a POP writes back.
static u32 interp_bus(Interp *ip, const u32 res[3], int i) {
  return i < 2 ? res[i] | ((ip->ctrl[i] >> 19) & 3) << 28 : res[2];
}

static u32 interp_read(Interp *ip, int is1, u32 off) {
  u32 res[3], sm[2];
  switch (off) {
    case 0x00: return ip->accum[0];
    case 0x04: return ip->accum[1];
    case 0x08: return ip->base[0];
    case 0x0c: return ip->base[1];
    case 0x10: return ip->base[2];
    case 0x14: case 0x18: case 0x1c: {
      interp_results(ip, is1, res, sm);
      u32 a0 = ((ip->ctrl[0] >> 17) & 1) ? res[1] : res[0];
      u32 a1 = ((ip->ctrl[1] >> 17) & 1) ? res[0] : res[1];
      ip->accum[0] = a0;
      ip->accum[1] = a1;
      took();
      return interp_bus(ip, res, (off - 0x14) >> 2);
    }
    case 0x20: case 0x24: case 0x28:
      interp_results(ip, is1, res, sm);
      return interp_bus(ip, res, (off - 0x20) >> 2);
    case 0x2c: {
      u32 o0, o1;
      interp_lane(ip, 0, &o0);
      interp_lane(ip, 1, &o1);
      return ip->ctrl[0] | o0 << 23 | o1 << 24 | (o0 | o1) << 25;
    }
    case 0x30: return ip->ctrl[1];
    case 0x34: interp_results(ip, is1, res, sm); return sm[0];
    case 0x38: interp_results(ip, is1, res, sm); return sm[1];
  }
  return 0;
}

static void interp_write(Interp *ip, int is1, u32 off, u32 v) {
  switch (off) {
    case 0x00: ip->accum[0] = v; break;
    case 0x04: ip->accum[1] = v; break;
    case 0x08: ip->base[0] = v; break;
    case 0x0c: ip->base[1] = v; break;
    case 0x10: ip->base[2] = v; break;
    case 0x14: case 0x18: case 0x1c: case 0x20: case 0x24: case 0x28: break;
    case 0x2c: ip->ctrl[0] = v & (is1 ? 0x5fffff : 0x3fffff); break;
    case 0x30: ip->ctrl[1] = v & 0x1fffff; break;
    case 0x34: ip->accum[0] += v; break;
    case 0x38: ip->accum[1] += v; break;
    case 0x3c: {
      // Each half has its lane's sign; blending, lane 1's (2.3.1.8).
      u32 lo = v & 0xffff, hi = v >> 16, blend = !is1 && ((ip->ctrl[0] >> 21) & 1);
      if ((ip->ctrl[blend] >> 15) & 1) lo = (u32)(i32)(i16)lo;
      if ((ip->ctrl[1] >> 15) & 1) hi = (u32)(i32)(i16)hi;
      ip->base[0] = lo;
      ip->base[1] = hi;
      break;
    }
  }
}

static void div_compute(Core *c, int is_signed) {
  u32 n = c->div_dividend, d = c->div_divisor;
  if (is_signed) {
    i32 sn = (i32)n, sd = (i32)d;
    if (sd == 0) {
      c->div_quot = sn < 0 ? 1u : 0xffffffffu;
      c->div_rem = n;
    } else if (sn == (i32)0x80000000 && sd == -1) {
      c->div_quot = 0x80000000u;
      c->div_rem = 0;
    } else {
      c->div_quot = (u32)(sn / sd);
      c->div_rem = (u32)(sn % sd);
    }
  } else {
    if (d == 0) {
      c->div_quot = 0xffffffffu;
      c->div_rem = n;
    } else {
      c->div_quot = n / d;
      c->div_rem = n % d;
    }
  }
  c->div_csr = 2;  // DIRTY
}

static u32 sio_read(Core *c, u32 a) {
  u32 off = a & 0xfff;
  if (!c) return 0;
  int id = c->id;
  if (off >= 0x100 && off < 0x180) {
    u32 bit = 1u << ((off - 0x100) >> 2);
    if (spinlocks & bit) return 0;
    spinlocks |= bit;
    took();
    return bit;
  }
  if (off >= 0x80 && off < 0x100) return interp_read(&c->interp[(off - 0x80) >> 6], (off - 0x80) >> 6, (off - 0x80) & 0x3f);
  switch (off) {
    case 0x000: return (u32)id;
    case 0x004: return gpio_in();
    case 0x008: return qspi_in();
    case 0x010: return gpio_out;
    case 0x020: return gpio_oe;
    case 0x050: {
      int other = id ^ 1;
      u32 st = 0;
      if (fifo_count[other]) st |= 1;
      if (fifo_count[id] < 8) st |= 2;
      return st | fifo_err[id];
    }
    case 0x058: {
      int other = id ^ 1;
      if (!fifo_count[other]) {
        fifo_err[id] |= 8;
        update_irqs();
        return 0;
      }
      u32 v = fifo[other][fifo_head[other]];
      fifo_head[other] = (fifo_head[other] + 1) & 7;
      fifo_count[other]--;
      took();
      update_irqs();
      return v;
    }
    case 0x05c: return spinlocks;
    case 0x060: case 0x068: return c->div_dividend;
    case 0x064: case 0x06c: return c->div_divisor;
    case 0x070: c->div_csr &= ~2u; return c->div_quot;
    case 0x074: return c->div_rem;
    case 0x078: return c->div_csr | 1;  // READY
  }
  return 0;
}

static void sio_write(Core *c, u32 a, u32 v) {
  u32 off = a & 0xfff;
  if (!c) return;
  int id = c->id;
  if (off >= 0x100 && off < 0x180) {
    spinlocks &= ~(1u << ((off - 0x100) >> 2));
    return;
  }
  if (off >= 0x80 && off < 0x100) {
    interp_write(&c->interp[(off - 0x80) >> 6], (off - 0x80) >> 6, (off - 0x80) & 0x3f, v);
    return;
  }
  // A word an SPI port sent before this still saw the pins as they were.
  if (off < 0x030) spi_upto(access_cycles());
  u32 was_out = gpio_out, was_oe = gpio_oe;
  switch (off) {
    case 0x010: gpio_out = v & 0x3fffffff; break;
    case 0x014: gpio_out |= v & 0x3fffffff; break;
    case 0x018: gpio_out &= ~v; break;
    case 0x01c: gpio_out ^= v & 0x3fffffff; break;
    case 0x020: gpio_oe = v & 0x3fffffff; break;
    case 0x024: gpio_oe |= v & 0x3fffffff; break;
    case 0x028: gpio_oe &= ~v; break;
    case 0x02c: gpio_oe ^= v & 0x3fffffff; break;
    case 0x050: fifo_err[id] &= ~(v & 0xc); update_irqs(); break;
    case 0x054: fifo_push(id, v); break;
    case 0x060: c->div_dividend = v; div_compute(c, 0); break;
    case 0x064: c->div_divisor = v; div_compute(c, 0); break;
    case 0x068: c->div_dividend = v; div_compute(c, 1); break;
    case 0x06c: c->div_divisor = v; div_compute(c, 1); break;
    case 0x070: c->div_quot = v; c->div_csr = 2; break;
    case 0x074: c->div_rem = v; c->div_csr = 2; break;
  }
  if (gpio_out != was_out || gpio_oe != was_oe) pins_refresh();
}

// ---------------------------------------------------------------- exceptions

// With SEVONPEND, anything that comes to pend is an event, for a WFE.
static void sevonpend(Core *c) {
  if (c->scr & 0x10) c->event = 1;
}
static void irqs_pend(Core *c, u32 set) {
  c->nvic_pending |= set;
  if (set) sevonpend(c);
}
// The interrupts whose lines are high pend, unless their handlers are running; and the NMI, if it's to follow one.
static void irqs_in(Core *c) {
  u32 l = core_lines(c), set = l & ~c->active_irq & ~c->nvic_pending;
  if (l & apb[(0x4000 >> 2) + c->id] && !(c->active & 4)) c->pendnmi = 1;
  irqs_pend(c, set);
}

INLINE u32 exc_prio(Core *c, int n) {
  if (n == 2) return (u32)-2;
  if (n == 3) return (u32)-1;
  if (n == 11) return (c->shpr2 >> 24) & 0xc0;
  if (n == 14) return (c->shpr3 >> 16) & 0xc0;
  if (n == 15) return (c->shpr3 >> 24) & 0xc0;
  int irq = n - 16;
  return (c->ipr[irq >> 2] >> ((irq & 3) * 8)) & 0xc0;
}

// The priority it runs at, not counting PRIMASK.
static i32 active_prio(Core *c) {
  i32 best = 256;
  u64 act = c->active;
  while (act) {
    int n = __builtin_ctzll(act);
    act &= act - 1;
    i32 p = (i32)exc_prio(c, n);
    if (p < best) best = p;
  }
  return best;
}
static i32 exec_prio(Core *c) {
  i32 p = active_prio(c);
  return c->primask && p > 0 ? 0 : p;
}

// best pending exception, or 0
static int pending_exc(Core *c, i32 *prio_out) {
  irqs_in(c);
  int best = 0;
  i32 bp = 1 << 30;
  if (c->pendnmi) {
    *prio_out = -2;
    return 2;
  }
  if (c->pendsv) {
    i32 p = (i32)exc_prio(c, 14);
    if (p < bp) { bp = p; best = 14; }
  }
  if (c->pendst) {
    i32 p = (i32)exc_prio(c, 15);
    if (p < bp) { bp = p; best = 15; }
  }
  u32 pend = c->nvic_pending & c->nvic_enable;
  while (pend) {
    int irq = __builtin_ctz(pend);
    pend &= pend - 1;
    i32 p = (i32)exc_prio(c, irq + 16);
    if (p < bp) { bp = p; best = irq + 16; }
  }
  *prio_out = bp;
  return best;
}

INLINE u32 xpsr_of(Core *c) {
  u32 n = c->nz >> 31, z = c->nz == 0;
  return (n << 31) | (z << 30) | (c->cf << 29) | (c->vf << 28) | (c->no_thumb ? 0 : 1u << 24) | c->ipsr;
}

INLINE void set_flags_from_xpsr(Core *c, u32 x) {
  u32 n = (x >> 31) & 1, z = (x >> 30) & 1;
  c->nz = z ? 0 : (n ? 0x80000000u : 1);
  c->cf = (x >> 29) & 1;
  c->vf = (x >> 28) & 1;
}

INLINE int using_psp(Core *c) { return c->ipsr == 0 && (c->control & 2); }
INLINE int unprivileged(Core *c) { return c->ipsr == 0 && (c->control & 1); }

// A fault where none can be taken: in the HardFault handler, or the NMI's. The core stops till it's reset.
static void lockup(Core *c) {
  c->state = HALTED;
  c->halt_reason = 3;
}
static void fault_note(Core *c, u32 pc, u32 why) {
  fault.n++;
  fault.core = (u32)c->id;
  fault.pc = pc;
  fault.why = why;
  fault.addr = why <= FAULT_ALIGN || why >= FAULT_STACK ? bad_addr : pc;
}
static void go(Core *c, u32 to) {
  c->pc = to & ~1u;
  c->no_thumb = !(to & 1);
  c->check |= c->no_thumb;
}

static NOINLINE void exc_enter(Core *c, int n, u32 ret_pc) {
  u32 xpsr = xpsr_of(c);
  int psp = using_psp(c);
  u32 sp = c->r[13];
  u32 realign = (sp & 4) ? 1 : 0;
  sp = (sp - 32) & ~7u;
  wr32(sp + 0, c->r[0]);
  wr32(sp + 4, c->r[1]);
  wr32(sp + 8, c->r[2]);
  wr32(sp + 12, c->r[3]);
  wr32(sp + 16, c->r[12]);
  wr32(sp + 20, c->r[14]);
  wr32(sp + 24, ret_pc);
  wr32(sp + 28, (xpsr & ~(1u << 9)) | (realign << 9));
  if (bus_error) {
    // Nowhere to stack: a HardFault instead, with this one left pending (B1.5.11).
    bus_error = 0;
    fault_note(c, ret_pc, FAULT_STACK);
    if (n == 3 || active_prio(c) < 0) {
      lockup(c);
      return;
    }
    n = 3;
  }
  u32 to = rd32(c->vtor + 4u * (u32)n);
  if (bus_error) {
    bus_error = 0;
    fault_note(c, ret_pc, FAULT_VECTOR);
    if (n != 3) to = rd32(c->vtor + 12);
    if (n < 4 || bus_error) {
      bus_error = 0;
      lockup(c);
      return;
    }
    n = 3;
  }
  u32 exc_ret;
  if (c->ipsr) exc_ret = 0xfffffff1u;
  else exc_ret = psp ? 0xfffffffdu : 0xfffffff9u;
  if (psp) {
    c->psp = sp;
    c->r[13] = c->msp;
  } else {
    c->r[13] = sp;
  }
  c->control &= 1;  // the main stack's in use
  c->ipsr = (u32)n;
  c->active |= 1ull << n;
  if (n >= 16) {
    c->active_irq |= 1u << (n - 16);
    c->nvic_pending &= ~(1u << (n - 16));
  } else if (n == 14) {
    c->pendsv = 0;
  } else if (n == 15) {
    c->pendst = 0;
  } else if (n == 2) {
    c->pendnmi = 0;
  }
  c->r[14] = exc_ret;
  c->cycles += EXCEPTION_CYCLES;
  go(c, to);
  c->event = 1;
  c->check = 1;
}
static void hard_fault(Core *c, u32 ret_pc, u32 why);

static void exc_return(Core *c, u32 exc) {
  int n = (int)c->ipsr;
  c->active &= ~(1ull << n);
  if (n >= 16) c->active_irq &= ~(1u << (n - 16));
  c->msp = c->r[13];  // in handler mode the current stack is MSP
  u32 sp;
  if ((exc & 0xf) == 0xd) {
    sp = c->psp;
    c->control |= 2;
  } else {
    sp = c->msp;
    if ((exc & 0xf) == 0x9) c->control &= ~2u;
  }
  c->r[0] = rd32(sp + 0);
  c->r[1] = rd32(sp + 4);
  c->r[2] = rd32(sp + 8);
  c->r[3] = rd32(sp + 12);
  c->r[12] = rd32(sp + 16);
  c->r[14] = rd32(sp + 20);
  u32 pc = rd32(sp + 24);
  u32 xpsr = rd32(sp + 28);
  if (bus_error) {
    // Nothing where the frame should be: a HardFault, if it's the process stack's (B1.5.8).
    bus_error = 0;
    c->ipsr = 0;
    if ((exc & 0xf) == 0xd) hard_fault(c, c->pc, FAULT_STACK);
    else fault_note(c, c->pc, FAULT_STACK), lockup(c);
    return;
  }
  sp += 32;
  if (xpsr & (1u << 9)) sp += 4;
  set_flags_from_xpsr(c, xpsr);
  if ((exc & 0xf) == 0x1) c->ipsr = xpsr & 0x3f;
  else c->ipsr = 0;
  if ((exc & 0xf) == 0xd) {
    c->psp = sp;
    c->r[13] = sp;
  } else {
    c->msp = sp;
    c->r[13] = sp;
  }
  go(c, (pc & ~1u) | ((xpsr >> 24) & 1));
  c->check = 1;
  c->event = 1;
  // SLEEPONEXIT: back to waiting, once nothing is being handled any more.
  if (!c->ipsr && (c->scr & 2)) c->state = SLEEP_WFI;
}

static NOINLINE void wake_check(Core *c);
static NOINLINE void hard_fault(Core *c, u32 ret_pc, u32 why) {
  fault_note(c, ret_pc, why);
  if (active_prio(c) < 0) lockup(c);
  else exc_enter(c, 3, ret_pc);
}

// Before an instruction, when there may be something to look at: exceptions that are due are taken.
static NOINLINE void check_exceptions(Core *c) {
  while (c->check) {
    c->check = 0;
    if (c->state != RUN) wake_check(c);
    if (c->state != RUN) return;
    i32 p;
    int n = pending_exc(c, &p);
    if (n && p < exec_prio(c)) exc_enter(c, n, c->pc);
    else if (c->no_thumb) hard_fault(c, c->pc, FAULT_ARM);
    if (c->state != RUN) return;
  }
}

// ---------------------------------------------------------------- PPB (NVIC, SCB, SysTick)

static void systick_upto(Core *c, u64 t);
static void systick_changed(Core *c);

static u32 ppb_read(Core *c, u32 a) {
  if (!c) return 0;
  u32 off = a & 0xffff;
  switch (off) {
    case 0xe010: {
      systick_upto(c, access_cycles());
      u32 v = c->syst_csr;
      c->syst_csr &= ~(1u << 16);
      return v;
    }
    case 0xe014: return c->syst_rvr;
    case 0xe018: systick_upto(c, access_cycles()); return c->syst_cvr;
    case 0xe01c: return 0;  // there's a reference clock, and TENMS isn't known
    case 0xe100: return c->nvic_enable;
    case 0xe180: return c->nvic_enable;
    case 0xe200: irqs_in(c); return c->nvic_pending;
    case 0xe280: return c->nvic_pending;
    case 0xed00: return 0x410cc601u;
    case 0xed04: {
      i32 p;
      int n = pending_exc(c, &p);
      return c->ipsr | ((u32)n << 12) | (c->nvic_pending ? 1u << 22 : 0) | (c->pendst ? 1u << 26 : 0) |
             (c->pendsv ? 1u << 28 : 0) | (c->pendnmi ? 1u << 31 : 0);
    }
    case 0xed08: return c->vtor;
    case 0xed0c: return 0xfa050000u;
    case 0xed10: return c->scr;
    case 0xed14: return 0x208;  // STKALIGN, UNALIGN_TRP
    case 0xed1c: return c->shpr2;
    case 0xed20: return c->shpr3;
    case 0xed90: return 0x800;
  }
  if (off >= 0xe400 && off < 0xe420) return c->ipr[(off - 0xe400) >> 2];
  return 0;
}

static void ppb_write(Core *c, u32 a, u32 v) {
  if (!c) return;
  u32 off = a & 0xffff;
  if (off >= 0xe010 && off < 0xe01c) systick_upto(c, access_cycles());
  switch (off) {
    case 0xe010: c->syst_csr = (c->syst_csr & (1u << 16)) | (v & 7); break;
    case 0xe014: c->syst_rvr = v & 0xffffff; break;
    case 0xe018: c->syst_cvr = 0; c->syst_csr &= ~(1u << 16); break;
    case 0xe100: c->nvic_enable |= v; break;
    case 0xe180: c->nvic_enable &= ~v; break;
    case 0xe200: irqs_pend(c, v & ~c->nvic_pending); break;
    case 0xe280: c->nvic_pending &= ~v; break;
    case 0xed04:
      if (v & (1u << 31)) c->pendnmi = 1;
      if (v & (5u << 26)) sevonpend(c);
      if (v & (1u << 28)) c->pendsv = 1;
      if (v & (1u << 27)) c->pendsv = 0;
      if (v & (1u << 26)) c->pendst = 1;
      if (v & (1u << 25)) c->pendst = 0;
      break;
    case 0xed08: c->vtor = v & 0xffffff00u; break;
    case 0xed0c:
      if ((v >> 16) == 0x05fa && (v & 4)) {
        reset_request(RESET_SYSTEM);  // SYSRESETREQ
      }
      break;
    case 0xed10: c->scr = v & 0x16; break;
    // Only the top two bits of each priority exist (PRI_11; PRI_15, PRI_14; IP_n).
    case 0xed1c: c->shpr2 = v & 0xc0000000u; break;
    case 0xed20: c->shpr3 = v & 0xc0c00000u; break;
  }
  if (off >= 0xe010 && off < 0xe01c) systick_changed(c);
  if (off >= 0xe400 && off < 0xe420) c->ipr[(off - 0xe400) >> 2] = v & 0xc0c0c0c0u;
  c->check = 1;
}

// ---------------------------------------------------------------- decoder

static NOINLINE void decode(u32 pc, Dec *d) {
  Core *saved = cur;
  cur = 0;
  u32 h = rd16(pc);
  cur = saved;
  bus_error = 0;
  if (pc - 0x20000000u < SRAM_SIZE) code_page[(pc - 0x20000000u) >> CODE_SHIFT] = 1;
  d->a = d->b = d->c = 0;
  d->imm = 0;
  u32 top5 = h >> 11;
  switch (top5) {
    case 0x00:
      d->a = h & 7; d->b = (h >> 3) & 7; d->imm = (h >> 6) & 31;
      d->op = d->imm ? OP_LSL_I : OP_MOVS_R;
      return;
    case 0x01: d->op = OP_LSR_I; d->a = h & 7; d->b = (h >> 3) & 7; d->imm = (h >> 6) & 31; return;
    case 0x02: d->op = OP_ASR_I; d->a = h & 7; d->b = (h >> 3) & 7; d->imm = (h >> 6) & 31; return;
    case 0x03: {
      u32 o = (h >> 9) & 3;
      d->a = h & 7; d->b = (h >> 3) & 7; d->c = (h >> 6) & 7; d->imm = (h >> 6) & 7;
      d->op = o == 0 ? OP_ADD_R : o == 1 ? OP_SUB_R : o == 2 ? OP_ADD_I3 : OP_SUB_I3;
      return;
    }
    case 0x04: d->op = OP_MOV_I; d->a = (h >> 8) & 7; d->imm = h & 0xff; return;
    case 0x05: d->op = OP_CMP_I; d->a = (h >> 8) & 7; d->imm = h & 0xff; return;
    case 0x06: d->op = OP_ADD_I8; d->a = (h >> 8) & 7; d->imm = h & 0xff; return;
    case 0x07: d->op = OP_SUB_I8; d->a = (h >> 8) & 7; d->imm = h & 0xff; return;
    case 0x08:
      if (!(h & 0x0400)) {
        static const u8 alu[16] = {OP_AND, OP_EOR, OP_LSL_R, OP_LSR_R, OP_ASR_R, OP_ADC, OP_SBC, OP_ROR,
                                   OP_TST, OP_RSB, OP_CMP_R, OP_CMN, OP_ORR, OP_MUL, OP_BIC, OP_MVN};
        d->op = alu[(h >> 6) & 15];
        d->a = h & 7;
        d->b = (h >> 3) & 7;
        return;
      } else {
        u32 o = (h >> 8) & 3;
        u32 rd = (h & 7) | ((h >> 4) & 8), rm = (h >> 3) & 15;
        d->a = (u8)rd;
        d->b = (u8)rm;
        if (o == 0) d->op = OP_ADD_HI;
        else if (o == 1) d->op = OP_CMP_HI;
        else if (o == 2) d->op = OP_MOV_HI;
        else d->op = (h & 0x80) ? OP_BLX : OP_BX;
        return;
      }
    case 0x09: d->op = OP_LDR_LIT; d->a = (h >> 8) & 7; d->imm = ((pc + 4) & ~3u) + (h & 0xff) * 4; return;
    case 0x0a:
    case 0x0b: {
      static const u8 ls[8] = {OP_STR_R, OP_STRH_R, OP_STRB_R, OP_LDRSB_R, OP_LDR_R, OP_LDRH_R, OP_LDRB_R, OP_LDRSH_R};
      d->op = ls[(h >> 9) & 7];
      d->a = h & 7; d->b = (h >> 3) & 7; d->c = (h >> 6) & 7;
      return;
    }
    case 0x0c: d->op = OP_STR_I; d->a = h & 7; d->b = (h >> 3) & 7; d->imm = ((h >> 6) & 31) * 4; return;
    case 0x0d: d->op = OP_LDR_I; d->a = h & 7; d->b = (h >> 3) & 7; d->imm = ((h >> 6) & 31) * 4; return;
    case 0x0e: d->op = OP_STRB_I; d->a = h & 7; d->b = (h >> 3) & 7; d->imm = (h >> 6) & 31; return;
    case 0x0f: d->op = OP_LDRB_I; d->a = h & 7; d->b = (h >> 3) & 7; d->imm = (h >> 6) & 31; return;
    case 0x10: d->op = OP_STRH_I; d->a = h & 7; d->b = (h >> 3) & 7; d->imm = ((h >> 6) & 31) * 2; return;
    case 0x11: d->op = OP_LDRH_I; d->a = h & 7; d->b = (h >> 3) & 7; d->imm = ((h >> 6) & 31) * 2; return;
    case 0x12: d->op = OP_STR_SP; d->a = (h >> 8) & 7; d->imm = (h & 0xff) * 4; return;
    case 0x13: d->op = OP_LDR_SP; d->a = (h >> 8) & 7; d->imm = (h & 0xff) * 4; return;
    case 0x14: d->op = OP_ADR; d->a = (h >> 8) & 7; d->imm = ((pc + 4) & ~3u) + (h & 0xff) * 4; return;
    case 0x15: d->op = OP_ADD_SPI; d->a = (h >> 8) & 7; d->imm = (h & 0xff) * 4; return;
    case 0x16:
    case 0x17:
      if ((h & 0xff00) == 0xb000) { d->op = (h & 0x80) ? OP_SUBSP : OP_ADDSP; d->imm = (h & 0x7f) * 4; return; }
      if ((h & 0xff00) == 0xb200) {
        static const u8 ex[4] = {OP_SXTH, OP_SXTB, OP_UXTH, OP_UXTB};
        d->op = ex[(h >> 6) & 3]; d->a = h & 7; d->b = (h >> 3) & 7; return;
      }
      if ((h & 0xfe00) == 0xb400) {
        d->op = OP_PUSH; d->imm = (h & 0xff) | ((h & 0x100) ? 1u << 14 : 0);
        d->c = (u8)__builtin_popcount(d->imm);
        return;
      }
      if ((h & 0xfe00) == 0xbc00) {
        d->op = OP_POP; d->imm = (h & 0xff) | ((h & 0x100) ? 1u << 15 : 0);
        d->c = (u8)(__builtin_popcount(d->imm) + ((h & 0x100) ? 2 : 0));
        return;
      }
      if ((h & 0xffef) == 0xb662) { d->op = (h & 0x10) ? OP_CPSID : OP_CPSIE; return; }
      if ((h & 0xffc0) == 0xba00) { d->op = OP_REV; d->a = h & 7; d->b = (h >> 3) & 7; return; }
      if ((h & 0xffc0) == 0xba40) { d->op = OP_REV16; d->a = h & 7; d->b = (h >> 3) & 7; return; }
      if ((h & 0xffc0) == 0xbac0) { d->op = OP_REVSH; d->a = h & 7; d->b = (h >> 3) & 7; return; }
      if ((h & 0xff00) == 0xbe00) { d->op = OP_BKPT; d->imm = h & 0xff; return; }
      if ((h & 0xff0f) == 0xbf00) {
        u32 hint = (h >> 4) & 15;
        d->op = hint == 2 ? OP_WFE : hint == 3 ? OP_WFI : hint == 4 ? OP_SEV : OP_NOP;
        return;
      }
      d->op = OP_UDF; d->imm = 0x1000 | h; return;
    case 0x18: d->op = OP_STM; d->a = (h >> 8) & 7; d->imm = h & 0xff; d->c = (u8)__builtin_popcount(d->imm); return;
    case 0x19: d->op = OP_LDM; d->a = (h >> 8) & 7; d->imm = h & 0xff; d->c = (u8)__builtin_popcount(d->imm); return;
    case 0x1a:
    case 0x1b: {
      u32 cond = (h >> 8) & 15;
      if (cond == 14) { d->op = OP_UDF; d->imm = h & 0xff; return; }
      if (cond == 15) { d->op = OP_SVC; d->imm = h & 0xff; return; }
      d->op = OP_BCOND; d->a = (u8)cond; d->imm = pc + 4 + (u32)((i32)(i8)(h & 0xff) * 2); return;
    }
    case 0x1c: {
      i32 off = (i32)((h & 0x7ff) << 21) >> 20;
      d->op = OP_B; d->imm = pc + 4 + (u32)off; return;
    }
    case 0x1e: {
      Core *s2 = cur;
      cur = 0;
      u32 h2 = rd16(pc + 2);
      cur = s2;
      if (bus_error) h2 = bus_error = 0;  // it ends where the memory does
      if ((h2 & 0xd000) == 0xd000) {
        u32 s = (h >> 10) & 1, j1 = (h2 >> 13) & 1, j2 = (h2 >> 11) & 1;
        u32 i1 = !(j1 ^ s), i2 = !(j2 ^ s);
        u32 imm = (s << 24) | (i1 << 23) | (i2 << 22) | ((h & 0x3ff) << 12) | ((h2 & 0x7ff) << 1);
        i32 off = (i32)(imm << 7) >> 7;
        d->op = OP_BL; d->imm = pc + 4 + (u32)off; return;
      }
      if ((h & 0xfff0) == 0xf380 && (h2 & 0xff00) == 0x8800) { d->op = OP_MSR; d->a = h & 15; d->b = h2 & 0xff; return; }
      if ((h & 0xffff) == 0xf3ef && (h2 & 0xf000) == 0x8000) { d->op = OP_MRS; d->a = (h2 >> 8) & 15; d->b = h2 & 0xff; return; }
      if ((h & 0xfff0) == 0xf3b0 && (h2 & 0xff00) == 0x8f00) { d->op = OP_BARRIER; return; }
      d->op = OP_UDF; d->imm = 0x2000; return;
    }
    default:
      d->op = OP_UDF; d->imm = 0x3000 | h; return;
  }
}

// ---------------------------------------------------------------- execution

INLINE int cond_pass(Core *c, u32 cond) {
  u32 n = c->nz >> 31, z = c->nz == 0, cf = c->cf, v = c->vf;
  switch (cond) {
    case 0: return z;
    case 1: return !z;
    case 2: return cf;
    case 3: return !cf;
    case 4: return n;
    case 5: return !n;
    case 6: return v;
    case 7: return !v;
    case 8: return cf && !z;
    case 9: return !cf || z;
    case 10: return n == v;
    case 11: return n != v;
    case 12: return !z && n == v;
    default: return z || n != v;
  }
}

INLINE u32 add_flags(Core *c, u32 a, u32 b, u32 carry) {
  u64 r = (u64)a + b + carry;
  u32 res = (u32)r;
  c->cf = (u32)(r >> 32);
  c->vf = ((~(a ^ b)) & (a ^ res)) >> 31;
  c->nz = res;
  return res;
}

static NOINLINE void branch_interwork(Core *c, u32 target) {
  if (target >> 28 == 15 && c->ipsr) exc_return(c, target);
  else go(c, target);
}

static Dec dnow;  // for code whose decoding isn't kept: run from the banks one after the other (0x21000000)
static Dec *dec_ptr(u32 pc) {
  u32 off = pc - 0x10000000u;
  if (off < 0x04000000u) return &dflash[(off & (FLASH_SIZE - 1)) >> 1];
  off = pc - 0x20000000u;
  if (off < SRAM_SIZE) return &dsram[off >> 1];
  if (pc < ROM_SIZE) return &drom[pc >> 1];
  if (pc - 0x21000000u < 0x40000) {
    dnow.op = OP_NONE;
    return &dnow;
  }
  if (pc >> 24 == 0x15 && !xip_ram_off()) return &dxip[(pc & (XIPRAM_SIZE - 1)) >> 1];
  return 0;
}

static NOINLINE void wake_check(Core *c) {
  if (c->state != SLEEP_WFI && c->state != SLEEP_WFE) return;
  i32 p;
  int n = pending_exc(c, &p);
  // WFE wakes for an event, or what interrupts it; WFI for what would if PRIMASK weren't set.
  if (c->state == SLEEP_WFE && c->event) c->event = 0;
  else if (!n || p >= (c->state == SLEEP_WFI ? active_prio(c) : exec_prio(c))) return;
  c->state = RUN;
  c->check = 1;
}

// block entry counting: a pc entered often enough is queued for the JIT. It is queued once, at its 64th entry,
// and again only after the count has gone round (65536 entries on), so pcs the JIT turns down, or that are
// waiting for the host to compile them, don't fill the queue and keep others out of it.
#define JIT_HOT 64
#define JIT_REQ_MAX 4096
static u16 heat[65536];
static u32 jit_req[JIT_REQ_MAX], jit_req_n, jit_enabled;
#define HEAT(t) do { if (jit_enabled) { u32 h_ = ((t) >> 1) & 0xffff; if (++heat[h_] == JIT_HOT) { Dec *dd_ = dec_ptr(t); if (dd_ && dd_->op != OP_JIT && jit_req_n < JIT_REQ_MAX) jit_req[jit_req_n++] = (t); } } } while (0)
typedef void (*jitfn)(Core *);

#define SYNC_OUT (c->nz = NZ, c->cf = CF, c->vf = VF, c->pc = PC, c->cycles = CYC)
#define SYNC_IN (NZ = c->nz, CF = c->cf, VF = c->vf, PC = c->pc, CYC = c->cycles, LIM = c->limit)
#define ADDF(x, y, cy) add_flags_l(&NZ, &CF, &VF, x, y, cy)
// memory access from the interpreter: inline RAM/flash, otherwise publish the
// cycle count and pc for the peripheral models and re-read the slice limit
#define SLOWCALL(e) (c->cycles = CYC, c->pc = PC, e)
// A read from the peripherals also says how the core stands, for idle_seen, which may move it on: see there.
#define SLOWREAD(e) ({ c->cycles = CYC, c->pc = PC, c->nz = NZ, c->cf = CF, c->vf = VF; u32 w_ = e; idle_look(c, a_, w_); LIM = c->limit; CYC += c->skip; c->skip = 0; w_; })
// An access that goes nowhere, or isn't aligned, faults: the instruction does nothing to the registers (data_fault).
#define FAULTS if (bus_error) goto data_fault
#define SINGLE_CYCLE(a) ((a) >> 28 == 0xd)
#define RD32(x) ({ u32 a_ = (x), v_; if (WITHIN(a_ - 0x20000000u, 2, SRAM_SIZE)) v_ = ld32(sram + (a_ - 0x20000000u)); else if (WITHIN(a_ - 0x10000000u, 2, FLASH_SIZE)) v_ = ld32(flash + (a_ - 0x10000000u)); else { CYC -= SINGLE_CYCLE(a_); v_ = SLOWREAD(slow_read32(a_)); FAULTS; } v_; })
#define RD16(x) ({ u32 a_ = (x), v_; if (WITHIN(a_ - 0x20000000u, 1, SRAM_SIZE)) v_ = ld16(sram + (a_ - 0x20000000u)); else if (WITHIN(a_ - 0x10000000u, 1, FLASH_SIZE)) v_ = ld16(flash + (a_ - 0x10000000u)); else { CYC -= SINGLE_CYCLE(a_); v_ = SLOWREAD(slow_read16(a_)); FAULTS; } v_; })
#define RD8(x) ({ u32 a_ = (x), v_; if (a_ - 0x20000000u < SRAM_SIZE) v_ = sram[a_ - 0x20000000u]; else if (a_ - 0x10000000u < FLASH_SIZE) v_ = flash[a_ - 0x10000000u]; else { CYC -= SINGLE_CYCLE(a_); v_ = SLOWREAD(slow_read8(a_)); FAULTS; } v_; })
#define WR32(x, v) do { u32 a_ = (x), o_ = a_ - 0x20000000u; c->stores++; if (WITHIN(o_, 2, SRAM_SIZE)) { st32(sram + o_, (v)); inval_sram(o_); } else { CYC -= SINGLE_CYCLE(a_); SLOWCALL(0); slow_write32(a_, (v)); LIM = c->limit; FAULTS; } } while (0)
#define WR16(x, v) do { u32 a_ = (x), o_ = a_ - 0x20000000u; c->stores++; if (WITHIN(o_, 1, SRAM_SIZE)) { st16(sram + o_, (u16)(v)); inval_sram(o_); } else { CYC -= SINGLE_CYCLE(a_); SLOWCALL(0); slow_write16(a_, (v)); LIM = c->limit; FAULTS; } } while (0)
#define WR8(x, v) do { u32 a_ = (x), o_ = a_ - 0x20000000u; c->stores++; if (o_ < SRAM_SIZE) { sram[o_] = (u8)(v); inval_sram(o_ & ~1u); } else { CYC -= SINGLE_CYCLE(a_); SLOWCALL(0); slow_write8(a_, (v)); LIM = c->limit; FAULTS; } } while (0)

INLINE int cond_pass_l(u32 nz, u32 cf, u32 v, u32 cond) {
  u32 n = nz >> 31, z = nz == 0;
  switch (cond) {
    case 0: return z;
    case 1: return !z;
    case 2: return cf;
    case 3: return !cf;
    case 4: return n;
    case 5: return !n;
    case 6: return v;
    case 7: return !v;
    case 8: return cf && !z;
    case 9: return !cf || z;
    case 10: return n == v;
    case 11: return n != v;
    case 12: return !z && n == v;
    default: return z || n != v;
  }
}

INLINE u32 add_flags_l(u32 *nz, u32 *cf, u32 *vf, u32 a, u32 b, u32 carry) {
  u64 r = (u64)a + b + carry;
  u32 res = (u32)r;
  *cf = (u32)(r >> 32);
  *vf = ((~(a ^ b)) & (a ^ res)) >> 31;
  *nz = res;
  return res;
}

// How much longer instructions take than they should, in 256ths of their own time: 0 is the chip as it is. The
// rest of the chip keeps its time, so on a host that can't keep up, a program still runs by the real clock and
// only gets less done, as it would on a slower processor. Loops that only wait aren't slowed.
static u32 slowed;

// Where each compiled block of flash code went next, by its function: `next` is the likeliest (a running majority,
// `sure` how far ahead), `other` the last that wasn't it, `at` the branch a trace left by (0 its end). A block that
// has run TRACE_AT times is asked for again (trace_req), to be made into a trace: it and the blocks it most likely
// goes on into, compiled as one function. Its own function is kept, for when the flash under any trace (trace_page)
// changes, which undoes them all.
#define TRACE_AT 1024
#define HOPS 16384
#define TRACES 4096
static struct { u32 next, other, at; u16 n, sure; } hop[HOPS];
static u32 left_at;  // the branch the code that ran last left a trace by; 1 if it was left for the interpreter
static struct { u32 pc, fn; } trace[TRACES];
static u32 trace_n, trace_req[TRACES], trace_req_n, trace_undone;
static u8 trace_page[FLASH_SIZE >> 12];
static NOINLINE void hop_seen(u32 fn, u32 from, u32 next) {
  u32 at = left_at;
  if (at == 1) return;
  if (hop[fn].next == next && hop[fn].at == at) hop[fn].sure++;
  else if (!hop[fn].sure) hop[fn].other = hop[fn].next, hop[fn].next = next, hop[fn].at = at, hop[fn].sure = 1;
  else hop[fn].other = next, hop[fn].sure--;
  if (++hop[fn].n == TRACE_AT && from >> 24 == 0x10 && trace_req_n < TRACES) trace_req[trace_req_n++] = from;
}

// From one compiled block straight into the next, while nothing needs looking at between them. (On its own, as a
// host's compiler does better by a small function than by a loop in run_core.)
static NOINLINE void run_blocks(Core *c, Dec *d) {
  for (;;) {
    u32 fn = d->imm, from = c->pc;
    if (fn < HOPS && hop[fn].n < TRACE_AT) {
      left_at = 0;
      ((jitfn)(uintptr_t)fn)(c);
      hop_seen(fn, from, c->pc);
    } else ((jitfn)(uintptr_t)fn)(c);
    if (c->state != RUN || c->check || c->cycles >= c->limit) break;
    d = dec_ptr(c->pc);
    if (!d || d->op != OP_JIT || d->a != c->pc >> 24) break;
  }
}

static void run_core(Core *c, u64 limit) {
  cur = c;
  c->limit = limit;
  if (c->state != RUN) wake_check(c);
  if (c->state != RUN) {
    if (c->cycles < limit) c->cycles = limit;
    cur = 0;
    return;
  }
  c->check = 1;
  u32 *r = c->r;
  u64 start = c->cycles, idled = c->idled;
  u32 NZ, CF, VF, PC;
  u64 CYC, LIM;
  SYNC_IN;
  while (CYC < LIM) {
    if (c->check) {
      SYNC_OUT; check_exceptions(c); SYNC_IN;
      if (c->state != RUN) break;
    }
    u32 pc = PC;
    Dec *d = dec_ptr(pc);
    if (!d) {
      SYNC_OUT; hard_fault(c, pc, FAULT_FETCH); SYNC_IN;
      if (c->state != RUN) break;
      CYC++;
      continue;
    }
    if (d->op == OP_NONE) decode(pc, d);
#ifdef RP_DEBUG
    if (pc == watch_pc) {
      u32 wp = watch_n++ & 63;
      for (int i = 0; i < 8; i++) watch_r[wp][i] = r[i];
    }
    if (trace_on && c->id == 0) {
      u32 tp = trace_pos++ & 63;
      trace_pc[tp] = pc;
      trace_r[tp][0] = r[0]; trace_r[tp][1] = r[1]; trace_r[tp][2] = r[2]; trace_r[tp][3] = r[3];
    }
#endif
    u32 a = d->a, b = d->b;
    u32 npc = pc + 2;
    CYC += op_cycles[d->op];
    switch (d->op) {
      case OP_MOVS_R: { u32 v = r[b]; r[a] = v; NZ = v; break; }
      case OP_LSL_I: { u32 v = r[b]; u32 s = d->imm; CF = (v >> (32 - s)) & 1; v <<= s; r[a] = v; NZ = v; break; }
      case OP_LSR_I: {
        u32 v = r[b], s = d->imm;
        if (!s) { CF = v >> 31; v = 0; } else { CF = (v >> (s - 1)) & 1; v >>= s; }
        r[a] = v; NZ = v; break;
      }
      case OP_ASR_I: {
        u32 v = r[b], s = d->imm;
        if (!s) { CF = v >> 31; v = (u32)((i32)v >> 31); } else { CF = (v >> (s - 1)) & 1; v = (u32)((i32)v >> s); }
        r[a] = v; NZ = v; break;
      }
      case OP_ADD_R: r[a] = ADDF(r[b], r[d->c], 0); break;
      case OP_SUB_R: r[a] = ADDF(r[b], ~r[d->c], 1); break;
      case OP_ADD_I3: r[a] = ADDF(r[b], d->imm, 0); break;
      case OP_SUB_I3: r[a] = ADDF(r[b], ~d->imm, 1); break;
      case OP_MOV_I: r[a] = d->imm; NZ = d->imm; break;
      case OP_CMP_I: ADDF(r[a], ~d->imm, 1); break;
      case OP_ADD_I8: r[a] = ADDF(r[a], d->imm, 0); break;
      case OP_SUB_I8: r[a] = ADDF(r[a], ~d->imm, 1); break;
      case OP_AND: { u32 v = r[a] & r[b]; r[a] = v; NZ = v; break; }
      case OP_EOR: { u32 v = r[a] ^ r[b]; r[a] = v; NZ = v; break; }
      case OP_LSL_R: {
        u32 s = r[b] & 0xff, v = r[a];
        if (s) {
          if (s < 32) { CF = (v >> (32 - s)) & 1; v <<= s; }
          else { CF = s == 32 ? v & 1 : 0; v = 0; }
        }
        r[a] = v; NZ = v; break;
      }
      case OP_LSR_R: {
        u32 s = r[b] & 0xff, v = r[a];
        if (s) {
          if (s < 32) { CF = (v >> (s - 1)) & 1; v >>= s; }
          else { CF = s == 32 ? v >> 31 : 0; v = 0; }
        }
        r[a] = v; NZ = v; break;
      }
      case OP_ASR_R: {
        u32 s = r[b] & 0xff, v = r[a];
        if (s) {
          if (s < 32) { CF = (v >> (s - 1)) & 1; v = (u32)((i32)v >> s); }
          else { CF = v >> 31; v = (u32)((i32)v >> 31); }
        }
        r[a] = v; NZ = v; break;
      }
      case OP_ADC: r[a] = ADDF(r[a], r[b], CF); break;
      case OP_SBC: r[a] = ADDF(r[a], ~r[b], CF); break;
      case OP_ROR: {
        u32 s = r[b] & 0xff, v = r[a];
        if (s) {
          s &= 31;
          if (s) v = (v >> s) | (v << (32 - s));
          CF = v >> 31;
        }
        r[a] = v; NZ = v; break;
      }
      case OP_TST: NZ = r[a] & r[b]; break;
      case OP_RSB: r[a] = ADDF(0, ~r[b], 1); break;
      case OP_CMP_R: ADDF(r[a], ~r[b], 1); break;
      case OP_CMN: ADDF(r[a], r[b], 0); break;
      case OP_ORR: { u32 v = r[a] | r[b]; r[a] = v; NZ = v; break; }
      case OP_MUL: { u32 v = r[a] * r[b]; r[a] = v; NZ = v; break; }
      case OP_BIC: { u32 v = r[a] & ~r[b]; r[a] = v; NZ = v; break; }
      case OP_MVN: { u32 v = ~r[b]; r[a] = v; NZ = v; break; }
      case OP_ADD_HI: {
        u32 x = a == 15 ? pc + 4 : r[a];
        u32 y = b == 15 ? pc + 4 : r[b];
        u32 v = x + y;
        if (a == 15) { npc = v & ~1u; CYC++; HEAT(npc); }
        else if (a == 13) r[13] = v & ~3u;
        else r[a] = v;
        break;
      }
      case OP_CMP_HI: {
        u32 x = a == 15 ? pc + 4 : r[a];
        u32 y = b == 15 ? pc + 4 : r[b];
        ADDF(x, ~y, 1);
        break;
      }
      case OP_MOV_HI: {
        u32 v = b == 15 ? pc + 4 : r[b];
        if (a == 15) { npc = v & ~1u; CYC++; HEAT(npc); }
        else if (a == 13) r[13] = v & ~3u;
        else r[a] = v;
        break;
      }
      case OP_BX: {
        u32 t = b == 15 ? pc + 4 : r[b];
        PC = npc;
        SYNC_OUT; branch_interwork(c, t); SYNC_IN;
        HEAT(PC); continue;
      }
      case OP_BLX: {
        u32 t = r[b];
        r[14] = (pc + 2) | 1;
        PC = t & ~1u;
        if (!(t & 1)) c->no_thumb = c->check = 1;
        HEAT(PC); continue;
      }
      case OP_LDR_LIT: r[a] = RD32(d->imm); break;
      case OP_STR_R: WR32(r[b] + r[d->c], r[a]); break;
      case OP_STRH_R: WR16(r[b] + r[d->c], r[a]); break;
      case OP_STRB_R: WR8(r[b] + r[d->c], r[a]); break;
      case OP_LDRSB_R: r[a] = (u32)(i32)(i8)RD8(r[b] + r[d->c]); break;
      case OP_LDR_R: r[a] = RD32(r[b] + r[d->c]); break;
      case OP_LDRH_R: r[a] = RD16(r[b] + r[d->c]); break;
      case OP_LDRB_R: r[a] = RD8(r[b] + r[d->c]); break;
      case OP_LDRSH_R: r[a] = (u32)(i32)(i16)RD16(r[b] + r[d->c]); break;
      case OP_STR_I: WR32(r[b] + d->imm, r[a]); break;
      case OP_LDR_I: r[a] = RD32(r[b] + d->imm); break;
      case OP_STRB_I: WR8(r[b] + d->imm, r[a]); break;
      case OP_LDRB_I: r[a] = RD8(r[b] + d->imm); break;
      case OP_STRH_I: WR16(r[b] + d->imm, r[a]); break;
      case OP_LDRH_I: r[a] = RD16(r[b] + d->imm); break;
      case OP_STR_SP: WR32(r[13] + d->imm, r[a]); break;
      case OP_LDR_SP: r[a] = RD32(r[13] + d->imm); break;
      case OP_ADR: r[a] = d->imm; break;
      case OP_ADD_SPI: r[a] = r[13] + d->imm; break;
      case OP_ADDSP: r[13] += d->imm; break;
      case OP_SUBSP: r[13] -= d->imm; break;
      case OP_SXTH: r[a] = (u32)(i32)(i16)r[b]; break;
      case OP_SXTB: r[a] = (u32)(i32)(i8)r[b]; break;
      case OP_UXTH: r[a] = r[b] & 0xffff; break;
      case OP_UXTB: r[a] = r[b] & 0xff; break;
      case OP_PUSH: {
        CYC += d->c;
        u32 list = d->imm;
        u32 n = (u32)__builtin_popcount(list);
        u32 addr = r[13] - 4 * n;
        for (int i = 0; i < 8; i++)
          if ((list >> i) & 1) { WR32(addr, r[i]); addr += 4; }
        if (list & (1u << 14)) WR32(addr, r[14]);
        r[13] -= 4 * n;
        break;
      }
      case OP_POP: {
        CYC += d->c;
        u32 list = d->imm;
        u32 addr = r[13], in[9], n = 0;
        for (u32 l = list; l; l &= l - 1) { in[n++] = RD32(addr); addr += 4; }
        n = 0;
        for (int i = 0; i < 8; i++)
          if ((list >> i) & 1) r[i] = in[n++];
        if (list & (1u << 15)) {
          u32 t = in[n];
          r[13] = addr;
          PC = npc;
          SYNC_OUT; branch_interwork(c, t); SYNC_IN;
          HEAT(PC); continue;
        }
        r[13] = addr;
        break;
      }
      case OP_CPSIE: if (!unprivileged(c)) c->primask = 0, c->check = 1; break;
      case OP_CPSID: if (!unprivileged(c)) c->primask = 1; break;
      case OP_REV: r[a] = __builtin_bswap32(r[b]); break;
      case OP_REV16: { u32 v = r[b]; r[a] = ((v & 0x00ff00ffu) << 8) | ((v >> 8) & 0x00ff00ffu); break; }
      case OP_REVSH: { u32 v = r[b]; r[a] = (u32)(i32)(i16)(((v & 0xff) << 8) | ((v >> 8) & 0xff)); break; }
      case OP_BKPT:
        c->state = HALTED;
        c->halt_reason = 0x200 | d->imm;
        PC = pc;
        goto out;
      case OP_NOP: break;
      // (These change the event each core waits for, so they count as stores: see idle_seen.)
      case OP_SEV: c->stores++; cores[0].event = 1; cores[1].event = 1; SYNC_OUT; cross_wake(); SYNC_IN; break;
      case OP_WFE:
        PC = npc;
        c->stores++;
        if (c->event) { c->event = 0; continue; }
        c->state = SLEEP_WFE;
        SYNC_OUT; wake_check(c); SYNC_IN;
        if (c->state != RUN) goto out;
        continue;
      case OP_WFI:
        PC = npc;
        c->stores++;
        c->state = SLEEP_WFI;
        SYNC_OUT; wake_check(c); SYNC_IN;
        if (c->state != RUN) goto out;
        continue;
      case OP_STM: {
        u32 list = d->imm, addr = r[a];
        CYC += SINGLE_CYCLE(addr) ? 2 * d->c : d->c;  // (taken off again)
        for (int i = 0; i < 8; i++)
          if ((list >> i) & 1) { WR32(addr, r[i]); addr += 4; }
        r[a] = addr;
        break;
      }
      case OP_LDM: {
        u32 list = d->imm, addr = r[a], in[8], n = 0;
        CYC += SINGLE_CYCLE(addr) ? 2 * d->c : d->c;
        for (u32 l = list; l; l &= l - 1) { in[n++] = RD32(addr); addr += 4; }
        n = 0;
        for (int i = 0; i < 8; i++)
          if ((list >> i) & 1) r[i] = in[n++];
        if (!((list >> a) & 1)) r[a] = addr;
        break;
      }
      case OP_BCOND:
        if (cond_pass_l(NZ, CF, VF, a)) npc = d->imm, CYC++;
        HEAT(npc); break;
      case OP_B: npc = d->imm; HEAT(npc); break;
      case OP_BL:
        r[14] = (pc + 4) | 1;
        npc = d->imm;
        HEAT(npc);
        break;
      case OP_SVC:
        PC = npc;
        SYNC_OUT;
        // Where it can't interrupt, it's a HardFault (and in the HardFault handler, the end).
        if ((i32)exc_prio(c, 11) < exec_prio(c)) exc_enter(c, 11, npc);
        else hard_fault(c, npc, FAULT_SVC);
        SYNC_IN;
        if (c->state != RUN) goto out;
        continue;
      case OP_MSR: {
        u32 v = r[a];
        npc = pc + 4;
        if (b > 3 && unprivileged(c)) break;  // ignored
        switch (b) {
          case 0: case 1: case 2: case 3: { u32 n_ = (v >> 31) & 1, z_ = (v >> 30) & 1; NZ = z_ ? 0 : (n_ ? 0x80000000u : 1); CF = (v >> 29) & 1; VF = (v >> 28) & 1; } break;
          case 8: if (using_psp(c)) c->msp = v & ~3u; else r[13] = v & ~3u; break;
          case 9: if (using_psp(c)) r[13] = v & ~3u; else c->psp = v & ~3u; break;
          case 16: c->primask = v & 1; c->check = 1; break;
          case 20:
            if (c->ipsr) c->control = v & 1;  // in a handler it's the main stack
            else {
              int was = using_psp(c);
              c->control = v & 3;
              int now_psp = using_psp(c);
              if (was != now_psp) {
                if (now_psp) { c->msp = r[13]; r[13] = c->psp; }
                else { c->psp = r[13]; r[13] = c->msp; }
              }
            }
            break;
        }
        break;
      }
      case OP_MRS: {
        u32 v = 0;
        switch (b > 7 && b < 20 && unprivileged(c) ? 4 : b) {
          case 0: case 1: case 2: case 3: case 5: case 6: case 7:
            if (b < 4) v = ((NZ >> 31) << 31) | ((u32)(NZ == 0) << 30) | (CF << 29) | (VF << 28);
            if (b & 1 && !unprivileged(c)) v |= c->ipsr;
            break;
          case 8: v = using_psp(c) ? c->msp : r[13]; break;
          case 9: v = using_psp(c) ? r[13] : c->psp; break;
          case 16: v = c->primask; break;
          case 20: v = c->control; break;
        }
        r[a] = v;
        npc = pc + 4;
        break;
      }
      case OP_BARRIER: npc = pc + 4; break;
      case OP_JIT:
        if ((pc >> 24) != a) { decode(pc, d); CYC--; continue; }
        CYC--;
        SYNC_OUT;
        run_blocks(c, d);
        SYNC_IN;
        HEAT(PC);
        if (c->state == HALTED) goto out;
        continue;
      default:  // OP_UDF
        SYNC_OUT; hard_fault(c, pc, FAULT_UNDEFINED); SYNC_IN;
        if (c->state != RUN) goto out;
        continue;
    }
    PC = npc;
    continue;
  data_fault: {
      u32 why = bus_error;
      bus_error = 0;
      SYNC_OUT; hard_fault(c, pc, why); SYNC_IN;
      if (c->state != RUN) goto out;
    }
  }
out:
  SYNC_OUT;
  c->instructions += c->cycles - start;
  if (slowed) {
    u64 owed = (c->cycles - start - (c->idled - idled)) * slowed + c->owed;
    c->cycles += owed >> 8;
    c->owed = owed & 255;
  }
  if (c->state != RUN && c->cycles < limit) c->cycles = limit;
  cur = 0;
}

// ---------------------------------------------------------------- SysTick

// Counts core `c`'s on to `t`: in cycles, or (CLKSOURCE 0) in the watchdog's 1 us ticks (datasheet 2.4.5.1.1).
static void systick_upto(Core *c, u64 t) {
  if (t <= c->syst_at) return;
  u64 us = cycles_to_us(t);
  u64 n = (c->syst_csr & 4) ? t - c->syst_at : us - c->syst_us;
  c->syst_at = t;
  c->syst_us = us;
  if (!(c->syst_csr & 1) || !n) return;
  if (n < c->syst_cvr) {
    c->syst_cvr -= (u32)n;
    return;
  }
  // It reaches 0 on its way down; the tick after that it starts again from RVR, if that isn't 0.
  u32 reached = c->syst_cvr != 0;
  n -= c->syst_cvr;
  c->syst_cvr = 0;
  if (n && c->syst_rvr) {
    u64 period = (u64)c->syst_rvr + 1;
    if (n >= period) reached = 1;
    n %= period;
    c->syst_cvr = n ? (u32)(c->syst_rvr - (n - 1)) : 0;
  }
  if (!reached) return;
  c->syst_csr |= 1u << 16;
  if (c->syst_csr & 2) {
    if (!c->pendst) sevonpend(c);
    c->pendst = 1;
    c->check = 1;
  }
}

// The cycle core `c`'s next interrupts it at.
static u64 systick_next(Core *c) {
  if ((c->syst_csr & 3) != 3 || !(c->syst_cvr | c->syst_rvr)) return ~0ull;
  u64 n = c->syst_cvr ? c->syst_cvr : (u64)c->syst_rvr + 1;
  return (c->syst_csr & 4) ? c->syst_at + n : us_to_cycles(c->syst_us + n);
}

#include "chip/sched.c"
#include "chip/flash.c"
#include "chip/timers.c"
#include "chip/serial.c"
#include "chip/pwm_adc.c"
#include "chip/pio.c"
#include "chip/dma.c"
#include "chip/usb.c"
static void systick_changed(Core *c) { cut_slice(systick_next(c)); }

#include "chip/host.c"

// ---------------------------------------------------------------- test hooks (differential fuzzing)

EXPORT(rp_test_set_reg) void rp_test_set_reg(int r, u32 v) { cores[0].r[r & 15] = v; }
EXPORT(rp_test_set_pc) void rp_test_set_pc(u32 pc) {
  cores[0].pc = pc;
  cores[0].state = RUN;
  cores[0].ipsr = 0;
  cores[0].primask = 1;  // keep interrupts out of single steps
}
EXPORT(rp_test_set_flags) void rp_test_set_flags(u32 x) { set_flags_from_xpsr(&cores[0], x); }
EXPORT(rp_test_flags) u32 rp_test_flags(void) { return xpsr_of(&cores[0]) & 0xf0000000u; }
EXPORT(rp_test_step) void rp_test_step(void) {
  Core *c = &cores[0];
  memset(dsram, 0, sizeof dsram);
  memset(code_page, 0, sizeof code_page);
  run_core(c, c->cycles + 1);
}
EXPORT(rp_test_interp_write) void rp_test_interp_write(int i, u32 off, u32 v) { interp_write(&cores[0].interp[i & 1], i & 1, off, v); }
EXPORT(rp_test_interp_read) u32 rp_test_interp_read(int i, u32 off) { return interp_read(&cores[0].interp[i & 1], i & 1, off); }

EXPORT(rp_first_bad) u32 rp_first_bad(int what) {
  switch (what) {
    case 0: return first_bad_addr;
    case 1: return first_bad_pc;
    case 2: return first_bad_lr;
    case 3: return first_bad_core;
    default: return (u32)(first_bad_instr / 1000);
  }
}

EXPORT(rp_trace) void rp_trace(int on) { trace_on = (u32)on; }
EXPORT(rp_trace_get) u32 rp_trace_get(int i, int what) {
  u32 k = (trace_pos + (u32)i) & 63;
  return what < 0 ? trace_pc[k] : trace_r[k][what & 3];
}

EXPORT(rp_watch) void rp_watch(u32 pc) { watch_pc = pc; watch_n = 0; }
EXPORT(rp_watch_n) u32 rp_watch_n(void) { return watch_n; }
EXPORT(rp_watch_get) u32 rp_watch_get(int i, int reg) { return watch_r[(u32)i & 63][reg & 7]; }

EXPORT(rp_prof) void rp_prof(int on) { prof_on = (u32)on; prof_n = 0; }
EXPORT(rp_prof_n) u32 rp_prof_n(void) { return prof_n; }
EXPORT(rp_prof_buf) u32 *rp_prof_buf(void) { return prof_pc; }

// ---------------------------------------------------------------- JIT support (the compiler is jit.mjs)

static Dec scratch_dec;
// Installs table index `fn` for the trace that starts with the block at `pc`, whose own is `block`, or for the one that
// takes over from it; 0 if it can't. Where it goes is watched too, if `watch`, and it's asked for again.
EXPORT(rp_jit_trace) u32 rp_jit_trace(u32 pc, u32 fn, u32 block, u32 watch) {
  Dec *d = dec_ptr(pc);
  if (!d || d->op != OP_JIT) return 0;
  u32 i = 0;
  while (i < trace_n && trace[i].pc != pc) i++;
  if (i == trace_n) {
    if (d->imm != block || trace_n >= TRACES) return 0;
    trace[trace_n].pc = pc;
    trace[trace_n++].fn = block;
  }
  d->imm = fn;
  if (fn < HOPS) hop[fn].n = watch ? 0 : TRACE_AT, hop[fn].sure = 0;
  return 1;
}
// A block's function again, as `fn`; 0 if it isn't there any more. The trace that starts with it goes.
EXPORT(rp_jit_replace) u32 rp_jit_replace(u32 pc, u32 was, u32 fn) {
  Dec *d = dec_ptr(pc);
  if (!d || d->op != OP_JIT || d->a != pc >> 24) return 0;
  if (was < HOPS && fn < HOPS) hop[fn] = hop[was];
  for (u32 i = 0; i < trace_n; i++)
    if (trace[i].pc == pc) {
      trace[i] = trace[--trace_n];
      d->imm = was;
      break;
    }
  if (d->imm != was) return 0;
  d->imm = fn;
  return 1;
}
// The trace being made goes through the instruction at `pc`.
EXPORT(rp_jit_trace_through) void rp_jit_trace_through(u32 pc) { trace_page[((pc & 0xffffff) % FLASH_SIZE) >> 12] = 1; }
static int traces_touch(u32 off, u32 n) {
  for (u32 p = off >> 12; p <= (off + n) >> 12 && p < FLASH_SIZE >> 12; p++)
    if (trace_page[p]) return 1;
  return 0;
}
static void traces_undo(void) {
  for (u32 i = 0; i < trace_n; i++) {
    Dec *d = dec_ptr(trace[i].pc);
    if (d && d->op == OP_JIT) d->imm = trace[i].fn;
    if (trace[i].fn < HOPS) hop[trace[i].fn].n = hop[trace[i].fn].sure = 0;
  }
  memset(trace_page, 0, sizeof trace_page);
  trace_n = trace_req_n = 0;
  trace_undone++;
}
EXPORT(rp_jit_undone) u32 rp_jit_undone(void) { return trace_undone; }
EXPORT(rp_jit_trace_n) u32 rp_jit_trace_n(void) { return trace_req_n; }
EXPORT(rp_jit_trace_buf) u32 *rp_jit_trace_buf(void) { return trace_req; }
EXPORT(rp_jit_trace_clear) void rp_jit_trace_clear(void) { trace_req_n = 0; }
// Where the block with function `fn` mostly goes on to, or 0 if that's not settled.
EXPORT(rp_jit_next) u32 rp_jit_next(u32 fn) {
  return fn < HOPS && hop[fn].n >= 32 && hop[fn].sure * 2 >= hop[fn].n ? hop[fn].next : 0;
}
// The branch it mostly leaves by, if it's a trace: 0 its end.
EXPORT(rp_jit_by) u32 rp_jit_by(u32 fn) { return fn < HOPS ? hop[fn].at : 0; }
// Whether it goes to `pc` at times.
EXPORT(rp_jit_goes) u32 rp_jit_goes(u32 fn, u32 pc) {
  return fn < HOPS && hop[fn].n >= 32 && (hop[fn].next == pc || hop[fn].other == pc);
}

// A compiled block left before the instruction at `pc`, whose address isn't in RAM or flash: the interpreter does it.
// One that keeps doing that is asked for again, with a call into the core there (slow_req).
#define SLOWS 1024
static u8 slow_seen[16384];
static u32 slow_req[SLOWS], slow_req_n;
EXPORT(rp_jit_slow) void rp_jit_slow(u32 pc) {
  left_at = 1;
  u8 *n = &slow_seen[(pc >> 1) & 16383];
  if (*n < 8) (*n)++;
  else if (slow_req_n < SLOWS) slow_req[slow_req_n++] = pc, *n = 0;
}
// Nothing compiled is in use any more, and nothing is known of any program.
static u32 jit_fresh;
static void jit_forget(void) {
  traces_undo();
  memset(hop, 0, sizeof hop);
  memset(heat, 0, sizeof heat);
  memset(slow_seen, 0, sizeof slow_seen);
  jit_req_n = slow_req_n = 0;
  jit_fresh++;
}
EXPORT(rp_jit_fresh) u32 rp_jit_fresh(void) { return jit_fresh; }
EXPORT(rp_jit_slow_n) u32 rp_jit_slow_n(void) { return slow_req_n; }
EXPORT(rp_jit_slow_buf) u32 *rp_jit_slow_buf(void) { return slow_req; }
EXPORT(rp_jit_slow_clear) void rp_jit_slow_clear(void) { slow_req_n = 0; }

EXPORT(rp_jit_enable) void rp_jit_enable(int on) { jit_enabled = (u32)on; }
EXPORT(rp_jit_req_n) u32 rp_jit_req_n(void) { return jit_req_n; }
EXPORT(rp_jit_req_buf) u32 *rp_jit_req_buf(void) { return jit_req; }
EXPORT(rp_jit_req_clear) void rp_jit_req_clear(void) { jit_req_n = 0; }
// decode without touching the cache; returns a pointer to {op,a,b,c,imm}
EXPORT(rp_jit_decode) Dec *rp_jit_decode(u32 pc) {
  Dec *d = dec_ptr(pc);
  if (!d || d == &dnow) return 0;
  decode(pc, &scratch_dec);
  return &scratch_dec;
}
// install table index fn for the block [pc, end)
EXPORT(rp_jit_install) void rp_jit_install(u32 pc, u32 fn, u32 end) {
  Dec *d = dec_ptr(pc);
  if (!d) return;
  if (pc - 0x20000000u < SRAM_SIZE) {
    for (u32 a = pc; a < end; a += 1u << CODE_SHIFT) code_page[(a - 0x20000000u) >> CODE_SHIFT] = 1;
    code_page[(end - 1 - 0x20000000u) >> CODE_SHIFT] = 1;
  }
  d->op = OP_JIT;
  d->a = (u8)(pc >> 24);
  d->imm = fn;
}
// Reads from compiled code: it has published the core's pc, cycles, registers and flags, and adds `skip` to its
// cycles after (idle_seen).
// One that goes nowhere takes the HardFault from there; `faulted` tells the block, which leaves without another word.
// (Of an instruction's several, the rest aren't made.)
static NOINLINE void jit_faults(void) {
  u32 why = bus_error;
  bus_error = 0;
  hard_fault(cur, cur->pc, why);
  cur->faulted = 1;
}
// A load or store at the single-cycle port, by itself, takes a cycle less than the block counts.
static void jit_single(u32 a) {
  if (!SINGLE_CYCLE(a)) return;
  cur->cycles--;
  cur->skip--;
}
static u32 jit_rd32(u32 a) {
  u32 v;
  if (cur->faulted) return 0;
  if (!spi_sr_now(a, &v)) v = rd32(a);
  if (bus_error) jit_faults();
  else idle_look(cur, a, v);
  return v;
}
EXPORT(rp_jit_rd32) u32 rp_jit_rd32(u32 a) { jit_single(a); return jit_rd32(a); }
EXPORT(rp_jit_rdm) u32 rp_jit_rdm(u32 a) { return jit_rd32(a); }  // one of several
EXPORT(rp_jit_rd16) u32 rp_jit_rd16(u32 a) {
  jit_single(a);
  u32 v = slow_read16(a);
  if (bus_error) jit_faults();
  else idle_look(cur, a, v);
  return v;
}
EXPORT(rp_jit_rd8) u32 rp_jit_rd8(u32 a) {
  jit_single(a);
  u32 v = slow_read8(a);
  if (bus_error) jit_faults();
  else idle_look(cur, a, v);
  return v;
}
EXPORT(rp_jit_wrm) void rp_jit_wrm(u32 a, u32 v) {
  if (cur->faulted) return;
  wr32(a, v);
  if (bus_error) jit_faults();
}
EXPORT(rp_jit_wr32) void rp_jit_wr32(u32 a, u32 v) { jit_single(a); rp_jit_wrm(a, v); }
EXPORT(rp_jit_wr16) void rp_jit_wr16(u32 a, u32 v) {
  jit_single(a);
  wr16(a, v);
  if (bus_error) jit_faults();
}
EXPORT(rp_jit_wr8) void rp_jit_wr8(u32 a, u32 v) {
  jit_single(a);
  wr8(a, v);
  if (bus_error) jit_faults();
}
EXPORT(rp_jit_inval) void rp_jit_inval(u32 off) { inval_code_page(off); }
EXPORT(rp_jit_bx) void rp_jit_bx(Core *c, u32 t) { branch_interwork(c, t); }
EXPORT(rp_jit_blx) void rp_jit_blx(Core *c, u32 t) { go(c, t); }
EXPORT(rp_jit_sev) void rp_jit_sev(void) { took(); cores[0].event = 1; cores[1].event = 1; cross_wake(); }
EXPORT(rp_code_inval_count) u32 rp_code_inval_count(void) { return code_inval_count; }
EXPORT(rp_core_ptr) Core *rp_core_ptr(int i) { return &cores[i & 1]; }
EXPORT(rp_jit_cycles) u32 rp_jit_cycles(u32 op) { return op_cycles[op & 255]; }
EXPORT(rp_layout) u32 rp_layout(int k) {
  switch (k) {
    case 0: return (u32)__builtin_offsetof(Core, r);
    case 1: return (u32)__builtin_offsetof(Core, pc);
    case 2: return (u32)__builtin_offsetof(Core, nz);
    case 3: return (u32)__builtin_offsetof(Core, cf);
    case 4: return (u32)__builtin_offsetof(Core, vf);
    case 5: return (u32)__builtin_offsetof(Core, cycles);
    case 6: return (u32)__builtin_offsetof(Core, limit);
    case 7: return (u32)__builtin_offsetof(Core, check);
    case 8: return (u32)(uintptr_t)sram;
    case 9: return SRAM_SIZE;
    case 10: return (u32)(uintptr_t)flash;
    case 11: return FLASH_SIZE;
    case 12: return (u32)(uintptr_t)code_page;
    case 13: return (u32)__builtin_offsetof(Core, state);
    case 14: return (u32)sizeof(Dec);
    case 15: return CODE_SHIFT;
    case 16: return (u32)__builtin_offsetof(Core, stores);
    case 17: return (u32)__builtin_offsetof(Core, skip);
    case 18: return (u32)(uintptr_t)&left_at;
    case 19: return (u32)__builtin_offsetof(Core, faulted);
    default: return 0;
  }
}
EXPORT(rp_test_run) void rp_test_run(u32 n) { run_core(&cores[0], cores[0].cycles + n); }
EXPORT(rp_test_cycles) u32 rp_test_cycles(void) { return (u32)cores[0].cycles; }
EXPORT(rp_test_instr) u32 rp_test_instr(void) { return (u32)cores[0].instructions; }
