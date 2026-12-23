// Resets, booting the cores, the scheduler that runs the chip a stretch at a time,
// and what the host (the circuit simulator) sees of the chip.

// The boot ROM image (16 KB). It isn't part of this source: the host copies it in through rp_rom before the
// first reset. Built with -DRP_ROM_EMBEDDED, it comes instead from a bootrom.h the build generates.
#ifdef RP_ROM_EMBEDDED
#include "bootrom.h"
#else
static u8 BOOTROM[ROM_SIZE];
#endif
EXPORT(rp_rom) u8 *rp_rom(void) { return (u8 *)BOOTROM; }

static u64 total_instructions;
static u32 pending_reset, reset_count;

// ---------------------------------------------------------------- resets

static void peri_reset(int bit) {
  switch (bit) {
    case 0: adc_reset(); break;
    case 2: dma_reset(); break;
    case 3: i2c_reset(0); break;
    case 4: i2c_reset(1); break;
    case 5:
      io_reset();
      pins_refresh();
      inputs_refresh();
      break;
    case 1:  // BUSCTRL: PERFSEL0 to 3
      memset(&apb[0x30000 >> 2], 0, 0x28);
      for (u32 r = 0x0c; r <= 0x24; r += 8) apb[(0x30000 + r) >> 2] = 0x1f;
      break;
    case 6:
      for (int i = 0; i < 6; i++) qspi_ctrl[i] = 0x1f;
      break;
    case 8:
      pads_reset();
      pins_refresh();
      inputs_refresh();
      break;
    case 9:  // PADS_QSPI: VOLTAGE_SELECT, SCLK, SD0 to 3, SS
      for (u32 r = 0; r < 7; r++) apb[(0x20000 >> 2) + r] = !r ? 0 : r == 1 ? 0x56 : r == 6 ? 0x5a : 0x52;
      break;
    case 10: pio_reset_block(0); break;
    case 11: pio_reset_block(1); break;
    case 12: case 13: {
      u32 b = bit == 12 ? 0x28000 : 0x2c000;
      apb[b >> 2] = 1;
      apb[(b + 4) >> 2] = 0x2d;
      apb[(b + 8) >> 2] = 0;
      apb[(b + 12) >> 2] = 0x77000;
      clocks_update();
      break;
    }
    case 14: pwm_reset(); break;
    case 15: rtc_reset(); break;
    case 16: spi_reset(0); break;
    case 17: spi_reset(1); break;
    case 18:  // SYSCFG: PROC_CONFIG and DBGFORCE
      memset(&apb[0x04000 >> 2], 0, 0x1c);
      apb[0x04008 >> 2] = 0x10000000;
      apb[0x04014 >> 2] = 0x66;
      break;
    case 21: timer_reset(); break;
    case 22: uart_reset(0); break;
    case 23: uart_reset(1); break;
    case 24: usb_reset(); break;
  }
}

// A core coming out of reset: the boot ROM's vectors, as the hardware does.
static void core_boot(Core *c, int id) {
  u64 instr = c->instructions;
  memset(c, 0, sizeof *c);
  c->id = id;
  c->instructions = instr;
  c->cycles = access_cycles();
  c->msp = ld32(rom);
  c->r[13] = c->msp;
  c->pc = ld32(rom + 4) & ~1u;
  c->state = RUN;
  c->check = 1;
}

static void reset_request(int kind) {
  if ((u32)kind > pending_reset) pending_reset = (u32)kind;
  stop_now(STOP_RESET);
}

static void chip_reset(int power_on) {
  Core *saved = cur;
  // The regulator, the brown-out detector and what the last chip-level reset was (HAD_POR) outlast other resets.
  u32 vreg = power_on ? 0xb1 : apb[0x64000 >> 2], bod = power_on ? 0x91 : apb[0x64004 >> 2], had = power_on ? 0x100 : apb[0x64008 >> 2];
  cur = 0;
  when = now;
  memcpy(rom, BOOTROM, ROM_SIZE);
  memset(drom, 0, sizeof drom);
  if (power_on) {
    memset(sram, 0, sizeof sram);
    memset(xipram, 0, sizeof xipram);
    memset(wd_scratch, 0, sizeof wd_scratch);
    wd_reason = 0;
    memset(dflash, 0, sizeof dflash);
    jit_forget();
  }
  memset(dsram, 0, sizeof dsram);
  memset(code_page, 0, sizeof code_page);
  memset(dxip, 0, sizeof dxip);
  memset(apb, 0, sizeof apb);
  apb[0x64000 >> 2] = vreg;
  apb[0x64004 >> 2] = bod;
  apb[0x64008 >> 2] = had;
  apb[0x60000 >> 2] = 0xaa0;  // ROSC CTRL and PHASE
  apb[0x60014 >> 2] = 8;
  memset(ahb_misc, 0, sizeof ahb_misc);
  for (int e = 0; e < EV_N; e++) ev_at[e] = ~0ull;
  ev_first = ~0ull;
  fifo_count[0] = fifo_count[1] = fifo_head[0] = fifo_head[1] = 0;
  fifo_err[0] = fifo_err[1] = 0;
  spinlocks = 0;
  gpio_out = gpio_oe = 0;
  resets_reset = 0x01ffffff;
  psm_frce_off = 0;
  wd_ctrl = 7u << 24;
  wd_tick = 0x200;
  clocks_reset();
  ssi_reset();
  fl_end();
  xip_ctrl = 3;
  xip_stream_ctr = 0;
  serial_roles();
  for (int b = 0; b < 25; b++) peri_reset(b);
  usb_reset();
  dma_t = now;
  pending_reset = 0;
  core_boot(&cores[0], 0);
  core_boot(&cores[1], 1);
  cores[0].cycles = cores[1].cycles = now;
  update_irqs();
  pins_refresh();
  inputs_refresh();
  reset_count++;
  cur = saved;
}

// ---------------------------------------------------------------- what reaches the blocks from the pins

static void inputs_changed(u32 was, u32 now_in) {
  u64 t = access_cycles();
  u32 d = was ^ now_in;
  if (d & sel_mask[F_UART]) {
    uart_input(0, t);
    uart_input(1, t);
  }
  if (d & sel_mask[F_SPI]) {
    spi_input(0, t);
    spi_input(1, t);
  }
  if (d & sel_mask[F_I2C]) {
    i2c_input(0, t);
    i2c_input(1, t);
  }
  if (d & sel_mask[F_PWM]) pwm_input(t, was, now_in);
}

// Timing that depends on clk_sys's speed is worked out again when it changes.
static void clock_changed(void) {
  timer_schedule();
  wdog_schedule();
}

// A core that sleeps can be woken by what the other core does: it stops there so
// the sleeper wakes on time rather than at the end of the stretch.
static void cross_wake(void) {
  if (!cur) return;
  Core *o = &cores[cur->id ^ 1];
  if (o->state != SLEEP_WFI && o->state != SLEEP_WFE) return;
  if (o->cycles > cur->cycles) return;
  wake_check(o);
  if (o->state != RUN) return;
  o->cycles = cur->cycles;
  if (cur->cycles < slice_end) slice_end = cur->cycles;
  if (cur->limit > cur->cycles) cur->limit = cur->cycles;
}

static u8 uart_log[2][4096];
static u32 uart_log_n[2];
static void uart_tap(int i, u32 byte) {
  if (uart_log_n[i] < sizeof uart_log[i]) uart_log[i][uart_log_n[i]++] = (u8)byte;
}

// ---------------------------------------------------------------- the scheduler

// Cores take turns of at most this many cycles, so the two stay close in time.
#define QUANTUM 2048
// This often with PIO driving pins the circuit watches; or reading pins while both cores run, since one that asks PIO
// for its results takes it to its own time, past what the other has yet to do to the pins.
#define QUANTUM_PIO 128

static u32 pio_watched(void) {
  return (sel_mask[F_PIO0] | sel_mask[F_PIO1]) & stop_mask && (pio_running_sms(&pio[0]) | pio_running_sms(&pio[1]));
}

EXPORT(rp_slow) void rp_slow(u32 by) { slowed = by; }

// Runs the chip for up to `cycles` of clk_sys; it stops early where a pin the
// circuit watches changes (rp_stopped says why). Returns the instructions run.
EXPORT(rp_run) u32 rp_run(u32 cycles) {
  u64 target = now + cycles;
  u64 before = cores[0].instructions + cores[1].instructions;
  stop_flags = 0;
  // The host may have changed what it watches.
  cur = 0;
  when = now;
  spi_settle();
  while (now < target) {
    cur = 0;
    when = now;
    slice_end = ~0ull;
    events_run(now);
    spi_upto(now);
    if (pending_reset) {
      chip_reset(0);
      stop_flags &= ~(u32)STOP_RESET;
    }
    if (stop_flags) break;
    u64 end = target;
    // With both cores asleep nothing happens till the next event: no need to take turns.
    u64 awake = ~0ull;  // when the first of the cores that are awake goes on
    for (int i = 0; i < 2; i++) {
      Core *c = &cores[i];
      if (c->state == SLEEP_WFI || c->state == SLEEP_WFE) wake_check(c);
      if (c->state == RUN && c->cycles < awake) awake = slowed && c->cycles > now ? c->cycles : now;
    }
    u32 both = cores[0].state == RUN && cores[1].state == RUN;
    if (pio_watched() || (both && pio_reads())) awake = now + QUANTUM_PIO;
    else if (awake != ~0ull) awake += QUANTUM;
    if (awake < end) end = awake;
    if (ev_first < end) end = ev_first;
    for (int i = 0; i < 2; i++) {
      u64 st = systick_next(&cores[i]);
      if (st > now && st < end) end = st;
    }
    if (end <= now) end = now + 1;
    slice_end = end;
    // The cores that are awake go first, so one asleep can be woken by them in time.
    for (int pass = 0; pass < 2; pass++)
      for (int i = 0; i < 2; i++) {
        Core *c = &cores[i];
        if (c->state == HALTED) continue;
        if ((c->state == RUN) != (pass == 0)) continue;
        if (c->cycles < now) c->cycles = now;
        if (c->cycles < slice_end) run_core(c, slice_end);
      }
    cur = 0;
    for (int i = 0; i < 2; i++)
      if (cores[i].state == HALTED && cores[i].cycles < slice_end) cores[i].cycles = slice_end;
    if (prof_on) {
      prof_pc[prof_n++ & 0xffff] = cores[0].state == RUN ? cores[0].pc : 0;
      prof_pc[prof_n++ & 0xffff] = cores[1].state == RUN ? cores[1].pc | 1 : 1;
    }
    now = slice_end;
    for (int i = 0; i < 2; i++) systick_upto(&cores[i], now);
    if (now - time_base_cycles > 0x100000000ull) rebase_time(now);
  }
  // Everything due by now has happened, and PIO is caught up.
  cur = 0;
  when = now;
  slice_end = ~0ull;
  events_run(now);
  spi_upto(now);
  pins_look();
  u64 done = cores[0].instructions + cores[1].instructions - before;
  total_instructions += done;
  return (u32)done;
}

// ---------------------------------------------------------------- loops that wait

// A busy DMA channel working on [base, base + n): reading from it or writing to it, or only writing.
static u32 dma_touches(u32 base, u32 n) {
  EACH_BUSY(i)
    if (dch[i].read - base < n || dch[i].write - base < n) return 1;
  return 0;
}
static u32 dma_writes(u32 base, u32 n) {
  EACH_BUSY(i)
    if (dch[i].write - base < n) return 1;
  return 0;
}

static u32 pwm_any_on(void) {
  for (int i = 0; i < 8; i++)
    if (pwm_on(&pwm[i])) return 1;
  return 0;
}

// Up to when a read of `a` made at `t` keeps giving what it gave, as far as the chip can tell without running on:
// for ever for what changes only at an event (the next event bounds it, see idle_seen) or by another core (the
// end of the turn bounds that); the timer's count till its next microsecond; `t` for what changes on its own
// between events (PIO, PWM counters, SysTick, a DMA channel working on it) or isn't known.
static u64 read_stable_until(u32 a, u64 t) {
  const u64 ever = ~0ull;
  switch (a >> 28) {
    case 0x0: return ever;
    case 0x1:  // the flash's controller is busy till its last frame is out
      return (a >> 24) != 0x18 ? ever : ssi_left ? t : t < ssi_busy_until ? ssi_busy_until : ever;
    case 0x2: return ever;  // what DMA writes to RAM is ruled out in idle_seen
    case 0xd: {
      u32 off = a & 0xfff;
      // GPIO_IN, GPIO_HI_IN: PIO and PWM move pins between events.
      // SPI words on demand move them at their own moments.
      if (off == 0x004 || off == 0x008) return (pio_running_sms(&pio[0]) | pio_running_sms(&pio[1])) || pwm_any_on() || spi_moving() ? t : spi_due;
      return ever;
    }
    case 0xe:
      // SysTick's count and its COUNTFLAG move every cycle.
      return (a & 0xfff0u) == 0xe010u ? t : ever;
    case 0x4:
    case 0x5: break;
    default: return t;
  }
  u32 base = a & ~0x3fffu, r = a & 0xfffu;
  switch (base) {
    case 0x40054000u:
      // TIMERAWH, TIMERAWL; TIMEHR/TIMELR latch, so they're left alone.
      if ((r == 0x24 || r == 0x28) && !timer_paused) {
        u64 us = cycles_to_us(t);
        return r == 0x28 ? us_to_cycles(us + 1) : timer_at(((us + timer_skew) | 0xffffffffull) + 1);
      }
      if (r == 0x08 || r == 0x0c) return t;
      return ever;
    case 0x40034000u:  // UART0
    case 0x40038000u:  // UART1
    case 0x40044000u:  // I2C0
    case 0x40048000u:  // I2C1
    case 0x4004c000u:  // ADC
      return dma_touches(base, 0x4000) ? t : ever;
    case 0x4003c000u:  // SPI0
    case 0x40040000u:  // SPI1
      return dma_touches(base, 0x4000) ? t : spi_at[base == 0x40040000u];
    case 0x50000000u: {  // a DMA channel's CTRL, while it's busy with a block that makes its requests at events
      u32 f = r & 0x3c, i = r >> 6, treq = i < DMA_CH ? (dch[i].ctrl >> 15) & 0x3f : 0;
      if (i >= DMA_CH || !((dma_on >> i) & 1) || (f != 0x0c && f != 0x10 && f != 0x20 && f != 0x30)) return t;
      if (dma_touches(0x50000000u, 0x1000) || !((treq >= 16 && treq < 24) || (treq >= 32 && treq < 36))) return t;
      return dma_dreq(treq) ? t : ever;
    }
    case 0x50100000u:  // USB DPRAM: the controller writes it at its events
      return a < 0x50101000u && !dma_touches(0x50100000u, 0x1000) ? ever : t;
  }
  return t;
}

// Called with each read a core makes from the peripherals, once it has its value `v`, with the core's pc, cycles,
// registers and flags published. A core that comes back to the same read with the same registers and flags,
// having stored nothing since, and reads the same value, is waiting in a loop: each time round goes as the last
// did for as long as what it reads stays the same. It skips the times round that would come before anything it
// read could change, or anything else could reach it (an event, an interrupt, the other core at the end of the
// turn), whole ones, so it reaches this read at the moment it would have: `skip` is added to its cycles.
#define IDLE_LOOK 64
typedef u64 __attribute__((may_alias, aligned(4))) u64a;
static void idle_mark(Core *c, u32 a, u32 v, u64 t, u64 stable) {
  c->idle_pc = c->pc;
  c->idle_addr = a;
  c->idle_val = v;
  c->idle_t = t;
  c->idle_until = stable;
  // (Two at a time, written out: a loop would be made into a memory.copy, slow for so few.)
#define R2(x, i) (*(u64a *)&(x)[i])
  R2(c->idle_r, 0) = R2(c->r, 0), R2(c->idle_r, 2) = R2(c->r, 2), R2(c->idle_r, 4) = R2(c->r, 4);
  R2(c->idle_r, 6) = R2(c->r, 6), R2(c->idle_r, 8) = R2(c->r, 8), R2(c->idle_r, 10) = R2(c->r, 10);
  R2(c->idle_r, 12) = R2(c->r, 12), c->idle_r[14] = c->r[14];
  c->idle_nz = c->nz;
  c->idle_cf = c->cf;
  c->idle_vf = c->vf;
  c->idle_have = 1;
  c->idle_others = 0;
}

static u32 idle_same_r(const Core *c) {
#define D2(i) (R2(c->r, i) ^ R2(c->idle_r, i))
  return !(D2(0) | D2(2) | D2(4) | D2(6) | D2(8) | D2(10) | D2(12) | (c->r[14] ^ c->idle_r[14]));
}

// For tests, skipping can be turned off: it must change nothing but the time the host takes.
static u32 idle_skip = 1;
EXPORT(rp_test_idle_skip) void rp_test_idle_skip(u32 on) { idle_skip = on; }

static void idle_seen(Core *c, u32 a, u32 v) {
  // Once it stores something, what it was watching can't come round the same. Two reads with no store between
  // them may be a loop: that's when to start looking, so a core that stores as it goes pays only for this.
  if (c->stores != c->idle_stores || !idle_skip) {
    c->idle_stores = c->stores;
    c->idle_have = 0;
    return;
  }
  u64 t = c->cycles;
  u64 stable = read_stable_until(a, t);
  if (c->pc != c->idle_pc || a != c->idle_addr || !c->idle_have) {
    if (stable < c->idle_until) c->idle_until = stable;
    // The read it was watching hasn't come round again for a while: watch this one.
    if (!c->idle_have || ++c->idle_others > IDLE_LOOK) idle_mark(c, a, v, t, stable);
    return;
  }
  if (v != c->idle_val || c->check || c->nz != c->idle_nz || c->cf != c->idle_cf || c->vf != c->idle_vf || !idle_same_r(c)) {
    // What it waited for came, most likely.
    c->idle_have = 0;
    return;
  }
  u64 until = c->idle_until < stable ? c->idle_until : stable;
  if (c->limit < until) until = c->limit;
  if (ev_first < until) until = ev_first;
  u64 period = t - c->idle_t;
  // What DMA writes to RAM, the loop could be reading without going through here.
  if (period && until > t + period && !dma_writes(0x20000000u, 0x10000000u)) {
    u64 left = until - 1 - t;
    u64 turns = left >> 32 || period >> 32 ? left / period : (u32)left / (u32)period;
    c->skip += turns * period;
    c->idled += turns * period;
    t += turns * period;
  }
  c->idle_t = t;
  c->idle_until = stable;
  c->idle_others = 0;
}

// ---------------------------------------------------------------- host interface

// Power on: SRAM cleared, the flash kept (the host puts the program in it first).
EXPORT(rp_reset) void rp_reset(void) {
  now = 0;
  time_base_cycles = 0;
  time_base_us = 0;
  timer_skew = 0;
  clk_sys_hz = 0;
  bad_count = bad_addr = bad_pc = fault.n = 0;
  total_instructions = 0;
  rec_n = 0;
  stop_flags = 0;
  uart_log_n[0] = uart_log_n[1] = 0;
  ser_in_h = ser_in_n = ser_out_n = 0;
  host_state = H_OFF;
  cores[0].instructions = cores[1].instructions = 0;
  pin_in = 0;
  chip_reset(1);
  reset_count = 0;
}

EXPORT(rp_flash) u8 *rp_flash(void) { return flash; }
EXPORT(rp_flash_size) u32 rp_flash_size(void) { return FLASH_SIZE; }
EXPORT(rp_flash_changed) void rp_flash_changed(u32 off, u32 n) { flash_invalidate(off, n); }
EXPORT(rp_sram) u8 *rp_sram(void) { return sram; }
EXPORT(rp_set_hz) void rp_set_hz(u32 hz) {
  rebase_time(now);
  hz_override = hz;
}
EXPORT(rp_clk_sys) u32 rp_clk_sys(void) { return hz_eff(); }
EXPORT(rp_cycles_lo) u32 rp_cycles_lo(void) { return (u32)now; }
EXPORT(rp_cycles_hi) u32 rp_cycles_hi(void) { return (u32)(now >> 32); }
EXPORT(rp_time_us_lo) u32 rp_time_us_lo(void) { return (u32)cycles_to_us(now); }
EXPORT(rp_time_us_hi) u32 rp_time_us_hi(void) { return (u32)(cycles_to_us(now) >> 32); }
EXPORT(rp_instr_lo) u32 rp_instr_lo(void) { return (u32)total_instructions; }
EXPORT(rp_instr_hi) u32 rp_instr_hi(void) { return (u32)(total_instructions >> 32); }
EXPORT(rp_resets) u32 rp_resets(void) { return reset_count; }

EXPORT(rp_core_pc) u32 rp_core_pc(int i) { return cores[i & 1].pc; }
EXPORT(rp_core_reg) u32 rp_core_reg(int i, int r) { return cores[i & 1].r[r & 15]; }
EXPORT(rp_core_state) u32 rp_core_state(int i) { return (u32)cores[i & 1].state | (cores[i & 1].halt_reason << 8) | (cores[i & 1].ipsr << 24); }
// What a core faulted for last (0 how often any has, 1 the core, 2 its pc, 3 the address, 4 why: FAULT_*).
EXPORT(rp_fault) u32 rp_fault(int k) {
  return k == 0 ? fault.n : k == 1 ? fault.core : k == 2 ? fault.pc : k == 3 ? fault.addr : fault.why;
}
EXPORT(rp_bad_count) u32 rp_bad_count(void) { return bad_count; }
EXPORT(rp_bad_addr) u32 rp_bad_addr(void) { return bad_addr; }
EXPORT(rp_bad_pc) u32 rp_bad_pc(void) { return bad_pc; }

// The pins. The host says which it gives levels for, and which must stop the run when they change.
EXPORT(rp_pins_ext) void rp_pins_ext(u32 mask) {
  ext_mask = mask & PIN_MASK;
  when = now;
  inputs_refresh();
}
// The pins whose changes the circuit sees, and those it must see before the chip
// goes on (stop is a subset of seen).
EXPORT(rp_pins_seen) void rp_pins_seen(u32 seen, u32 stop) {
  seen_mask = (seen | stop) & PIN_MASK;
  stop_mask = stop & PIN_MASK;
  pwm_followed();
}
// Tap `i` reads a bus off pins clk, dat and sel (31: none); mode 0 takes it off.
EXPORT(rp_tap) void rp_tap(int i, u32 mode, u32 clk, u32 dat, u32 sel) {
  if (i < 0 || i >= NTAPS || mode > TAP_I2S || clk >= NPINS || dat >= NPINS) return;
  taps_set(i, mode, clk, dat, sel < NPINS ? sel : 31);
}
// Chip time of cycle (hi, lo), µs.
EXPORT(rp_us_at) double rp_us_at(u32 lo, u32 hi) {
  u64 c = (u64)hi << 32 | lo;
  u32 hz = hz_eff();
  if (!hz) return (double)time_base_us;
  return (double)time_base_us + ((double)c - (double)time_base_cycles) * 1e6 / hz;
}
EXPORT(rp_now_us) double rp_now_us(void) { return rp_us_at((u32)now, (u32)(now >> 32)); }
EXPORT(rp_set_inputs) void rp_set_inputs(u32 v) {
  cur = 0;
  when = now;
  events_run(now);
  in_ext = v & PIN_MASK;
  inputs_refresh();
}
EXPORT(rp_pin_out) u32 rp_pin_out(void) { return pin_out; }
EXPORT(rp_pin_oe) u32 rp_pin_oe(void) { return pin_oe; }
EXPORT(rp_pin_in) u32 rp_pin_in(void) { return pin_in; }
EXPORT(rp_pull_up) u32 rp_pull_up(void) { return pad_pu; }
EXPORT(rp_pull_down) u32 rp_pull_down(void) { return pad_pd; }
// Input `ch` (0-3: GP26-29, 4: the temperature sensor) is at `v0` volts now, heading for `vinf` at `rate` per second.
EXPORT(rp_adc_input) void rp_adc_input(int ch, double v0, double vinf, double rate) {
  if (ch < 0 || ch > 4) return;
  adc_v0[ch] = v0;
  adc_vinf[ch] = vinf;
  adc_rate[ch] = rate;
  adc_at[ch] = now;
}
EXPORT(rp_bootsel) void rp_bootsel(int on) { bootsel = on ? 1 : 0; }

// Every change in what the pins drive since the last clear, in time order.
EXPORT(rp_recs) Rec *rp_recs(void) { return recs; }
EXPORT(rp_rec_n) u32 rp_rec_n(void) { return rec_n; }
EXPORT(rp_rec_clear) void rp_rec_clear(void) { rec_n = 0; }
EXPORT(rp_stopped) u32 rp_stopped(void) { return stop_flags; }

// USB: the cable, and the serial port the computer opens on a CDC device.
EXPORT(rp_usb_plug) void rp_usb_plug(int on) {
  cur = 0;
  when = now;
  usb_plugged = on ? 1 : 0;
  host_device_changed();
}
EXPORT(rp_serial_open) u32 rp_serial_open(void) { return host_step == S_DONE && cdc_in_ep ? 1 : 0; }
EXPORT(rp_serial_put) u32 rp_serial_put(u32 byte) {
  if (ser_in_n >= SER_CAP) return 0;
  ser_in[(ser_in_h + ser_in_n++) % SER_CAP] = (u8)byte;
  cur = 0;
  when = now;
  host_poke();
  if (host_state == H_READY && host_next > now + ms_cycles(1)) host_at(now + 1);
  return 1;
}
EXPORT(rp_serial_out) u8 *rp_serial_out(void) { return ser_out; }
EXPORT(rp_serial_out_n) u32 rp_serial_out_n(void) { return ser_out_n; }
EXPORT(rp_serial_out_clear) void rp_serial_out_clear(void) { ser_out_n = 0; }

// What each UART sent, byte by byte, for tests and diagnostics.
EXPORT(rp_uart_tx) u8 *rp_uart_tx(int i) { return uart_log[i & 1]; }
EXPORT(rp_uart_tx_len) u32 rp_uart_tx_len(int i) { return uart_log_n[i & 1]; }
EXPORT(rp_uart_tx_clear) void rp_uart_tx_clear(int i) { uart_log_n[i & 1] = 0; }

EXPORT(rp_test_flush) void rp_test_flush(void) {
  memset(dsram, 0, sizeof dsram);
  memset(code_page, 0, sizeof code_page);
}
EXPORT(rp_code_inval_hist) u32 *rp_code_inval_hist(void) { return code_inval_hist; }

// ---------------------------------------------------------------- debug access (tests, tools)

// Core i's registers, numbered as GDB does: r0-r12, sp, lr, pc, then xPSR, MSP, PSP, PRIMASK, CONTROL.
EXPORT(rp_dbg_get) u32 rp_dbg_get(int i, int k) {
  Core *c = &cores[i & 1];
  switch (k) {
    case 15: return c->pc;
    case 16: return xpsr_of(c);
    case 17: return using_psp(c) ? c->msp : c->r[13];
    case 18: return using_psp(c) ? c->r[13] : c->psp;
    case 19: return c->primask;
    case 20: return c->control;
  }
  return (u32)k < 15 ? c->r[k] : 0;
}
EXPORT(rp_dbg_set) void rp_dbg_set(int i, int k, u32 v) {
  Core *c = &cores[i & 1];
  switch (k) {
    case 13: c->r[13] = v & ~3u; break;
    case 15: c->pc = v & ~1u; c->no_thumb = 0; break;
    case 16: set_flags_from_xpsr(c, v); c->ipsr = v & 0x3f; break;
    case 17: if (using_psp(c)) c->msp = v & ~3u; else c->r[13] = v & ~3u; break;
    case 18: if (using_psp(c)) c->r[13] = v & ~3u; else c->psp = v & ~3u; break;
    case 19: c->primask = v & 1; break;
    case 20: {
      int was = using_psp(c);
      c->control = v & 3;
      if (was != using_psp(c)) {
        u32 sp = c->r[13];
        if (was) { c->r[13] = c->msp; c->psp = sp; } else { c->r[13] = c->psp; c->msp = sp; }
      }
      break;
    }
    default: if ((u32)k < 15) c->r[k] = v;
  }
  c->check = 1;
}
// Halts core i (as a debugger does) or lets it run.
EXPORT(rp_dbg_halt) void rp_dbg_halt(int i, int on) {
  Core *c = &cores[i & 1];
  c->state = on ? HALTED : RUN;
  c->halt_reason = on ? 1 : 0;
  c->check = 1;
}
// Core i runs one instruction, after taking any exception that is due.
EXPORT(rp_dbg_step) void rp_dbg_step(int i) {
  Core *c = &cores[i & 1];
  if (c->cycles < now) c->cycles = now;
  run_core(c, c->cycles + 1);
}
// The bus as core i sees it (i < 0: as DMA and the debugger do), `size` 1, 2 or 4 bytes; reads and writes have
// their side effects.
EXPORT(rp_dbg_read) u32 rp_dbg_read(int i, u32 a, int size) {
  cur = i < 0 ? 0 : &cores[i & 1];
  when = now;
  u32 v = size == 1 ? rd8(a) : size == 2 ? rd16(a & ~1u) : rd32(a & ~3u);
  cur = 0;
  bus_error = 0;
  return v;
}
EXPORT(rp_dbg_write) void rp_dbg_write(int i, u32 a, u32 v, int size) {
  cur = i < 0 ? 0 : &cores[i & 1];
  when = now;
  if (size == 1) wr8(a, v);
  else if (size == 2) wr16(a & ~1u, v);
  else wr32(a & ~3u, v);
  cur = 0;
  bus_error = 0;
}
