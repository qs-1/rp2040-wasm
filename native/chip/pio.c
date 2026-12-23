// PIO: two blocks of four state machines, each running its program an instruction
// per clock (divided) with its FIFOs, shift registers, side-set and IRQ flags. They
// run lazily: brought up to the moment whenever the cores look at them and at the
// end of each stretch, every pin change noted with its own cycle.

typedef struct {
  u32 clkdiv, execctrl, shiftctrl, pinctrl;
  u32 pc, x, y, isr, osr, isr_n, osr_n, delay;
  u32 txf[8], rxf[8], tx_h, tx_n, rx_h, rx_n;
  u32 exec_instr, exec_pending;  // an instruction to run next (OUT EXEC, MOV EXEC, SMx_INSTR)
  u32 stalled, irq_waiting;
  u32 held[2], held_v[2];  // with OUT_STICKY, the pins its last OUT or SET goes on driving, and to what (levels, directions)
  u64 tq;  // its next clock, in 1/256 cycles
} Sm;

typedef struct {
  u32 ctrl, fdebug, irq, input_bypass, inte[2], intf[2];
  u16 instr[32];
  Sm sm[4];
  u32 out, oe;  // what the block drives
  u64 t;        // brought up to here
  u32 dirty;    // a pin changed since the last refresh
  u32 quiet;    // only taps follow its pins: see pio_quiet
  u32 forced;   // state machines holding a stalled instruction written to SMx_INSTR (EXEC_STALLED)
  u32 sticky;   // a state machine has OUT_STICKY or INLINE_OUT_EN on
} Pio;
static Pio pio[2];
static u32 pio_reads_mask, pio_reads_set = 1;  // see pio_reads

static u32 sm_depth_tx(Sm *s) { return (s->shiftctrl >> 30) & 1 ? 8 : ((s->shiftctrl >> 31) & 1 ? 0 : 4); }
static u32 sm_depth_rx(Sm *s) { return (s->shiftctrl >> 31) & 1 ? 8 : ((s->shiftctrl >> 30) & 1 ? 0 : 4); }
static u32 sm_push_thresh(Sm *s) { u32 n = (s->shiftctrl >> 20) & 31; return n ? n : 32; }
static u32 sm_pull_thresh(Sm *s) { u32 n = (s->shiftctrl >> 25) & 31; return n ? n : 32; }
static u32 sm_div(Sm *s) {
  u32 i = s->clkdiv >> 16, f = (s->clkdiv >> 8) & 0xff;
  return (i ? i : 65536) * 256 + (i ? f : 0);
}

static void pio_irq_changed(void) { update_irqs(); }

static u32 pio_intr(Pio *p) {
  u32 v = 0;
  for (int k = 0; k < 4; k++) {
    Sm *s = &p->sm[k];
    if (s->rx_n) v |= 1u << k;
    if (s->tx_n < sm_depth_tx(s)) v |= 1u << (4 + k);
  }
  return v | ((p->irq & 15) << 8);
}
static u32 pio_irq(int n, int line) {
  Pio *p = &pio[n];
  return ((pio_intr(p) & p->inte[line]) | p->intf[line]) ? 1 : 0;
}

static void pio_drive(int n, u32 *out, u32 *oe) {
  *out |= pio[n].out;
  *oe |= pio[n].oe;
}

static void pio_set_pins(Pio *p, u32 base, u32 count, u32 v, int dirs) {
  if (!count) return;
  u32 m = count > 31 ? ~0u : (1u << count) - 1;
  v &= m;
  if (base) m = m << base | m >> (32 - base), v = v << base | v >> (32 - base);
  u32 *reg = dirs ? &p->oe : &p->out, was = *reg;
  *reg = (was & ~m) | v;
  if (*reg != was) p->dirty = 1;
}

// What an OUT, a SET or a MOV to pins writes. With INLINE_OUT_EN, one bit of an OUT's or MOV's data (OUT_EN_SEL) says
// whether it writes at all. With OUT_STICKY the write goes on, over what other state machines do to the pins, until
// the next one, or until one that's turned off.
#define OUT_STICKY (1u << 17)
#define INLINE_OUT_EN (1u << 18)
static void sm_write_pins(Pio *p, Sm *s, int set, u32 v, int dirs) {
  u32 exec = s->execctrl, base = set ? s->pinctrl >> 5 : s->pinctrl, count = set ? (s->pinctrl >> 26) & 7 : (s->pinctrl >> 20) & 63;
  u32 on = set || !(exec & INLINE_OUT_EN) || ((v >> ((exec >> 19) & 31)) & 1);
  base &= 31;
  if (on) pio_set_pins(p, base, count, v, dirs);
  if (!(exec & OUT_STICKY)) return;
  u32 m = on ? count > 31 ? ~0u : (1u << count) - 1 : 0;
  v &= m;
  s->held[dirs] = base ? m << base | m >> (32 - base) : m;
  s->held_v[dirs] = base ? v << base | v >> (32 - base) : v;
}
static void pio_hold_pins(Pio *p) {
  for (int k = 0; k < 4; k++)
    for (int dirs = 0; dirs < 2; dirs++) {
      Sm *s = &p->sm[k];
      u32 *reg = dirs ? &p->oe : &p->out, v = (*reg & ~s->held[dirs]) | s->held_v[dirs];
      if (v != *reg) *reg = v, p->dirty = 1;
    }
}

static u32 pio_in_pins(u32 base) {
  u32 in = pin_in;
  return (in >> (base & 31)) | (base ? in << (32 - (base & 31)) : 0);
}

static void sm_restart(Sm *s) {
  s->isr = 0;
  s->isr_n = 0;
  s->osr_n = 32;
  s->delay = 0;
  s->stalled = 0;
  s->irq_waiting = 0;
  s->exec_pending = 0;
  s->held[0] = s->held[1] = s->held_v[0] = s->held_v[1] = 0;
}

static void pio_reset_block(int n) {
  Pio *p = &pio[n];
  pio_reads_set = 0;
  memset(p, 0, sizeof *p);
  for (int k = 0; k < 4; k++) {
    Sm *s = &p->sm[k];
    s->clkdiv = 0x10000;
    s->execctrl = 0x1f000;
    s->shiftctrl = 0xc0000;
    s->pinctrl = 0x14000000;
    sm_restart(s);
  }
  pins_refresh();
}

static void sm_fifo_changed(void) { dma_kick(); }

// Autopull as the datasheet's pseudocode has it (3.5.4.2): the OSR is refilled from the TX FIFO once
// the shift count reaches the threshold, on any cycle that isn't an OUT, and on an OUT that finds it empty.
static void sm_autopull(Sm *s) {
  if (!((s->shiftctrl >> 17) & 1) || s->osr_n < sm_pull_thresh(s) || !s->tx_n) return;
  s->osr = s->txf[s->tx_h++ & 7];
  s->tx_n--;
  s->osr_n = 0;
  sm_fifo_changed();
  pio_irq_changed();
}

static u32 rev32(u32 v) { return __builtin_bitreverse32(v); }

// One instruction (or one cycle of a stall or delay) of state machine `k` at cycle `t`.
static void sm_step(Pio *p, int k, u64 t) {
  Sm *s = &p->sm[k];
  if (s->delay && !s->stalled) {
    s->delay--;
    sm_autopull(s);
    return;
  }
  // An instruction from the exec latch (SMx_INSTR, OUT or MOV EXEC) leaves the program counter alone.
  u32 from_exec = s->exec_pending;
  u32 ins = from_exec ? s->exec_instr : p->instr[s->pc & 31];
  u32 pinctrl = s->pinctrl, exec = s->execctrl;
  u32 ss_count = (pinctrl >> 29) & 7, side_en = (exec >> 30) & 1;
  u32 dbits = 5 - ss_count;
  u32 field = (ins >> 8) & 31;
  u32 delay = field & ((1u << dbits) - 1);
  // Side-set happens when the instruction is issued, stall or not.
  u32 side = field >> dbits, side_n = ss_count;
  if (side_n && side_en) side_n = (side >> (side_n - 1)) & 1 ? side_n - 1 : 0;
  if (side_n) pio_set_pins(p, (pinctrl >> 10) & 31, side_n, side, (exec >> 29) & 1);
  u32 op = ins >> 13, arg = ins & 0xff;
  u32 jumped = 0, stall = 0;
  switch (op) {
    case 0: {  // JMP
      u32 cond = (arg >> 5) & 7, go = 0;
      switch (cond) {
        case 0: go = 1; break;
        case 1: go = !s->x; break;
        case 2: go = s->x != 0; s->x--; break;
        case 3: go = !s->y; break;
        case 4: go = s->y != 0; s->y--; break;
        case 5: go = s->x != s->y; break;
        case 6: go = (pin_in >> ((exec >> 24) & 31)) & 1; break;
        case 7: go = s->osr_n < sm_pull_thresh(s); break;
      }
      if (go) {
        s->pc = arg & 31;
        jumped = 1;
      }
      break;
    }
    case 1: {  // WAIT
      u32 pol = (arg >> 7) & 1, src = (arg >> 5) & 3, idx = arg & 31, ok = 0;
      if (src == 0) ok = ((pin_in >> idx) & 1) == pol;
      else if (src == 1) ok = ((pio_in_pins((pinctrl >> 15) & 31) >> idx) & 1) == pol;
      else if (src == 2) {
        u32 f = (idx & 0x10) ? ((idx + k) & 3) | (idx & 4) : idx & 7;
        ok = ((p->irq >> f) & 1) == pol;
        if (ok && pol) {
          p->irq &= ~(1u << f);
          pio_irq_changed();
        }
      }
      if (!ok) stall = 1;
      break;
    }
    case 2: {  // IN
      u32 src = (arg >> 5) & 7, n = arg & 31;
      if (!n) n = 32;
      u32 autopush = (s->shiftctrl >> 16) & 1;
      u32 d = 0;
      switch (src) {
        case 0: d = pio_in_pins((pinctrl >> 15) & 31); break;
        case 1: d = s->x; break;
        case 2: d = s->y; break;
        case 3: d = 0; break;
        case 6: d = s->isr; break;
        case 7: d = s->osr; break;
      }
      if (n < 32) d &= (1u << n) - 1;
      u32 isr;
      if ((s->shiftctrl >> 18) & 1) isr = n == 32 ? d : (s->isr >> n) | (d << (32 - n));
      else isr = n == 32 ? d : (s->isr << n) | d;
      u32 isr_n = s->isr_n + n > 32 ? 32 : s->isr_n + n;
      if (autopush && isr_n >= sm_push_thresh(s)) {
        // A full RX FIFO stalls the IN, which then runs again (3.5.4.1).
        if (s->rx_n >= sm_depth_rx(s)) {
          p->fdebug |= 1u << k;  // RXSTALL
          stall = 1;
          break;
        }
        s->rxf[(s->rx_h + s->rx_n++) & 7] = isr;
        s->isr = 0;
        s->isr_n = 0;
        sm_fifo_changed();
        pio_irq_changed();
      } else {
        s->isr = isr;
        s->isr_n = isr_n;
      }
      break;
    }
    case 3: {  // OUT
      u32 dst = (arg >> 5) & 7, n = arg & 31;
      if (!n) n = 32;
      u32 autopull = (s->shiftctrl >> 17) & 1;
      if (autopull && s->osr_n >= sm_pull_thresh(s)) {
        // An empty OSR can't be filled and shifted out on the same cycle: the OUT stalls (3.5.4.2).
        if (s->tx_n) sm_autopull(s);
        else p->fdebug |= 1u << (24 + k);  // TXSTALL
        stall = 1;
        break;
      }
      u32 d;
      if ((s->shiftctrl >> 19) & 1) {
        d = n == 32 ? s->osr : s->osr & ((1u << n) - 1);
        s->osr = n == 32 ? 0 : s->osr >> n;
      } else {
        d = n == 32 ? s->osr : s->osr >> (32 - n);
        s->osr = n == 32 ? 0 : s->osr << n;
      }
      s->osr_n = s->osr_n + n > 32 ? 32 : s->osr_n + n;
      switch (dst) {
        case 0: sm_write_pins(p, s, 0, d, 0); break;
        case 1: s->x = d; break;
        case 2: s->y = d; break;
        case 3: break;
        case 4: sm_write_pins(p, s, 0, d, 1); break;
        case 5: s->pc = d & 31; jumped = 1; break;
        case 6: s->isr = d; s->isr_n = n; break;
        case 7: s->exec_instr = d & 0xffff; s->exec_pending = 2; break;
      }
      // Refill ahead, as the hardware does when the threshold is reached.
      sm_autopull(s);
      break;
    }
    case 4: {
      u32 ifx = (arg >> 6) & 1, block = (arg >> 5) & 1;
      if (!(arg & 0x80)) {  // PUSH
        if (ifx && s->isr_n < sm_push_thresh(s)) break;
        if (s->rx_n >= sm_depth_rx(s)) {
          p->fdebug |= 1u << k;  // RXSTALL, blocking or not
          if (block) {
            stall = 1;
            break;
          }
        } else {
          s->rxf[(s->rx_h + s->rx_n++) & 7] = s->isr;
          sm_fifo_changed();
          pio_irq_changed();
        }
        s->isr = 0;
        s->isr_n = 0;
      } else {  // PULL
        // With autopull on, a PULL is a no-op while the OSR is full (3.5.4.2).
        if ((ifx || ((s->shiftctrl >> 17) & 1)) && s->osr_n < sm_pull_thresh(s)) break;
        if (!s->tx_n) {
          if (block) {
            p->fdebug |= 1u << (24 + k);  // TXSTALL
            stall = 1;
            break;
          }
          s->osr = s->x;
        } else {
          s->osr = s->txf[s->tx_h++ & 7];
          s->tx_n--;
          sm_fifo_changed();
          pio_irq_changed();
        }
        s->osr_n = 0;
      }
      break;
    }
    case 5: {  // MOV
      u32 dst = (arg >> 5) & 7, opn = (arg >> 3) & 3, src = arg & 7, d = 0;
      switch (src) {
        case 0: d = pio_in_pins((pinctrl >> 15) & 31); break;
        case 1: d = s->x; break;
        case 2: d = s->y; break;
        case 3: d = 0; break;
        case 5: {
          u32 lvl = (exec >> 4) & 1 ? s->rx_n : s->tx_n;
          d = lvl < (exec & 15) ? ~0u : 0;
          break;
        }
        case 6: d = s->isr; break;
        case 7: d = s->osr; break;
      }
      if (opn == 1) d = ~d;
      else if (opn == 2) d = rev32(d);
      switch (dst) {
        case 0: sm_write_pins(p, s, 0, d, 0); break;
        case 1: s->x = d; break;
        case 2: s->y = d; break;
        case 4: s->exec_instr = d & 0xffff; s->exec_pending = 2; break;
        case 5: s->pc = d & 31; jumped = 1; break;
        case 6: s->isr = d; s->isr_n = 0; break;
        case 7: s->osr = d; s->osr_n = 0; break;
      }
      break;
    }
    case 6: {  // IRQ
      u32 clr = (arg >> 6) & 1, wait = (arg >> 5) & 1, idx = arg & 31;
      u32 f = (idx & 0x10) ? ((idx + k) & 3) | (idx & 4) : idx & 7;
      if (s->irq_waiting) {
        if ((p->irq >> f) & 1) stall = 1;
        else s->irq_waiting = 0;
        break;
      }
      if (clr) p->irq &= ~(1u << f);
      else {
        p->irq |= 1u << f;
        if (wait) {
          s->irq_waiting = 1;
          stall = 1;
        }
      }
      pio_irq_changed();
      break;
    }
    case 7: {  // SET
      u32 dst = (arg >> 5) & 7, d = arg & 31;
      if (dst == 0) sm_write_pins(p, s, 1, d, 0);
      else if (dst == 1) s->x = d;
      else if (dst == 2) s->y = d;
      else if (dst == 4) sm_write_pins(p, s, 1, d, 1);
      break;
    }
  }
  if (op != 3) sm_autopull(s);
  if (p->dirty) {
    // Where an OUT or a SET wrote the side-set's pins too, the side-set wins (3.5.6).
    if (p->sticky) pio_hold_pins(p);
    if (side_n) pio_set_pins(p, (pinctrl >> 10) & 31, side_n, side, (exec >> 29) & 1);
    p->dirty = 0;
    if (p->quiet) taps_quiet(p->out);
    else pins_refresh_pio((int)(p - pio));
  }
  if (stall) {
    s->stalled = 1;
    return;
  }
  s->stalled = 0;
  p->forced &= ~(1u << k);
  // The instruction OUT or MOV EXEC handed over (2) runs next, in place of the program's; one from the
  // exec latch (1) is done.
  // An OUT or MOV that hands one over ignores its own delay (3.4.5, 3.4.8).
  if (s->exec_pending == 2) delay = 0;
  s->exec_pending = s->exec_pending == 2 ? 1 : 0;
  if (!jumped && !from_exec) s->pc = s->pc == ((exec >> 12) & 31) ? (exec >> 7) & 31 : (s->pc + 1) & 31;
  s->delay = delay;
}

// Whether a stalled state machine can only be woken from outside the block (a core,
// DMA or the circuit), so time can skip ahead while every one is like that.
static u32 sm_waits_outside(Pio *p, int k) {
  Sm *s = &p->sm[k];
  if (!s->stalled) return 0;
  u32 ins = s->exec_pending ? s->exec_instr : p->instr[s->pc & 31];
  u32 op = ins >> 13;
  // Waiting on an IRQ flag another state machine may set or clear can't skip.
  if (op == 6 || (op == 1 && ((ins >> 5) & 3) == 2)) return 0;
  // An OUT that stalled to refill the OSR goes on next cycle; one stalled on an empty TX FIFO waits.
  if (op == 3) return s->osr_n >= sm_pull_thresh(s) && !s->tx_n;
  return 1;
}

// The state machines that run: those enabled, and those holding a stalled SMx_INSTR instruction, which runs even
// on a disabled state machine (CTRL.SM_ENABLE).
static u32 pio_running_sms(Pio *p) { return (p->ctrl | p->forced) & 15; }

// Whether nothing but I2S taps follows the pins block `n` drives, and they're all outputs: then each change goes to
// the taps alone, and the pins are worked out again when something looks at them (pins_look).
static u32 pio_reads(void);
static u32 pio_quiet(int n) {
  u32 m = sel_mask[F_PIO0 + n];
  return m && !pio[n].sticky && m == tap_i2s && !(m & (seen_mask | io_irq_pins | pio_reads() | tap_serial)) &&
         !(m & (ov_out_inv | ov_out_lo | ov_out_hi)) && (pin_oe & m) == m && (pio[n].oe & m) == m;
}

// What a state machine does between words when it only shifts them out to taps (pio_quiet), as I2S does: JMP on
// nothing, X or Y, OUT to pins, SET X or Y, and delays, each with its side-set, one after another up to `tq_end`.
// It does what sm_step would, and stops at the first thing it doesn't know or that could wait.
static void sm_quick(Pio *p, int k, u64 tq_end, u32 d) {
  Sm *s = &p->sm[k];
  u32 pinctrl = s->pinctrl, exec = s->execctrl, shift = s->shiftctrl;
  if (s->exec_pending || p->forced || s->stalled || exec >> 29 & 3) return;
  u32 ss = pinctrl >> 29, dbits = 5 - (ss > 5 ? 5 : ss), dmask = (1u << dbits) - 1;
  u32 full = (shift >> 17) & 1 ? sm_pull_thresh(s) : ~0u;  // the OSR's count that has it refilled
  u64 tq = s->tq;
  while (tq <= tq_end) {
    if (s->osr_n >= full) break;
    if (s->delay) {
      // Nothing happens while it lasts.
      u64 left = (tq_end - tq) / d + 1;
      u32 n = left < s->delay ? (u32)left : s->delay;
      s->delay -= n;
      tq += (u64)n * d;
      continue;
    }
    u32 ins = p->instr[s->pc & 31], op = ins >> 13, what = (ins >> 5) & 7, arg = ins & 31, jump = 0;
    if (!((op == 0 && what < 6) || (op == 3 && !what) || (op == 7 && (what == 1 || what == 2)))) break;
    when = tq >> 8;
    if (ss) pio_set_pins(p, (pinctrl >> 10) & 31, ss, (ins >> 8 & 31) >> dbits, 0);
    if (op == 0) {
      switch (what) {
        case 0: jump = 1; break;
        case 1: jump = !s->x; break;
        case 2: jump = s->x != 0; s->x--; break;
        case 3: jump = !s->y; break;
        case 4: jump = s->y != 0; s->y--; break;
        case 5: jump = s->x != s->y; break;
      }
    } else if (op == 3) {
      u32 n = arg ? arg : 32, v;
      if ((shift >> 19) & 1) {
        v = n == 32 ? s->osr : s->osr & ((1u << n) - 1);
        s->osr = n == 32 ? 0 : s->osr >> n;
      } else {
        v = s->osr >> (32 - n);
        s->osr = n == 32 ? 0 : s->osr << n;
      }
      s->osr_n = s->osr_n + n > 32 ? 32 : s->osr_n + n;
      pio_set_pins(p, pinctrl & 31, (pinctrl >> 20) & 63, v, 0);
      if (s->osr_n >= full) sm_autopull(s);
    } else if (what == 1) s->x = arg;
    else s->y = arg;
    if (p->dirty) {
      p->dirty = 0;
      taps_quiet(p->out);
    }
    s->pc = jump ? arg : s->pc == ((exec >> 12) & 31) ? (exec >> 7) & 31 : (s->pc + 1) & 31;
    s->delay = (ins >> 8) & dmask;
    tq += d;
  }
  s->tq = tq;
}

static void pio_sync_block(int n, u64 t) {
  Pio *p = &pio[n];
  u32 en = pio_running_sms(p);
  if (!en) {
    p->t = t;
    return;
  }
  u64 tq_end = t << 8;
  p->quiet = pio_quiet(n);
  if (!(en & (en - 1))) {
    // One state machine on its own.
    int k = __builtin_ctz(en);
    Sm *s = &p->sm[k];
    u32 d = sm_div(s), looked = 0;
    while (s->tq <= tq_end) {
      if (looked && sm_waits_outside(p, k)) {
        s->tq += ((tq_end - s->tq) / d + 1) * d;
        break;
      }
      looked = 1;
      if (p->quiet) {
        sm_quick(p, k, tq_end, d);
        if (s->tq > tq_end) break;
      }
      when = s->tq >> 8;
      sm_step(p, k, when);
      s->tq += d;
    }
    p->quiet = 0;
    p->t = t;
    return;
  }
  // What a stalled state machine waits on may have changed since the last time it
  // was brought up to date, so each one looks again before time can skip ahead.
  u32 looked = 0;
  for (;;) {
    // The state machine whose clock comes first.
    int k = -1;
    u64 best = ~0ull;
    u32 all_outside = 1;
    for (int j = 0; j < 4; j++) {
      if (!((en >> j) & 1)) continue;
      Sm *s = &p->sm[j];
      if (s->tq < best) {
        best = s->tq;
        k = j;
      }
      if (!((looked >> j) & 1) || !sm_waits_outside(p, j)) all_outside = 0;
    }
    if (k < 0 || best > tq_end) break;
    if (all_outside) {
      // Nothing in the block can move till something outside does: skip to now.
      for (int j = 0; j < 4; j++) {
        if (!((en >> j) & 1)) continue;
        Sm *s = &p->sm[j];
        u32 d = sm_div(s);
        if (s->tq <= tq_end) s->tq += ((tq_end - s->tq) / d + 1) * d;
      }
      break;
    }
    Sm *s = &p->sm[k];
    looked |= 1u << k;
    when = s->tq >> 8;
    sm_step(p, k, when);
    s->tq += sm_div(s);
  }
  p->quiet = 0;
  p->t = t;
}

// Brings both blocks up to cycle `t`, each change at its own cycle.
static u32 pio_running;
static void pio_sync(u64 t) {
  if (pio_running || !(pio_running_sms(&pio[0]) | pio_running_sms(&pio[1]))) return;
  pio_running = 1;
  Core *saved_cur = cur, *saved_ev = ev_core;
  u64 saved_when = when;
  if (cur) ev_core = cur;
  cur = 0;
  if (pio_running_sms(&pio[0])) pio_sync_block(0, t);
  if (pio_running_sms(&pio[1])) pio_sync_block(1, t);
  ev_core = saved_ev;
  cur = saved_cur;
  when = saved_when;
  pio_running = 0;
}

// Before what the pins read changes: the state machines see the old levels up to now.
static void pio_before_input(void) { pio_sync(access_cycles()); }

// The pins PIO programs may read: what the instructions of a block could, with each running state machine's pins.
static u32 pio_ins_reads(u32 ins, Sm *s) {
  u32 op = ins >> 13, arg = ins & 0xff, base = (s->pinctrl >> 15) & 31;
  if (op == 0) return (arg >> 5) == 6 ? 1u << ((s->execctrl >> 24) & 31) : 0;  // JMP PIN
  if (op == 1) return (arg >> 5 & 3) == 0 ? 1u << (arg & 31) : (arg >> 5 & 3) == 1 ? 1u << ((base + (arg & 31)) & 31) : 0;  // WAIT
  if (op == 2 && !(arg >> 5)) {  // IN PINS
    u32 n = arg & 31, m = n ? (1u << n) - 1 : ~0u;
    return base ? m << base | m >> (32 - base) : m;
  }
  if (op == 3) return (arg >> 5) == 7 ? ~0u : 0;                     // OUT EXEC: any instruction at all
  if (op == 5) return (arg & 7) == 0 || (arg >> 5) == 4 ? ~0u : 0;  // MOV from PINS, MOV EXEC
  return 0;
}
static u32 pio_reads(void) {
  if (pio_reads_set) return pio_reads_mask;
  pio_reads_set = 1;
  pio_reads_mask = 0;
  for (int n = 0; n < 2; n++) {
    Pio *p = &pio[n];
    for (int k = 0; k < 4; k++) {
      if (!((pio_running_sms(p) >> k) & 1)) continue;
      Sm *s = &p->sm[k];
      for (int i = 0; i < 32; i++) pio_reads_mask |= pio_ins_reads(p->instr[i], s);
      if (s->exec_pending) pio_reads_mask |= pio_ins_reads(s->exec_instr, s);
    }
  }
  return pio_reads_mask;
}

static u32 pio_read(int n, u32 r) {
  Pio *p = &pio[n];
  if (r == 0x000) return p->ctrl & 15;
  if (r == 0x004) {
    u32 v = 0;
    for (int k = 0; k < 4; k++) {
      Sm *s = &p->sm[k];
      if (s->rx_n >= sm_depth_rx(s)) v |= 1u << k;
      if (!s->rx_n) v |= 1u << (8 + k);
      if (s->tx_n >= sm_depth_tx(s)) v |= 1u << (16 + k);
      if (!s->tx_n) v |= 1u << (24 + k);
    }
    return v;
  }
  if (r == 0x008) return p->fdebug;
  if (r == 0x00c) {
    u32 v = 0;
    for (int k = 0; k < 4; k++) v |= (p->sm[k].tx_n & 15) << (8 * k) | (p->sm[k].rx_n & 15) << (8 * k + 4);
    return v;
  }
  if (r >= 0x020 && r < 0x030) {
    Sm *s = &p->sm[(r - 0x020) >> 2];
    if (!s->rx_n) {
      if (!peeking) p->fdebug |= 1u << (8 + ((r - 0x020) >> 2));  // RXUNDER
      return 0;
    }
    u32 v = s->rxf[s->rx_h & 7];
    if (!peeking) {
      s->rx_h++;
      s->rx_n--;
      sm_fifo_changed();
      pio_irq_changed();
    }
    return v;
  }
  if (r == 0x030) return p->irq;
  if (r == 0x038) return p->input_bypass;
  if (r == 0x03c) return p->out;
  if (r == 0x040) return p->oe;
  if (r == 0x044) return 0x00200404;  // 32 instructions, 4 state machines, FIFOs 4 deep
  if (r >= 0x0c8 && r < 0x128) {
    Sm *s = &p->sm[(r - 0x0c8) / 0x18];
    switch ((r - 0x0c8) % 0x18) {
      case 0x00: return s->clkdiv;
      case 0x04: return s->execctrl | ((p->forced >> ((r - 0x0c8) / 0x18)) & 1) << 31;
      case 0x08: return s->shiftctrl;
      case 0x0c: return s->pc;
      case 0x10: return s->exec_pending ? s->exec_instr : p->instr[s->pc & 31];
      case 0x14: return s->pinctrl;
    }
  }
  if (r == 0x128) return pio_intr(p);
  if (r == 0x12c) return p->inte[0];
  if (r == 0x130) return p->intf[0];
  if (r == 0x134) return (pio_intr(p) & p->inte[0]) | p->intf[0];
  if (r == 0x138) return p->inte[1];
  if (r == 0x13c) return p->intf[1];
  if (r == 0x140) return (pio_intr(p) & p->inte[1]) | p->intf[1];
  return 0;
}

static void pio_write(int n, u32 r, u32 v) {
  Pio *p = &pio[n];
  u64 t = access_cycles();
  if (r == 0x000) {
    u32 was = p->ctrl & 15;
    for (int k = 0; k < 4; k++) {
      Sm *s = &p->sm[k];
      if ((v >> (4 + k)) & 1) {
        sm_restart(s);
        p->forced &= ~(1u << k);
      }
      if ((v >> (8 + k)) & 1) s->tq = t << 8;
      // Just enabled: its clock starts now.
      if (((v >> k) & 1) && !((was >> k) & 1) && s->tq < (t << 8)) s->tq = t << 8;
    }
    p->ctrl = v & 15;
  } else if (r == 0x008) {
    p->fdebug &= ~wr_v;
  } else if (r >= 0x010 && r < 0x020) {
    Sm *s = &p->sm[(r - 0x010) >> 2];
    if (s->tx_n < sm_depth_tx(s)) s->txf[(s->tx_h + s->tx_n++) & 7] = v;
    else p->fdebug |= 1u << (16 + ((r - 0x010) >> 2));  // TXOVER
  } else if (r == 0x030) {
    p->irq &= ~(wr_v & 0xff);
  } else if (r == 0x034) {
    p->irq |= v & 0xff;
  } else if (r == 0x038) {
    p->input_bypass = v;
  } else if (r >= 0x048 && r < 0x0c8) {
    p->instr[(r - 0x048) >> 2] = (u16)v;
  } else if (r >= 0x0c8 && r < 0x128) {
    int k = (int)(r - 0x0c8) / 0x18;
    Sm *s = &p->sm[k];
    switch ((r - 0x0c8) % 0x18) {
      case 0x00: s->clkdiv = v & 0xffffff00u; break;
      case 0x04:
        s->execctrl = v & 0x7fffff9fu;
        if (!(v & OUT_STICKY)) s->held[0] = s->held[1] = s->held_v[0] = s->held_v[1] = 0;
        p->sticky = 0;
        for (int j = 0; j < 4; j++) p->sticky |= p->sm[j].execctrl & (OUT_STICKY | INLINE_OUT_EN);
        break;
      case 0x08:
        // Joining the FIFOs or parting them empties both (the SDK's pio_sm_clear_fifos does it twice for that).
        if ((s->shiftctrl ^ v) >> 30) s->tx_n = s->rx_n = 0;
        s->shiftctrl = v & 0xffff0000u;
        break;
      case 0x10:
        // Run at once, delay ignored; one that stalls waits as the state machine's next.
        s->exec_instr = v & 0xffff;
        s->exec_pending = 1;
        {
          pio_sync(t);
          u32 d = s->delay;
          s->delay = 0;
          s->stalled = 0;
          // An IRQ WAIT it was stalled on is left behind by a jump, or replaced by another IRQ.
          u32 pc = s->pc, op = (v >> 13) & 7, waiting = s->irq_waiting;
          if (op == 6) s->irq_waiting = 0;
          sm_step(p, k, t);
          if (waiting && op != 6 && (op == 0 || s->pc != pc)) s->irq_waiting = 0;
          if (!s->stalled) s->delay = d;
          else {
            // Latched till it completes (EXEC_STALLED); a disabled state machine tries it from the next cycle.
            if (!((p->ctrl >> k) & 1) && !((p->forced >> k) & 1)) s->tq = (t + 1) << 8;
            p->forced |= 1u << k;
          }
        }
        break;
      case 0x14: s->pinctrl = v; break;
    }
  } else if (r == 0x12c) p->inte[0] = v & 0xfff;
  else if (r == 0x130) p->intf[0] = v & 0xfff;
  else if (r == 0x138) p->inte[1] = v & 0xfff;
  else if (r == 0x13c) p->intf[1] = v & 0xfff;
  if (r < 0x010 || (r >= 0x048 && r < 0x128)) {
    pio_reads_set = 0;
    pwm_followed();
  }
  pio_irq_changed();
  sm_fifo_changed();
}

// DMA's view: room in a TX FIFO, words in an RX FIFO.
static int pio_dreq(u32 treq) {
  Pio *p = &pio[(treq >> 3) & 1];
  Sm *s = &p->sm[treq & 3];
  return (treq & 4) ? s->rx_n > 0 : s->tx_n < sm_depth_tx(s);
}
