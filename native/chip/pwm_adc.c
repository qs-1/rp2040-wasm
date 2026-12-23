// PWM (eight slices of two channels) and the ADC.

// ---------------------------------------------------------------- PWM

// A slice's counter is worked out from where it was at `t0` (`k0` ticks into its
// count, as a real number), so it costs nothing while nobody looks. Events are only
// set for what matters: an edge on a pin the circuit watches, a wrap that
// interrupts, paces DMA, or brings in a new TOP or compare value.
typedef struct {
  u32 csr, div, cc, top;     // as written
  u32 cc_live, top_live;     // in use until the next wrap
  double k0;                 // ticks at t0; below 0 if it's past TOP (pwm_put)
  u64 t0;
  u32 gate;                  // level-gated (DIVMODE 1) and B is low: stopped
  u32 dreq;                  // wraps DMA hasn't been paced by yet
} Pwm;
static Pwm pwm[8];
static u32 pwm_inte, pwm_intf;
static u32 pwm_intr;

static double pwm_tick(Pwm *p) {
  u32 d = p->div & 0xfff;
  if (d < 16) d += 256 * 16;  // an integer part of 0 divides by 256
  return d / 16.0 * hz_eff() / (clk_hz[CK_SYS] ? clk_hz[CK_SYS] : hz_eff());
}
static u32 pwm_free(Pwm *p) { return ((p->csr >> 4) & 3) == 0 || (((p->csr >> 4) & 3) == 1 && !p->gate); }
static u32 pwm_on(Pwm *p) { return p->csr & 1; }
static u32 pwm_period(Pwm *p) {
  u32 top = p->top_live & 0xffff;
  return (p->csr & 2) ? 2 * (top + 1) : top + 1;  // phase-correct, it's at TOP and at 0 twice (4.5.2.6)
}

static double pwm_k(Pwm *p, u64 t) {
  if (!pwm_on(p) || !pwm_free(p) || t <= p->t0) return p->k0;
  // On the cycle a tick starts on, the sum can come out a hair below it.
  double k = p->k0 + (double)(t - p->t0) / pwm_tick(p), whole = __builtin_floor(k + 1e-6);
  return k < whole ? whole : k;
}

static u32 pwm_ctr_of(Pwm *p, double k) {
  if (k < 0) return (u32)(k + 65536);
  u32 per = pwm_period(p);
  u64 m = (u64)k % per;
  u32 top = p->top_live & 0xffff;
  if ((p->csr & 2) && m > top) return (u32)(2 * top + 1 - m);
  return (u32)m;
}

// Puts the counter at `ctr`. Past TOP it never meets it, so it counts on to 0xffff and then wraps.
static void pwm_put(Pwm *p, u32 ctr, u64 t) {
  p->k0 = ctr > (p->top_live & 0xffff) ? (double)ctr - 65536 : ctr;
  p->t0 = t;
}

// A slice that's stopped takes a new TOP at once, and its counter stays where it is.
static void pwm_retop(Pwm *p, u64 t) {
  if (p->top_live == p->top) return;
  u32 ctr = pwm_ctr_of(p, pwm_k(p, t));
  p->top_live = p->top;
  pwm_put(p, ctr, t);
}

// Brings the slice's position up to `t`; if it wrapped on the way, the new values come in and it says so.
static void pwm_rebase(Pwm *p, u64 t) {
  double k = pwm_k(p, t), per = pwm_period(p);
  u32 wrapped = k >= per || (k >= 0 && p->k0 < 0);
  p->k0 = k;
  p->t0 = t;
  if (!wrapped) return;
  p->k0 -= per * (u64)(p->k0 / per);
  p->cc_live = p->cc;
  p->top_live = p->top;
  pwm_intr |= 1u << (p - pwm);
  p->dreq++;
}

static void pwm_levels(Pwm *p, u64 t, u32 *a, u32 *b) {
  u32 ctr = pwm_ctr_of(p, pwm_k(p, t));
  u32 ca = p->cc_live & 0xffff, cb = p->cc_live >> 16;
  *a = (ctr < ca) ^ ((p->csr >> 2) & 1);
  *b = (ctr < cb) ^ ((p->csr >> 3) & 1);
  if (!pwm_on(p) && !(p->csr & 4)) *a = ctr < ca;
}

static void pwm_drive(u32 *out, u32 *oe) {
  u64 t = access_cycles();
  for (int p = 0; p < NPINS; p++) {
    if (!((sel_mask[F_PWM] >> p) & 1)) continue;
    Pwm *s = &pwm[(p >> 1) & 7];
    u32 a, b;
    pwm_levels(s, t, &a, &b);
    if (p & 1) {
      // B is an input when it counts or gates.
      if (((s->csr >> 4) & 3) == 0) *oe |= 1u << p;
      if (b) *out |= 1u << p;
    } else {
      *oe |= 1u << p;
      if (a) *out |= 1u << p;
    }
  }
}

// Whether slice `n`'s events matter, and which ticks within its count they're at.
static u32 pwm_watched(int n) {
  u32 pins = (3u << (2 * n)) | (3u << (2 * n + 16));
  return pins & sel_mask[F_PWM] & (seen_mask | io_irq_pins | pio_reads());
}

static u64 pwm_next(int n, u64 t) {
  Pwm *p = &pwm[n];
  if (!pwm_on(p) || !pwm_free(p)) return ~0ull;
  u32 per = pwm_period(p), top = p->top_live & 0xffff;
  u32 need_wrap = ((pwm_inte >> n) & 1) || p->cc != p->cc_live || p->top != p->top_live || dma_uses(24 + n);
  u32 edges = pwm_watched(n);
  if (!need_wrap && !edges) return ~0ull;
  double k = pwm_k(p, t);
  if (k < 0) {
    // Past TOP: the compares on the way to 0xffff, and then the wrap.
    u32 ctr = pwm_ctr_of(p, k), ca = p->cc_live & 0xffff, cb = p->cc_live >> 16, at = 65536;
    if (edges && ca > ctr) at = ca;
    if (edges && cb > ctr && cb < at) at = cb;
    double dt = ((double)at - 65536 - p->k0) * pwm_tick(p);
    u64 c = p->t0 + (u64)(dt > 0 ? dt + 0.999 : 0);
    return c > t ? c : t + 1;
  }
  u64 base = (u64)k - (u64)k % per, now_k = (u64)k;
  u64 best = ~0ull;
  u32 marks[5];
  int nm = 0;
  marks[nm++] = 0;
  if (edges) {
    u32 ca = p->cc_live & 0xffff, cb = p->cc_live >> 16;
    if (p->csr & 2) {
      if (ca && ca <= top) {
        marks[nm++] = ca;
        marks[nm++] = 2 * top + 2 - ca;
      }
      if (cb && cb <= top) {
        marks[nm++] = cb;
        marks[nm++] = 2 * top + 2 - cb;
      }
    } else {
      if (ca && ca <= top) marks[nm++] = ca;
      if (cb && cb <= top) marks[nm++] = cb;
    }
  }
  for (int i = 0; i < nm; i++) {
    u64 at = base + marks[i] % per;
    if (at <= now_k) at += per;
    if (at < best) best = at;
  }
  // The cycle that tick starts on.
  double dt = ((double)best - p->k0) * pwm_tick(p);
  u64 c = p->t0 + (u64)(dt > 0 ? dt + 0.999 : 0);
  return c > t ? c : t + 1;
}

static void pwm_schedule(u64 t) {
  u64 best = ~0ull;
  for (int n = 0; n < 8; n++) {
    u64 a = pwm_next(n, t);
    if (a < best) best = a;
  }
  ev_set(EV_PWM, best);
}

// What follows the pins may have changed: the circuit, an interrupt, a PIO program, or which pins are PWM's.
static void pwm_followed(void) {
  if (pwm_any_on()) pwm_schedule(access_cycles());
}

static void pwm_event(u64 t) {
  for (int n = 0; n < 8; n++) {
    Pwm *p = &pwm[n];
    if (pwm_on(p) && pwm_free(p)) pwm_rebase(p, t);
  }
  pins_refresh();
  update_irqs();
  dma_kick();
  pwm_schedule(t);
}

// Counting or gating by the B pin.
static void pwm_input(u64 t, u32 was, u32 now_in) {
  for (int n = 0; n < 8; n++) {
    Pwm *p = &pwm[n];
    u32 mode = (p->csr >> 4) & 3;
    if (!mode || !pwm_on(p)) continue;
    u32 pin_mask = (1u << (2 * n + 1)) | (1u << (2 * n + 17));
    u32 m = pin_mask & sel_mask[F_PWM];
    if (!m) continue;
    int pin = __builtin_ctz(m);
    u32 a = (was >> pin) & 1, b = (now_in >> pin) & 1;
    if (a == b) continue;
    if (mode == 1) {
      pwm_rebase(p, t);
      p->gate = !b;
    } else if ((mode == 2 && b) || (mode == 3 && !b)) {
      u32 d = p->div & 0xfff;
      if (d < 16) d += 256 * 16;
      p->k0 += 16.0 / d;
      pwm_rebase(p, t);
      pins_refresh();
    }
  }
  update_irqs();
  pwm_schedule(t);
}

static u32 pwm_irq(void) { return ((pwm_intr & pwm_inte) | pwm_intf) & 0xff; }

static u32 pwm_read(u32 r) {
  u64 t = access_cycles();
  if (r < 0xa0) {
    Pwm *p = &pwm[r / 0x14];
    switch (r % 0x14) {
      case 0x00: return p->csr & 0x3f;
      case 0x04: return p->div;
      case 0x08: return pwm_ctr_of(p, pwm_k(p, t));
      case 0x0c: return p->cc;
      case 0x10: return p->top;
    }
    return 0;
  }
  switch (r) {
    case 0xa0: {
      u32 en = 0;
      for (int n = 0; n < 8; n++) en |= (pwm[n].csr & 1) << n;
      return en;
    }
    case 0xa4:
    case 0xb0:
      // A wrap with nothing waiting on it sets INTR all the same: bring the slices up to now first.
      for (int n = 0; n < 8; n++)
        if (pwm_on(&pwm[n]) && pwm_free(&pwm[n])) pwm_rebase(&pwm[n], t);
      return r == 0xa4 ? pwm_intr : pwm_irq();
    case 0xa8: return pwm_inte;
    case 0xac: return pwm_intf;
  }
  return 0;
}

static void pwm_set_csr(int n, u32 v, u64 t) {
  Pwm *p = &pwm[n];
  pwm_rebase(p, t);
  // Phase advance and retard act on a running counter (4.5.2.6); they self-clear.
  if ((v & 1) && (v & 0x40)) p->k0 = p->k0 >= 1 || p->k0 < 0 ? p->k0 - 1 : p->k0 + pwm_period(p) - 1;  // PH_RET
  if ((v & 1) && (v & 0x80)) p->k0 += 1;                                                  // PH_ADV
  // Stopped, a slice takes new values at once.
  if (!(v & 1)) {
    p->cc_live = p->cc;
    pwm_retop(p, t);
  }
  // Going in or out of phase-correct mode, the counter stays where it is.
  u32 ctr = pwm_ctr_of(p, p->k0), turns = (p->csr ^ v) & 2;
  p->csr = v & 0x3f;
  if (turns) pwm_put(p, ctr, t);
}

static void pwm_write(u32 r, u32 v) {
  u64 t = access_cycles();
  if (r < 0xa0) {
    int n = (int)(r / 0x14);
    Pwm *p = &pwm[n];
    switch (r % 0x14) {
      case 0x00: pwm_set_csr(n, v, t); break;
      case 0x04:
        pwm_rebase(p, t);
        p->div = v & 0xfff;
        break;
      case 0x08:
        pwm_put(p, v & 0xffff, t);
        break;
      case 0x0c:
        pwm_rebase(p, t);  // a wrap it's past already brings in the old value, not this one
        p->cc = v;
        if (!pwm_on(p)) p->cc_live = v;
        break;
      case 0x10:
        pwm_rebase(p, t);
        p->top = v & 0xffff;
        if (!pwm_on(p)) pwm_retop(p, t);
        break;
    }
  } else {
    switch (r) {
      case 0xa0:
        for (int n = 0; n < 8; n++) pwm_set_csr(n, (pwm[n].csr & ~1u) | ((v >> n) & 1), t);
        break;
      case 0xa4: pwm_intr &= ~(wr_v & 0xff); break;
      case 0xa8: pwm_inte = v & 0xff; break;
      case 0xac: pwm_intf = v & 0xff; break;
    }
  }
  pins_refresh();
  update_irqs();
  pwm_schedule(t);
}

static void pwm_reset(void) {
  memset(pwm, 0, sizeof pwm);
  for (int n = 0; n < 8; n++) {
    pwm[n].div = 0x10;
    pwm[n].top = pwm[n].top_live = 0xffff;
  }
  pwm_intr = pwm_inte = pwm_intf = 0;
  ev_set(EV_PWM, ~0ull);
  pins_refresh();
}

// ---------------------------------------------------------------- ADC

// What's on each input, from the host: the voltage when it was given, where it's
// heading and how fast (1 / its time constant), so a capacitor still charging is
// read right at the moment of each conversion. Input 4 is the temperature sensor: 0.706 V at 27 °C (4.9.5).
static double adc_v0[5] = {0, 0, 0, 0, 0.706}, adc_vinf[5], adc_rate[5];
static u64 adc_at[5];
static double adc_vref = 3.3;

static u32 adc_cs, adc_result, adc_fcs, adc_div, adc_inte, adc_intf;
#define ADC_FIFO 8
static u16 adc_fifo[ADC_FIFO];
static u32 adc_fh, adc_fn;
// How many samples it takes for an interrupt or a DMA request (FCS.THRESH). None would be always; it's taken as one.
static u32 adc_thresh(void) { return (adc_fcs >> 24) & 15 ? (adc_fcs >> 24) & 15 : 1; }
static u64 adc_done_at = ~0ull;

static double fexp(double x) {
  // e^x for x <= 0 (and a little above): halve until small, a short series, square back.
  if (x < -700) return 0;
  int halvings = 0;
  while (x < -0.5 || x > 0.5) {
    x /= 2;
    halvings++;
  }
  double term = 1, sum = 1;
  for (int n = 1; n < 12; n++) {
    term *= x / n;
    sum += term;
  }
  while (halvings--) sum *= sum;
  return sum;
}

static double adc_volts(int ch, u64 t) {
  double dt = t > adc_at[ch] ? (double)(t - adc_at[ch]) / hz_eff() : 0;
  if (adc_rate[ch] <= 0 || dt <= 0) return adc_v0[ch];
  return adc_vinf[ch] + (adc_v0[ch] - adc_vinf[ch]) * fexp(-dt * adc_rate[ch]);
}

static u32 adc_raw(void) { return adc_fn >= adc_thresh(); }
static u32 adc_irq(void) { return ((adc_raw() & adc_inte) | adc_intf) & 1; }

// A conversion takes 96 cycles of clk_adc. Free-running (START_MANY), one is asked for each 1 + INT + FRAC/256 cycles,
// and not heeded while the last is still going on. `adc_due` is when the one under way is done, to a fraction of a
// cycle of clk_sys, so the rate stays right in the long run.
static double adc_due;
static void adc_start(double from) {
  double n = 96, hz = clk_hz[CK_ADC] ? clk_hz[CK_ADC] : 48000000;
  if ((adc_cs & 8) && adc_div >> 8) {
    double every = 1 + adc_div / 256.0;
    n = every * (every >= 96 ? 1 : (u32)((96 + every - 1.0 / 256) / every));
  }
  adc_due = from + n * hz_eff() / hz;
  adc_done_at = (u64)(adc_due + 0.5);
  ev_set(EV_ADC, adc_done_at);
}

static void adc_event(u64 t) {
  u32 ch = (adc_cs >> 12) & 7;
  double v = adc_volts((int)(ch < 5 ? ch : 4), t);
  double code = v / adc_vref * 4096;
  if (code < 0) code = 0;
  if (code > 4095) code = 4095;
  adc_result = (u32)code;
  if (adc_fcs & 1) {
    u32 val = (adc_fcs & 2) ? adc_result >> 4 : adc_result;
    if (adc_fn < ADC_FIFO) adc_fifo[(adc_fh + adc_fn++) % ADC_FIFO] = (u16)val;
    else adc_fcs |= 1u << 11;  // overflow
  }
  // Round robin: the next input in the mask.
  u32 rr = (adc_cs >> 16) & 31;
  if (rr) {
    for (u32 k = 1; k <= 5; k++) {
      u32 n = (ch + k) % 5;
      if ((rr >> n) & 1) {
        adc_cs = (adc_cs & ~(7u << 12)) | (n << 12);
        break;
      }
    }
  }
  adc_done_at = ~0ull;
  if ((adc_cs & 8) && (adc_cs & 1)) adc_start(adc_due);
  else ev_set(EV_ADC, ~0ull);
  update_irqs();
  dma_kick();
}

static u32 adc_read(u32 r) {
  switch (r) {
    case 0x00: return adc_cs | ((adc_cs & 1) && adc_done_at == ~0ull ? 1u << 8 : 0);  // READY
    case 0x04: return adc_result;
    case 0x08:
      return (adc_fcs & 0x0f000c0f) | (adc_fn ? 0 : 1u << 8) | (adc_fn >= ADC_FIFO ? 1u << 9 : 0) | (adc_fn << 16);
    case 0x0c: {
      if (!adc_fn) {
        if (!peeking) adc_fcs |= 1u << 10;  // underflow
        return 0;
      }
      u32 v = adc_fifo[adc_fh % ADC_FIFO];
      if (!peeking) {
        adc_fh++;
        adc_fn--;
        took();
        update_irqs();
      }
      return v;
    }
    case 0x10: return adc_div;
    case 0x14: return adc_raw();
    case 0x18: return adc_inte;
    case 0x1c: return adc_intf;
    case 0x20: return adc_irq();
  }
  return 0;
}

static void adc_write(u32 r, u32 v) {
  u64 t = access_cycles();
  switch (r) {
    case 0x00: {
      adc_cs = v & 0x1f700b;
      // Starting has no effect on a conversion that's under way.
      if ((v & 12) && adc_done_at == ~0ull) adc_start(t);
      if (!(v & 1)) {
        adc_done_at = ~0ull;
        ev_set(EV_ADC, ~0ull);
      }
      break;
    }
    case 0x08:
      adc_fcs = (adc_fcs & 0xc00) | (v & 0x0f00000f);
      adc_fcs &= ~(wr_v & 0xc00);  // write 1 to clear UNDER and OVER
      break;
    case 0x10: adc_div = v & 0xffffff; break;
    case 0x18: adc_inte = v & 1; break;
    case 0x1c: adc_intf = v & 1; break;
  }
  update_irqs();
  dma_kick();
}

static void adc_reset(void) {
  adc_cs = adc_result = adc_fcs = adc_div = adc_inte = adc_intf = 0;
  adc_fh = adc_fn = 0;
  adc_done_at = ~0ull;
  ev_set(EV_ADC, ~0ull);
}
