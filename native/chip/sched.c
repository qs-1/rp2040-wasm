// The scheduler, the pins (IO_BANK0, PADS, SIO's outputs), clocks, resets, the
// small system blocks, and the register map that sends each access to its block.

// ---------------------------------------------------------------- events

// Each block that does things by itself at set moments has one slot: the cycle of
// its next event, or never (~0).
enum { EV_TIMER, EV_WDOG, EV_RTC, EV_UART0, EV_UART1, EV_SPI0, EV_SPI1, EV_I2C0, EV_I2C1, EV_PWM, EV_ADC, EV_DMA, EV_USB, EV_N };
static u64 ev_at[EV_N];
static u64 ev_first = ~0ull;
// Where the stretch the cores are running now ends; an event sooner than that cuts it short.
static u64 slice_end = ~0ull;

static void timer_event(u64 t);
static void wdog_event(u64 t);
static void rtc_event(u64 t);
static void uart_event(int i, u64 t);
static void spi_wake(int i, u64 t);
static void i2c_event(int i, u64 t);
static void pwm_event(u64 t);
static void adc_event(u64 t);
static void dma_event(u64 t);
static void usb_event(u64 t);
static void pio_sync(u64 t);
static void pwm_followed(void);
static u32 pwm_any_on(void);

static void ev_refirst(void) {
  u64 m = ~0ull;
  for (int e = 0; e < EV_N; e++)
    if (ev_at[e] < m) m = ev_at[e];
  ev_first = m;
}

// The core whose access is being served, even while events run on its behalf.
static Core *ev_core;
static Core *serving(void) { return cur ? cur : ev_core; }

// Something is due at `t`: the cores stop there.
static void cut_slice(u64 t) {
  if (t < slice_end) slice_end = t;
  // The core making the access stops there too, if it hasn't got that far yet.
  Core *c = serving();
  if (c && t < c->limit) c->limit = t > c->cycles ? t : c->cycles;
}

static void ev_set(int e, u64 t) {
  ev_at[e] = t;
  ev_refirst();
  cut_slice(t);
}

static int in_events;
// Runs every event due by `t`, and brings the lazily run blocks (PIO) up to it.
static void events_run(u64 t) {
  if (in_events) return;
  in_events = 1;
  Core *saved = cur;
  u64 saved_when = when;
  if (cur) ev_core = cur;
  cur = 0;
  while (ev_first <= t) {
    int e = 0;
    for (int k = 1; k < EV_N; k++)
      if (ev_at[k] < ev_at[e]) e = k;
    u64 at = ev_at[e];
    ev_at[e] = ~0ull;
    ev_refirst();
    when = at;
    pio_sync(at);
    switch (e) {
      case EV_TIMER: timer_event(at); break;
      case EV_WDOG: wdog_event(at); break;
      case EV_RTC: rtc_event(at); break;
      case EV_UART0: uart_event(0, at); break;
      case EV_UART1: uart_event(1, at); break;
      case EV_SPI0: spi_wake(0, at); break;
      case EV_SPI1: spi_wake(1, at); break;
      case EV_I2C0: i2c_event(0, at); break;
      case EV_I2C1: i2c_event(1, at); break;
      case EV_PWM: pwm_event(at); break;
      case EV_ADC: adc_event(at); break;
      case EV_DMA: dma_event(at); break;
      case EV_USB: usb_event(at); break;
    }
  }
  when = t;
  pio_sync(t);
  when = saved_when;
  cur = saved;
  ev_core = 0;
  in_events = 0;
}

static u32 pio_watched(void);

// Before block `a` is looked at: everything that was to happen by now has. The timer, SPI, UART and I2C don't
// look at what PIO does between their events (their events bring it up to date first), so for them it's left
// till later, unless what PIO does on the pins is being watched, which has to stay in order.
static void periph_sync(u32 a) {
  u64 t = access_cycles();
  if (ev_first > t) {
    u32 blk = a & ~0x3fffu;
    if ((blk == 0x40054000u || (blk >= 0x40034000u && blk <= 0x40048000u)) && !pio_watched()) {
      if (blk == 0x4003c000u || blk == 0x40040000u) spi_upto(t);
      return;
    }
  }
  u64 saved = when;
  when = t;
  events_run(t);
  when = saved;
  spi_upto(t);
}

// ---------------------------------------------------------------- what the pins drive, as the host sees it

// Each change in what the pins the circuit sees drive (which pins changed, then all
// of them), with its cycle. Kind 2 is a change of pulls (a = pull-ups, b =
// pull-downs). Kinds 1 and 3 are words a tap (below) took off a bus, for a part that
// reads the bus whole instead of edge by edge: 1 a serial word (a = tap | bits << 8),
// 3 an I2S sample (a = tap | channel << 8 | bits << 16, b = its first 32 bits).
typedef struct {
  u32 t_lo, t_hi, mask, out, oe, kind, a, b;
} Rec;
#define REC_CAP 16384u
static Rec recs[REC_CAP];
static u32 rec_n;

// Pins whose changes the circuit sees, and of those, the ones it must see before
// the chip goes on.
static u32 seen_mask, stop_mask;
// Pins whose level the host gives (in_ext); the others read what the chip does to them.
static u32 ext_mask;
// Why the last run ended early.
enum { STOP_PINS = 1, STOP_FULL = 2, STOP_RESET = 4 };
static u32 stop_flags;

static void stop_now(u32 why) {
  stop_flags |= why;
  u64 t = access_cycles();
  if (t < slice_end) slice_end = t;
  Core *c = serving();
  if (c && c->limit > c->cycles) c->limit = c->cycles;
}

static void rec_push(u64 t, u32 mask, u32 out, u32 oe, u32 kind, u32 a, u32 b) {
  if (rec_n >= REC_CAP) return;
  // In time order: a block run lazily (PIO) can note a change from a little earlier.
  u32 i = rec_n++;
  while (i && ((u64)recs[i - 1].t_hi << 32 | recs[i - 1].t_lo) > t) {
    recs[i] = recs[i - 1];
    i--;
  }
  recs[i] = (Rec){(u32)t, (u32)(t >> 32), mask, out, oe, kind, a, b};
  // (Room left for what the ports' words on demand can still bring at once: SPI_AHEAD.)
  if (rec_n > REC_CAP - 4352) stop_now(STOP_FULL);
}

// ---------------------------------------------------------------- IO_BANK0 and PADS_BANK0

#define NPINS 30
#define PIN_MASK 0x3fffffffu
static u32 io_ctrl[NPINS];
static u32 pads[NPINS];
static u32 pads_volt, pads_swclk, pads_swd;
static u32 io_edge[4];  // latched edge bits, 4 per pin
static u32 io_inte[3][4], io_intf[3][4];  // proc 0, proc 1, dormant wake
static u32 io_irq_pins;                   // the pins any of those follow
static u32 io_irq_line[2];

// Pins switched to each function (FUNCSEL), and the overrides, as masks.
static u32 sel_mask[32];
static u32 ov_out_inv, ov_out_lo, ov_out_hi, ov_oe_inv, ov_oe_lo, ov_oe_hi, ov_in_inv, ov_in_lo, ov_in_hi;
static u32 pad_ie, pad_od, pad_pu, pad_pd;

// Levels the circuit has on the pins, and what the pads drive now.
static u32 in_ext, pin_out, pin_oe;

enum { F_SPI = 1, F_UART = 2, F_I2C = 3, F_PWM = 4, F_SIO = 5, F_PIO0 = 6, F_PIO1 = 7, F_CLOCK = 8, F_USB = 9, F_NULL = 31 };

static void io_masks(void) {
  memset(sel_mask, 0, sizeof sel_mask);
  ov_out_inv = ov_out_lo = ov_out_hi = ov_oe_inv = ov_oe_lo = ov_oe_hi = ov_in_inv = ov_in_lo = ov_in_hi = 0;
  pad_ie = pad_od = pad_pu = pad_pd = 0;
  for (int p = 0; p < NPINS; p++) {
    u32 c = io_ctrl[p], b = 1u << p;
    sel_mask[c & 31] |= b;
    u32 o = (c >> 8) & 3, e = (c >> 12) & 3, i = (c >> 16) & 3;
    if (o == 1) ov_out_inv |= b;
    if (o == 2) ov_out_lo |= b;
    if (o == 3) ov_out_hi |= b;
    if (e == 1) ov_oe_inv |= b;
    if (e == 2) ov_oe_lo |= b;
    if (e == 3) ov_oe_hi |= b;
    if (i == 1) ov_in_inv |= b;
    if (i == 2) ov_in_lo |= b;
    if (i == 3) ov_in_hi |= b;
    u32 pd = pads[p];
    if (pd & 0x40) pad_ie |= b;
    if (pd & 0x80) pad_od |= b;
    if (pd & 0x08) pad_pu |= b;
    if (pd & 0x04) pad_pd |= b;
  }
}

static void io_reset(void) {
  for (int p = 0; p < NPINS; p++) io_ctrl[p] = F_NULL;
  memset(io_edge, 0, sizeof io_edge);
  memset(io_inte, 0, sizeof io_inte);
  memset(io_intf, 0, sizeof io_intf);
  io_irq_pins = 0;
  io_masks();
}
static void pads_reset(void) {
  for (int p = 0; p < NPINS; p++) pads[p] = 0x56;
  pads_volt = 0;
  pads_swclk = 0xda;
  pads_swd = 0x5a;
  io_masks();
}

// Each function's outputs, from its block (serial.c, pwm_adc.c, pio.c).
static void spi_drive(u32 *out, u32 *oe);
static void uart_drive(u32 *out, u32 *oe);
static void i2c_drive(u32 *out, u32 *oe);
static void pwm_drive(u32 *out, u32 *oe);
static void pio_drive(int n, u32 *out, u32 *oe);
static void inputs_changed(u32 was, u32 now_in);
static void pio_before_input(void);

static u32 io_irq_of(int proc);

// What the pins read: the circuit's levels where the host gives them; elsewhere what
// the chip drives, or its pulls (both on keep the last level); then the pads and overrides.
static u32 spi_moving(void);
static u32 spi_whole_clocks(void);
static u32 spi_stale;  // a word on demand moved on and the pins aren't worked out since (serial.c)

static u32 inputs_now(void) {
  u32 own = ~ext_mask & PIN_MASK, flo = own & ~pin_oe;
  u32 lv_own = (pin_out & pin_oe & own) | (flo & pad_pu & ~pad_pd) | (flo & pad_pu & pad_pd & pin_in);
  u32 lv = ((in_ext & ext_mask) | lv_own) & pad_ie;
  lv = ((lv ^ ov_in_inv) & ~ov_in_lo) | ov_in_hi;
  return lv & PIN_MASK;
}

static void inputs_refresh(void) {
  spi_upto(access_cycles());
  if (inputs_now() == pin_in) return;
  pio_before_input();
  u32 lv = inputs_now();  // PIO may just have moved pins of its own
  if (lv == pin_in) return;
  u32 was = pin_in;
  pin_in = lv;
  // GPIO interrupts latch edges.
  u32 rise = lv & ~was, fall = was & ~lv;
  for (u32 m = rise | fall; m; m &= m - 1) {
    int p = __builtin_ctz(m);
    io_edge[p >> 3] |= ((rise >> p) & 1 ? 8u : 4u) << ((p & 7) * 4);
  }
  inputs_changed(was, lv);
  // Only the GPIO interrupt lines can have changed here.
  if (io_irq_of(0) != io_irq_line[0] || io_irq_of(1) != io_irq_line[1]) update_irqs();
}

// Before the pins are looked at: where SPI words and PWM have them now.
static void pins_look(void) {
  if (spi_stale || spi_moving() || (sel_mask[F_PWM] && pwm_any_on())) pins_refresh();
}

static u32 gpio_in(void) {
  u64 t = access_cycles();
  if (ev_first <= t) events_run(t);
  spi_upto(t);
  pins_look();
  return pin_in;
}

// ---------------------------------------------------------------- taps

// A tap reads a bus off the pins the chip drives, the way the part on the other end
// would, and notes each word it takes: a part that understands the bus can then be
// handed words instead of following every edge. Serial: a bit on each rising clock,
// words of 8, the count starting again while the select (if any) is high. I2S: a bit
// on each rising clock, a word for each channel, one bit after the word select.
enum { TAP_OFF, TAP_SERIAL, TAP_I2S };
#define NTAPS 4
typedef struct {
  u32 mode, clk, dat, sel;  // pins; sel 31 = none
  u32 last_clk, last_ws, acc, n, ch;
} Tap;
static Tap taps[NTAPS];
static u32 tap_pins;
static u32 tap_sels;  // the serial ones' selects
static u32 tap_serial, tap_i2s;  // all the pins of each kind

static u32 pin_level(u32 p) { return (((pin_out & pin_oe) | (pin_in & ~pin_oe)) >> p) & 1; }

// A rising clock of an I2S tap, with its select and data.
static void tap_i2s_clock(int i, Tap *k, u32 ws, u32 d) {
  // This bit is the last of the channel the select was on at the clock before.
  u32 ch = k->last_ws;
  k->last_ws = ws;
  if (ch != k->ch) {
    u32 n = k->n < 32 ? k->n : 32;
    if (n) rec_push(access_cycles(), 0, pin_out, pin_oe, 3, (u32)i | k->ch << 8 | n << 16, n < 32 ? k->acc << (32 - n) : k->acc);
    k->ch = ch;
    k->n = k->acc = 0;
  }
  if (k->n < 32) k->acc = k->acc << 1 | d;
  k->n++;
}

// A change on pins only I2S taps follow, all of them outputs now at `out` (pio_quiet).
static void taps_quiet(u32 out) {
  spi_stale = 1;
  for (int i = 0; i < NTAPS; i++) {
    Tap *k = &taps[i];
    if (k->mode != TAP_I2S) continue;
    u32 c = (out >> k->clk) & 1, was = k->last_clk;
    k->last_clk = c;
    if (c && !was) tap_i2s_clock(i, k, (out >> k->sel) & 1, (out >> k->dat) & 1);
  }
}

static void taps_edge(u32 diff) {
  u32 whole = spi_whole_clocks();
  for (int i = 0; i < NTAPS; i++) {
    Tap *k = &taps[i];
    if (!k->mode) continue;
    if (k->mode == TAP_SERIAL && k->sel < NPINS && pin_level(k->sel)) {
      k->n = 0;
      k->acc = 0;
    }
    if (!((diff >> k->clk) & 1)) continue;
    u32 c = pin_level(k->clk), was = k->last_clk;
    k->last_clk = c;
    if (!c || was || (k->mode == TAP_SERIAL && (whole >> k->clk) & 1)) continue;
    u32 d = pin_level(k->dat);
    if (k->mode == TAP_SERIAL) {
      // Data that changes together with the clock comes too late for this edge: the part reads what was there.
      d ^= (diff >> k->dat) & 1;
      if (k->sel < NPINS && pin_level(k->sel)) continue;
      k->acc = k->acc << 1 | d;
      if (++k->n == 8) {
        rec_push(access_cycles(), 0, pin_out, pin_oe, 1, (u32)i | 8u << 8, k->acc & 0xff);
        k->n = k->acc = 0;
      }
    } else tap_i2s_clock(i, k, pin_level(k->sel), d);
  }
}

static void taps_set(int i, u32 mode, u32 clk, u32 dat, u32 sel) {
  Tap *k = &taps[i];
  *k = (Tap){mode, clk, dat, sel, 0, 0, 0, 0, 0};
  k->last_clk = pin_level(clk);
  tap_pins = tap_sels = tap_serial = tap_i2s = 0;
  for (int j = 0; j < NTAPS; j++) {
    u32 s = taps[j].sel < NPINS ? 1u << taps[j].sel : 0, all = 1u << taps[j].clk | 1u << taps[j].dat | s;
    if (taps[j].mode == TAP_SERIAL) tap_sels |= s, tap_serial |= all;
    else if (taps[j].mode == TAP_I2S) tap_i2s |= all;
  }
  for (int j = 0; j < NTAPS; j++)
    if (taps[j].mode) tap_pins |= 1u << taps[j].clk | (taps[j].sel < NPINS ? 1u << taps[j].sel : 0);
}

// The tap on this clock and data pin, or -1.
static int tap_on(u32 clk, u32 dat) {
  for (int i = 0; i < NTAPS; i++)
    if (taps[i].mode == TAP_SERIAL && taps[i].clk == clk && taps[i].dat == dat) return i;
  return -1;
}

static void pins_put(u32 out, u32 oe) {
  u32 diff = ((out ^ pin_out) & (oe | pin_oe)) | (oe ^ pin_oe);
  // A pin let go of, or taken back, reads what the circuit makes of it: the circuit must see that first.
  u32 turned = (oe ^ pin_oe) & seen_mask;
  pin_out = out;
  pin_oe = oe;
  if (!diff) return;
  if (diff & seen_mask) rec_push(access_cycles(), diff, out, oe, 0, 0, 0);
  if ((diff & stop_mask) || turned) stop_now(STOP_PINS);
  if (diff & tap_pins) taps_edge(diff);
  inputs_refresh();
}

// What the pins drive, from what their functions do, through the pads and overrides.
INLINE u32 pins_out(u32 out) { return (((out ^ ov_out_inv) & ~ov_out_lo) | ov_out_hi) & PIN_MASK; }
INLINE u32 pins_oe(u32 oe) { return (((oe ^ ov_oe_inv) & ~ov_oe_lo) | ov_oe_hi) & ~pad_od & PIN_MASK; }

// PIO block `n` changed what it drives, and nothing else did.
static void pins_refresh_pio(int n) {
  spi_upto(access_cycles());
  u32 m = sel_mask[F_PIO0 + n], out = 0, oe = 0;
  pio_drive(n, &out, &oe);
  pins_put((pin_out & ~m) | (pins_out(out) & m), (pin_oe & ~m) | (pins_oe(oe) & m));
}

static void pins_work(u32 *pout, u32 *poe) {
  u32 fo[10] = {0}, fe[10] = {0};
  fo[F_SIO] = gpio_out;
  fe[F_SIO] = gpio_oe;
  if (sel_mask[F_SPI]) spi_drive(&fo[F_SPI], &fe[F_SPI]);
  if (sel_mask[F_UART]) uart_drive(&fo[F_UART], &fe[F_UART]);
  if (sel_mask[F_I2C]) i2c_drive(&fo[F_I2C], &fe[F_I2C]);
  if (sel_mask[F_PWM]) pwm_drive(&fo[F_PWM], &fe[F_PWM]);
  if (sel_mask[F_PIO0]) pio_drive(0, &fo[F_PIO0], &fe[F_PIO0]);
  if (sel_mask[F_PIO1]) pio_drive(1, &fo[F_PIO1], &fe[F_PIO1]);
  u32 out = 0, oe = 0;
  for (int f = 1; f < 8; f++) {
    out |= fo[f] & sel_mask[f];
    oe |= fe[f] & sel_mask[f];
  }
  *pout = pins_out(out);
  *poe = pins_oe(oe);
}

static void pins_refresh(void) {
  // SPI words under way have seen the pins as they were till now.
  spi_upto(access_cycles());
  spi_stale = 0;
  u32 out, oe;
  pins_work(&out, &oe);
  if ((out ^ pin_out) | (oe ^ pin_oe)) {
    // PIO saw them so too, and what it did till now came before this.
    pio_before_input();
    pins_work(&out, &oe);
  }
  pins_put(out, oe);
}

static u32 io_intr(int r) {
  // Level bits follow the pins; edge bits are latched.
  u32 v = io_edge[r];
  for (int k = 0; k < 8; k++) {
    int p = r * 8 + k;
    if (p >= NPINS) break;
    v |= ((pin_in >> p) & 1 ? 2u : 1u) << (k * 4);
  }
  return v;
}
static u32 io_irq_of(int proc) {
  for (int r = 0; r < 4; r++) {
    if (io_intf[proc][r]) return 1;
    if (io_inte[proc][r] && (io_intr(r) & io_inte[proc][r])) return 1;
  }
  return 0;
}

static u32 io_read(u32 r) {
  if (r < 0xf0) {
    int p = (int)(r >> 3);
    if (p >= NPINS) return 0;
    if (r & 4) return io_ctrl[p];
    u32 b = 1u << p, st = 0;
    if (pin_out & b) st |= 3u << 8;
    if (pin_oe & b) st |= 3u << 12;
    if (in_ext & b) st |= 1u << 17;
    if (pin_in & b) st |= 1u << 19;
    return st;
  }
  if (r < 0x100) return io_intr((int)(r - 0xf0) >> 2);
  if (r < 0x190) {
    int bank = (int)(r - 0x100) / 0x30, k = (int)((r - 0x100) % 0x30) >> 2;
    if (bank > 2) return 0;
    int reg = k & 3, kind = k >> 2;
    if (kind == 0) return io_inte[bank][reg];
    if (kind == 1) return io_intf[bank][reg];
    return (io_intr(reg) & io_inte[bank][reg]) | io_intf[bank][reg];
  }
  return 0;
}

static u32 wr_v;  // the value a write named, before an atomic alias was applied
static u32 wr_alias;

static void uart_look_cts(void);
static void io_write(u32 r, u32 v) {
  if (r < 0xf0) {
    int p = (int)(r >> 3);
    if (p >= NPINS || !(r & 4)) return;
    io_ctrl[p] = v & 0x3333331fu;
    io_masks();
    pins_refresh();
    inputs_refresh();
    uart_look_cts();
    pwm_followed();
    return;
  }
  if (r < 0x100) {
    // Write 1 to clear an edge.
    io_edge[(r - 0xf0) >> 2] &= ~(wr_v & 0xccccccccu);
  } else if (r < 0x190) {
    int bank = (int)(r - 0x100) / 0x30, k = (int)((r - 0x100) % 0x30) >> 2;
    if (bank > 2) return;
    if ((k >> 2) == 0) io_inte[bank][k & 3] = v;
    else if ((k >> 2) == 1) io_intf[bank][k & 3] = v;
    io_irq_pins = 0;
    for (int p = 0; p < NPINS; p++)
      for (int b = 0; b < 3; b++)
        if ((io_inte[b][p >> 3] >> ((p & 7) * 4)) & 15) io_irq_pins |= 1u << p;
    pwm_followed();
  }
  update_irqs();
}

static u32 pads_read(u32 r) {
  if (r == 0) return pads_volt;
  if (r >= 4 && r < 4 + 4 * NPINS) return pads[(r - 4) >> 2];
  if (r == 0x7c) return pads_swclk;
  if (r == 0x80) return pads_swd;
  return 0;
}
static void pads_write(u32 r, u32 v) {
  if (r == 0) pads_volt = v & 1;
  else if (r >= 4 && r < 4 + 4 * NPINS) pads[(r - 4) >> 2] = v & 0xff;
  else if (r == 0x7c) pads_swclk = v & 0xff;
  else if (r == 0x80) pads_swd = v & 0xff;
  u32 pu = pad_pu, pd = pad_pd;
  io_masks();
  // The circuit needs the pulls too: noted (kind 2: a = pull-ups, b = pull-downs) like an edge.
  u32 diff = (pu ^ pad_pu) | (pd ^ pad_pd);
  if (diff & seen_mask) {
    rec_push(access_cycles(), diff, pin_out, pin_oe, 2, pad_pu, pad_pd);
    // What a pin with nothing driving it reads depends on its pulls.
    stop_now(STOP_PINS);
  }
  pins_refresh();
  inputs_refresh();
}

// IO_QSPI: only the flash's chip select matters (the boot ROM and the SDK hold it
// low or high by overriding it), and what the BOOTSEL button does to it.
static u32 qspi_ctrl[6];
static u32 bootsel;
static void ssi_cs_changed(void);
static u32 qspi_in(void) {
  // SCLK low, SS high unless BOOTSEL is held (it pulls SS low), data lines pulled up.
  return 0x3c | (bootsel ? 0 : 2);
}

// ---------------------------------------------------------------- clocks

enum { CK_REF, CK_SYS, CK_PERI, CK_USB, CK_ADC, CK_RTC };
static u32 clk_hz[6];
#define XOSC_HZ 12000000u
#define ROSC_HZ 6500000u

static u32 clk_reg(u32 r) { return apb[(0x08000 + r) >> 2]; }

static u32 pll_hz(u32 base) {
  u32 cs = apb[base >> 2], pwr = apb[(base + 4) >> 2], fb = apb[(base + 8) >> 2], prim = apb[(base + 12) >> 2];
  u32 refdiv = cs & 0x3f, pd1 = (prim >> 16) & 7, pd2 = (prim >> 12) & 7;
  if (cs & 0x100) return XOSC_HZ / (refdiv ? refdiv : 1);  // bypassed
  if ((pwr & 0x21) || !refdiv || !fb || !pd1 || !pd2) return 0;
  return (u32)((u64)XOSC_HZ / refdiv * fb / (pd1 * pd2));
}

static u32 div_int(u32 hz, u32 div, u32 bits) {
  u32 n = div >> 8;
  if (!n) n = 1u << bits;
  return n ? hz / n : hz;
}
// A 24.8 divider; an integer part of 0 divides by 2^16 (datasheet, CLK_SYS_DIV).
static u32 div_frac(u32 hz, u32 div) {
  u64 d = div >> 8 ? div : (u64)1 << 24 | (div & 0xff);
  return (u32)(((u64)hz << 8) / d);
}

static u32 aux_hz(u32 sel, const u32 *srcs, u32 n) { return sel < n ? srcs[sel] : 0; }

static void uart_clocks(void);
static void clock_changed(void);

// CLK_SYS_RESUS: clk_sys is being run from clk_ref, and its interrupt.
static u32 clk_resussed, clk_resus_intr;
static u32 clk_ints(void) { return ((clk_resus_intr & clk_reg(0xbc)) | clk_reg(0xc0)) & 1; }

static void clocks_update(void) {
  u32 psys = pll_hz(0x28000), pusb = pll_hz(0x2c000);
  u32 ref_ctrl = clk_reg(0x30), sys_ctrl = clk_reg(0x3c);
  u32 ref_src = ref_ctrl & 3;
  u32 ref = ref_src == 0 ? ROSC_HZ : ref_src == 2 ? XOSC_HZ : (((ref_ctrl >> 5) & 3) == 0 ? pusb : 0);
  ref = div_int(ref, clk_reg(0x34) & 0x300, 2);
  u32 sys_aux[] = {psys, pusb, ROSC_HZ, XOSC_HZ, 0, 0};
  u32 sys = (sys_ctrl & 1) ? aux_hz((sys_ctrl >> 5) & 7, sys_aux, 6) : ref;
  sys = div_frac(sys, clk_reg(0x40));
  // With its source stopped, clk_sys stops; if it's to be resuscitated, it goes on from clk_ref till that's cleared.
  if (!sys && (clk_reg(0x78) & 0x100) && !clk_resussed) {
    clk_resussed = clk_resus_intr = 1;
    update_irqs();
  }
  if (clk_resussed) sys = ref;
  if (!sys) sys = ROSC_HZ;
  u32 peri_aux[] = {sys, psys, pusb, ROSC_HZ, XOSC_HZ, 0, 0};
  u32 pc = clk_reg(0x48);
  u32 peri = (pc & 0x800) ? aux_hz((pc >> 5) & 7, peri_aux, 7) : 0;
  u32 usb_aux[] = {pusb, psys, ROSC_HZ, XOSC_HZ, 0, 0};
  u32 uc = clk_reg(0x54), ac = clk_reg(0x60), rc = clk_reg(0x6c);
  u32 usb = (uc & 0x800) ? div_int(aux_hz((uc >> 5) & 7, usb_aux, 6), clk_reg(0x58) & 0x300, 2) : 0;
  u32 adc = (ac & 0x800) ? div_int(aux_hz((ac >> 5) & 7, usb_aux, 6), clk_reg(0x64) & 0x300, 2) : 0;
  u32 rtc = (rc & 0x800) ? div_frac(aux_hz((rc >> 5) & 7, usb_aux, 6), clk_reg(0x70)) : 0;
  clk_hz[CK_REF] = ref;
  clk_hz[CK_PERI] = peri;
  clk_hz[CK_USB] = usb;
  clk_hz[CK_ADC] = adc;
  clk_hz[CK_RTC] = rtc;
  if (sys != clk_sys_hz) {
    if (clk_sys_hz) rebase_time(access_cycles());
    else time_base_cycles = access_cycles();
    clk_sys_hz = sys;
    clock_changed();
  }
  clk_hz[CK_SYS] = sys;
  uart_clocks();
}

// Cycles of clk_sys in `n` cycles of another clock.
static u64 sys_cycles(u64 n, u32 hz) {
  if (!hz) return ~0ull >> 2;
  return (n * hz_eff() + hz - 1) / hz;
}

static u32 clocks_read(u32 r) {
  if (r == 0x38) return 1u << (clk_reg(0x30) & 3);
  if (r == 0x44) return 1u << (clk_reg(0x3c) & 1);
  if (r < 0x78 && r % 12 == 8) return 1;
  if (r == 0x98) return 0x11;  // FC0: done, passed
  if (r == 0x7c) return clk_resussed;
  if (r == 0xb8) return clk_resus_intr;
  if (r == 0xc4) return clk_ints();
  return clk_reg(r);
}

static void clocks_write(u32 r, u32 v) {
  apb[(0x08000 + r) >> 2] = v;
  if (r == 0x94) {
    // FC0_SRC: count the chosen clock at once.
    u32 hz = 0;
    switch (v & 0xff) {
      case 1: hz = pll_hz(0x28000); break;
      case 2: hz = pll_hz(0x2c000); break;
      case 3: case 4: hz = ROSC_HZ; break;
      case 5: hz = XOSC_HZ; break;
      case 8: hz = clk_hz[CK_REF]; break;
      case 9: hz = clk_hz[CK_SYS]; break;
      case 10: hz = clk_hz[CK_PERI]; break;
      case 11: hz = clk_hz[CK_USB]; break;
      case 12: hz = clk_hz[CK_ADC]; break;
      case 13: hz = clk_hz[CK_RTC]; break;
    }
    apb[(0x08000 + 0x9c) >> 2] = (hz / 1000) << 5;
  }
  // CLEAR, and FRCE.
  if (r == 0x78 && (v & 0x10000)) clk_resussed = clk_resus_intr = 0;
  if (r == 0x78 && (v & 0x1000)) clk_resussed = clk_resus_intr = 1;
  clocks_update();
  update_irqs();
}

static void clocks_reset(void) {
  clk_resussed = clk_resus_intr = 0;
  memset(&apb[0x08000 >> 2], 0, 0x100);
  for (u32 r = 0x04; r <= 0x28; r += 12) apb[(0x08000 + r) >> 2] = 0x100;  // CLK_GPOUT0_DIV to 3
  apb[(0x08000 + 0x88) >> 2] = 0x1ffffff;                                 // FC0_MAX_KHZ, DELAY and INTERVAL
  apb[(0x08000 + 0x8c) >> 2] = 1;
  apb[(0x08000 + 0x90) >> 2] = 8;
  apb[(0x08000 + 0xa0) >> 2] = apb[(0x08000 + 0xa8) >> 2] = 0xffffffff;  // WAKE_EN and SLEEP_EN
  apb[(0x08000 + 0xa4) >> 2] = apb[(0x08000 + 0xac) >> 2] = 0x7fff;
  apb[(0x08000 + 0x34) >> 2] = 0x100;
  apb[(0x08000 + 0x40) >> 2] = 0x100;
  apb[(0x08000 + 0x58) >> 2] = 0x100;
  apb[(0x08000 + 0x64) >> 2] = 0x100;
  apb[(0x08000 + 0x70) >> 2] = 0x100;
  apb[(0x08000 + 0x78) >> 2] = 0xff;
  for (u32 b = 0x28000; b <= 0x2c000; b += 0x4000) {
    apb[b >> 2] = 1;             // REFDIV 1
    apb[(b + 4) >> 2] = 0x2d;    // powered down
    apb[(b + 8) >> 2] = 0;
    apb[(b + 12) >> 2] = 0x77000;
  }
  clk_sys_hz = 0;
  clocks_update();
}

// ---------------------------------------------------------------- resets and power

static void peri_reset(int bit);
static void core_boot(Core *c, int id);

static void resets_write(u32 v) {
  u32 was = resets_reset;
  resets_reset = v & 0x01ffffff;
  for (u32 m = resets_reset & ~was; m; m &= m - 1) peri_reset(__builtin_ctz(m));
  // The timer counts from when it's let go.
  if (was & ~resets_reset & (1u << 21)) peri_reset(21);
}

static u32 rng_state = 0x1234567u;
static u32 rosc_bit(void) {
  rng_state ^= rng_state << 13;
  rng_state ^= rng_state >> 17;
  rng_state ^= rng_state << 5;
  return rng_state & 1;
}

// ---------------------------------------------------------------- the register map

static u32 peeking;  // reading for an atomic alias: no side effects

static u32 timer_read(u32 r);
static void timer_write(u32 r, u32 v);
static u32 wdog_read(u32 r);
static void wdog_write(u32 r, u32 v);
static u32 rtc_read(u32 r);
static void rtc_write(u32 r, u32 v);
static u32 uart_read(int n, u32 r);
static void uart_write(int n, u32 r, u32 v);
static u32 spi_read(int n, u32 r);
static void spi_write(int n, u32 r, u32 v);
static u32 i2c_read(int n, u32 r);
static void i2c_write(int n, u32 r, u32 v);
static u32 pwm_read(u32 r);
static void pwm_write(u32 r, u32 v);
static u32 adc_read(u32 r);
static void adc_write(u32 r, u32 v);
static u32 dma_read(u32 r);
static void dma_write(u32 r, u32 v);
static u32 pio_read(int n, u32 r);
static void pio_write(int n, u32 r, u32 v);
static u32 usb_read(u32 r);
static void usb_write(u32 r, u32 v);
static u32 xip_aux_read(u32 r);

static u32 periph_read_raw(u32 a) {
  if (a >= 0x50000000u) {
    if (a < 0x50001000u) return dma_read(a & 0xfff);
    if (a >= 0x50100000u && a < 0x50101000u) return ld32(usbram + (a & 0xffc));
    if ((a & 0xfffff000u) == 0x50110000u) return usb_read(a & 0xfff);
    if ((a & 0xfff00000u) == 0x50200000u || (a & 0xfff00000u) == 0x50300000u) return pio_read((a >> 20) & 1, a & 0xfff);
    if ((a & 0xfff00000u) == 0x50400000u) return xip_aux_read(a & 0xff);
    return 0;
  }
  u32 off = a - 0x40000000u;
  if (off >= 0x70000) return 0;
  u32 blk = off & ~0x3fffu, r = off & 0xfff;
  switch (blk) {
    case 0x00000:
      if (r == 0) return 0x20002927;  // CHIP_ID: RP2040 B2
      if (r == 4) return 2;           // PLATFORM: ASIC
      return 0;
    case 0x08000: return clocks_read(r);
    case 0x0c000:
      if (r == 0x0) return resets_reset;
      if (r == 0x8) return ~resets_reset & 0x01ffffff;
      break;
    case 0x10000:
      if (r == 0x4) return psm_frce_off;
      if (r == 0xc) return 0x1ffff;
      break;
    case 0x14000:
      pins_look();
      return io_read(r);
    case 0x18000:
      if (r < 0x30) return (r & 4) ? qspi_ctrl[r >> 3] : 0;
      return 0;
    case 0x1c000: return pads_read(r);
    case 0x24000:
      if (r == 0x04) return 0x80001000u;
      if (r == 0x1c) return 0;
      break;
    case 0x28000:
    case 0x2c000:
      // LOCK, while its oscillator is on (PD and VCOPD clear) and has something to multiply by.
      if (r == 0x0) return apb[off >> 2] | (!(apb[(off + 4) >> 2] & 0x21) && apb[(off + 8) >> 2] ? 1u << 31 : 0);
      break;
    case 0x34000: return uart_read(0, r);
    case 0x38000: return uart_read(1, r);
    case 0x3c000: return spi_read(0, r);
    case 0x40000: return spi_read(1, r);
    case 0x44000: return i2c_read(0, r);
    case 0x48000: return i2c_read(1, r);
    case 0x4c000: return adc_read(r);
    case 0x50000: return pwm_read(r);
    case 0x54000: return timer_read(r);
    case 0x58000: return wdog_read(r);
    case 0x5c000: return rtc_read(r);
    case 0x60000:
      if (r == 0x18) return 0x80001000u;
      if (r == 0x1c) return peeking ? 0 : rosc_bit();
      if (r == 0x20) return 0;
      break;
    case 0x30000:
      if (r == 4) return 1;  // BUS_PRIORITY_ACK
      break;
    case 0x64000:
      if (r == 0) return apb[off >> 2] | (1u << 12);  // ROK
      break;
    case 0x6c000:
      if (r == 0) return 1;  // TBMAN: an ASIC
      break;
  }
  return apb[(blk | r) >> 2];
}

static void periph_write_raw(u32 a, u32 v) {
  if (a >= 0x50000000u) {
    if (a < 0x50001000u) dma_write(a & 0xfff, v);
    else if (a >= 0x50100000u && a < 0x50101000u) {
      st32(usbram + (a & 0xffc), v);
      usb_ram_stored(a & 0xffc);
    }
    else if ((a & 0xfffff000u) == 0x50110000u) usb_write(a & 0xfff, v);
    else if ((a & 0xfff00000u) == 0x50200000u || (a & 0xfff00000u) == 0x50300000u) {
      pio_write((a >> 20) & 1, a & 0xfff, v);
      spi_settle();
    }
    return;
  }
  u32 off = a - 0x40000000u;
  if (off >= 0x70000) return;
  u32 blk = off & ~0x3fffu, r = off & 0xfff;
  switch (blk) {
    case 0x08000: clocks_write(r, v); return;
    case 0x0c000:
      if (r == 0) resets_write(v);
      else apb[off >> 2] = v;
      return;
    case 0x10000:
      if (r == 0x4) {
        u32 old = psm_frce_off;
        psm_frce_off = v & 0x1ffff;
        if ((old ^ psm_frce_off) & (1u << 16)) {
          if (psm_frce_off & (1u << 16)) cores[1].state = HALTED;
          else core_boot(&cores[1], 1);
        }
        return;
      }
      break;
    case 0x14000:
      io_write(r, v);
      spi_settle();
      return;
    case 0x18000:
      if (r < 0x30 && (r & 4)) {
        qspi_ctrl[r >> 3] = v;
        if (r == 0x0c) ssi_cs_changed();
      }
      return;
    case 0x1c000: pads_write(r, v); return;
    case 0x28000:
    case 0x2c000:
      apb[off >> 2] = v;
      clocks_update();
      return;
    case 0x34000: uart_write(0, r, v); return;
    case 0x38000: uart_write(1, r, v); return;
    case 0x3c000: spi_write(0, r, v); return;
    case 0x40000: spi_write(1, r, v); return;
    case 0x44000: i2c_write(0, r, v); return;
    case 0x48000: i2c_write(1, r, v); return;
    case 0x4c000: adc_write(r, v); return;
    case 0x50000: pwm_write(r, v); return;
    case 0x54000: timer_write(r, v); return;
    case 0x58000: wdog_write(r, v); return;
    case 0x5c000: rtc_write(r, v); return;
    case 0x30000:
      if (r >= 8 && !(r & 4)) v = 0;  // writing to a performance counter clears it; nothing is counted
      break;
    case 0x64000:
      if (r == 8) v = (apb[off >> 2] & ~(v & (1u << 24))) & 0x01110100;
      break;
  }
  apb[(blk | r) >> 2] = v;
}

static u32 periph_read(u32 a) {
  periph_sync(a);
  // USB's DPRAM has no aliases; elsewhere the alias bits only matter for writes.
  if (!(a >= 0x50100000u && a < 0x50101000u)) a &= ~0x3000u;
  u64 saved = when;
  when = access_cycles();
  u32 v = periph_read_raw(a);
  when = saved;
  return v;
}

static void periph_write(u32 a, u32 v) {
  periph_sync(a);
  u64 saved = when;
  when = access_cycles();
  u32 alias = (a >> 12) & 3;
  if (a >= 0x50100000u && a < 0x50101000u) alias = 0;
  wr_v = v;
  wr_alias = alias;
  if (alias) {
    // XOR, set and clear: read, change, write back.
    a &= ~0x3000u;
    peeking = 1;
    u32 cur_v = periph_read_raw(a);
    peeking = 0;
    if (alias == 1) cur_v ^= v;
    else if (alias == 2) cur_v |= v;
    else cur_v &= ~v;
    v = cur_v;
  }
  periph_write_raw(a, v);
  wr_alias = 0;
  when = saved;
  // (SPI says itself when DMA could move because of it.)
  if ((a & ~0x3fffu) != 0x4003c000u && (a & ~0x3fffu) != 0x40040000u) dma_kick();
}

// ---------------------------------------------------------------- interrupt lines

static u32 timer_irq(void);
static u32 uart_irq(int n);
static u32 spi_irq(int n);
static u32 i2c_irq(int n);
static u32 pwm_irq(void);
static u32 adc_irq(void);
static u32 dma_irq(int line);
static u32 pio_irq(int n, int line);
static u32 usb_irq(void);
static u32 rtc_irq(void);

static void cross_wake(void);
static u32 irq_common;
static void update_irqs(void) {
  u32 l = timer_irq();
  if (pwm_irq()) l |= 1u << 4;
  if (usb_irq()) l |= 1u << 5;
  if (pio_irq(0, 0)) l |= 1u << 7;
  if (pio_irq(0, 1)) l |= 1u << 8;
  if (pio_irq(1, 0)) l |= 1u << 9;
  if (pio_irq(1, 1)) l |= 1u << 10;
  if (dma_irq(0)) l |= 1u << 11;
  if (dma_irq(1)) l |= 1u << 12;
  if (clk_ints()) l |= 1u << 17;
  if (spi_irq(0)) l |= 1u << 18;
  if (spi_irq(1)) l |= 1u << 19;
  if (uart_irq(0)) l |= 1u << 20;
  if (uart_irq(1)) l |= 1u << 21;
  if (adc_irq()) l |= 1u << 22;
  if (i2c_irq(0)) l |= 1u << 23;
  if (i2c_irq(1)) l |= 1u << 24;
  if (rtc_irq()) l |= 1u << 25;
  irq_common = l;
  io_irq_line[0] = io_irq_of(0);
  io_irq_line[1] = io_irq_of(1);
  for (int i = 0; i < 2; i++) {
    // A line that rises pends its interrupt, even while its handler runs; one that stays high is looked at again
    // when that returns (irqs_in).
    Core *c = &cores[i];
    u32 was = c->lines;
    c->lines = core_lines(c);
    if (!(c->lines & ~was)) continue;
    irqs_pend(c, c->lines & ~was);
    c->check = 1;
  }
  cross_wake();
}

static u32 core_lines(Core *c) {
  u32 l = irq_common;
  if (io_irq_line[c->id]) l |= 1u << 13;
  // SIO_IRQ_PROC0 = 15, SIO_IRQ_PROC1 = 16: data waiting for this core, or an error
  if (fifo_count[c->id ^ 1] || fifo_err[c->id]) l |= 1u << (15 + c->id);
  return l;
}
