// The serial blocks: two UARTs (PL011), two SPI ports (PL022) and two I2C
// controllers (DW_apb_i2c). Each is timed bit by bit on its pins. An SPI port whose
// pins the circuit isn't watching sends each word whole, as one note for the parts
// on its bus, instead of edge by edge.

// Which pins each function can be on: a UART's TX, RX, CTS and RTS go round in
// fours, the UARTs alternating every four pins from GP0; SPI's RX, CSn, SCK and TX
// likewise, alternating every eight; I2C's SDA and SCL in pairs.
static u32 uart_role[2][4], spi_role[2][4], i2c_role[2][2];
static void serial_roles(void) {
  memset(uart_role, 0, sizeof uart_role);
  memset(spi_role, 0, sizeof spi_role);
  memset(i2c_role, 0, sizeof i2c_role);
  for (int p = 0; p < NPINS; p++) {
    uart_role[((p + 4) >> 3) & 1][p & 3] |= 1u << p;
    spi_role[(p >> 3) & 1][p & 3] |= 1u << p;
    i2c_role[(p >> 1) & 1][p & 1] |= 1u << p;
  }
}
// The level on the first pin switched to the function with that role, or `idle` if none is.
static u32 role_in(u32 mask, int func, u32 idle) {
  u32 m = mask & sel_mask[func];
  return m ? (pin_in >> __builtin_ctz(m)) & 1 : idle;
}

static void uart_tap(int i, u32 byte);
static u64 at_frac(u64 t0, double step, u32 k) { return t0 + (u64)(step * k + 0.5); }

// ---------------------------------------------------------------- UART

typedef struct {
  u32 cr, lcr, ibrd, fbrd, ifls, imsc, ris, dmacr, ilpr, rsr;
  u16 txf[32], rxf[32];
  u32 tx_h, tx_n, rx_h, rx_n;
  u32 rx_at, tx_at;  // whether the FIFOs are at the levels that interrupt (UARTIFLS)
  u32 cts;           // nUARTCTS, as last seen
  double div;        // the divisor in use: IBRD and FBRD when LCR_H was last written
  double bit;        // cycles a bit takes
  // sending: the frame's bits, start bit first
  u32 frame, frame_bits, k, line, sending;
  u64 t0;
  // receiving
  u32 receiving, rk, rval, rlast;
  u64 r0, rt_at;
} Uart;
static Uart uart[2];

static u32 uart_depth(Uart *u) { return (u->lcr & 0x10) ? 32 : 1; }
static u32 uart_wlen(Uart *u) { return 5 + ((u->lcr >> 5) & 3); }

static void uart_clocks(void) {
  for (int i = 0; i < 2; i++) {
    Uart *u = &uart[i];
    u->bit = (u->div > 0 && clk_hz[CK_PERI]) ? 16.0 * u->div * hz_eff() / clk_hz[CK_PERI] : 1e12;
  }
}

static u32 uart_rx_level(int i) {
  Uart *u = &uart[i];
  if (u->cr & 0x80) return u->line;  // loopback
  return role_in(uart_role[i][1], F_UART, 1);
}

static u32 uart_rts(Uart *u) { return u->cr & 0x4000 ? !u->rx_at : (u->cr >> 11) & 1; }  // RTSEN: while there's room

static void uart_flags(int i) {
  Uart *u = &uart[i];
  static const u32 thr[5] = {4, 8, 16, 24, 28};
  u32 fifo = u->lcr & 0x10;
  u32 rx_thr = fifo ? thr[((u->ifls >> 3) & 7) < 5 ? (u->ifls >> 3) & 7 : 2] : 1;
  u32 tx_thr = fifo ? thr[(u->ifls & 7) < 5 ? u->ifls & 7 : 2] : 0;
  u32 was = uart_irq(i), rts = uart_rts(u), rx_at = u->rx_n >= rx_thr, tx_at = u->tx_n <= tx_thr;
  // These interrupts come as a FIFO passes its level, not for as long as it's past it: with nothing sent yet, enabling
  // the transmit interrupt doesn't bring one (PL011's manual, UARTTXINTR).
  if (rx_at != u->rx_at) u->ris = rx_at ? u->ris | 0x10 : u->ris & ~0x10u;
  if (tx_at != u->tx_at) u->ris = tx_at ? u->ris | 0x20 : u->ris & ~0x20u;
  u->rx_at = rx_at;
  u->tx_at = tx_at;
  if (uart_rts(u) != rts) pins_refresh();
  if (uart_irq(i) != was) update_irqs();
  if (u->dmacr) dma_kick_dreq(20 + 2 * (u32)i, 21 + 2 * (u32)i);
}

static void uart_schedule(int i) {
  Uart *u = &uart[i];
  u64 t = ~0ull;
  if (u->sending) t = at_frac(u->t0, u->bit, u->k + 1);
  if (u->receiving) {
    u64 r = at_frac(u->r0, u->bit, 0) + (u64)(u->bit * (u->rk + 0.5) + 0.5);
    if (r < t) t = r;
  }
  if (u->rx_n && u->rt_at < t) t = u->rt_at;
  ev_set(EV_UART0 + i, t);
}

static void uart_input(int i, u64 t);
static void uart_start_tx(int i, u64 t) {
  Uart *u = &uart[i];
  if (u->sending || !u->tx_n || !(u->cr & 1) || !(u->cr & 0x100)) return;
  if ((u->cr & 0x8000) && u->cts) return;  // CTSEN: the other side isn't ready
  u32 d = u->txf[u->tx_h & 31];
  u->tx_h++;
  u->tx_n--;
  uart_tap(i, d);
  u32 w = uart_wlen(u), n = 0, f = 0;
  d &= (1u << w) - 1;
  f |= d << 1;  // start bit 0, then the data
  n = 1 + w;
  if (u->lcr & 2) {
    u32 par = __builtin_popcount(d) & 1;
    if (u->lcr & 0x80) par = (u->lcr & 4) ? 0 : 1;  // stick parity
    else if (!(u->lcr & 4)) par ^= 1;  // odd
    f |= par << n++;
  }
  u32 stops = (u->lcr & 8) ? 2 : 1;
  for (u32 s = 0; s < stops; s++) f |= 1u << n++;
  u->frame = f;
  u->frame_bits = n;
  u->k = 0;
  u->t0 = t;
  u->sending = 1;
  u->line = 0;
  pins_refresh();
  uart_flags(i);
  if (u->cr & 0x80) uart_input(i, t);  // loopback
}

static void uart_rx_push(int i, u32 v) {
  Uart *u = &uart[i];
  if (u->rx_n >= uart_depth(u)) {
    u->rsr |= 8;
    u->ris |= 1u << 10;  // overrun
    if (u->rx_n) u->rxf[(u->rx_h + u->rx_n - 1) & 31] |= 0x800;
    return;
  }
  u->rxf[(u->rx_h + u->rx_n++) & 31] = (u16)v;
  if (v & 0x100) u->ris |= 1u << 7;
  if (v & 0x200) u->ris |= 1u << 8;
  if (v & 0x400) u->ris |= 1u << 9;
}

static u32 uart_cts_level(int i) { return role_in(uart_role[i][2], F_UART, 0); }

static void uart_cts(int i, u64 t) {
  Uart *u = &uart[i];
  if (uart_cts_level(i) == u->cts) return;
  u->cts ^= 1;
  u->ris |= 2;
  update_irqs();
  uart_start_tx(i, t);
  uart_schedule(i);
}
// The pin CTS is on may be another one now.
static void uart_look_cts(void) {
  uart_cts(0, access_cycles());
  uart_cts(1, access_cycles());
}

static void uart_input(int i, u64 t) {
  Uart *u = &uart[i];
  uart_cts(i, t);
  u32 lv = uart_rx_level(i);
  if (!lv && u->rlast && !u->receiving && (u->cr & 1) && (u->cr & 0x200)) {
    u->receiving = 1;
    u->rk = 0;
    u->rval = 0;
    u->r0 = t;
    uart_schedule(i);
  }
  u->rlast = lv;
}

static void uart_event(int i, u64 t) {
  Uart *u = &uart[i];
  if (u->sending && t >= at_frac(u->t0, u->bit, u->k + 1)) {
    u->k++;
    if (u->k < u->frame_bits) {
      u->line = (u->frame >> u->k) & 1;
      pins_refresh();
    } else {
      u->sending = 0;
      u->line = 1;
      pins_refresh();
      uart_start_tx(i, t);
      uart_flags(i);
    }
    if (u->cr & 0x80) uart_input(i, t);
  }
  if (u->receiving && t >= u->r0 + (u64)(u->bit * (u->rk + 0.5) + 0.5)) {
    u32 lv = uart_rx_level(i), w = uart_wlen(u);
    u32 par_at = 1 + w, stop_at = par_at + ((u->lcr & 2) ? 1 : 0);
    if (u->rk == 0) {
      if (lv) u->receiving = 0;  // a glitch, not a start bit
    } else if (u->rk <= w) {
      u->rval |= lv << (u->rk - 1);
    } else if (u->rk == par_at && (u->lcr & 2)) {
      u32 par = __builtin_popcount(u->rval) & 1;
      if (u->lcr & 0x80) par = (u->lcr & 4) ? 0 : 1;
      else if (!(u->lcr & 4)) par ^= 1;
      if (par != lv) u->rval |= 0x200;
    } else if (u->rk == stop_at) {
      if (!lv) u->rval |= (u->rval & 0xff) ? 0x100 : 0x500;  // framing error, or a break
      uart_rx_push(i, u->rval);
      u->receiving = 0;
      u->rt_at = t + (u64)(u->bit * 32);
      uart_flags(i);
    }
    u->rk++;
  }
  if (u->rx_n && t >= u->rt_at && !u->receiving) {
    u->ris |= 1u << 6;  // receive timeout
    u->rt_at = ~0ull;
    update_irqs();
  }
  uart_schedule(i);
}

static u32 uart_irq(int n) { return uart[n].ris & uart[n].imsc & 0x7ff; }

static void uart_drive(u32 *out, u32 *oe) {
  for (int i = 0; i < 2; i++) {
    Uart *u = &uart[i];
    u32 tx = (u->lcr & 1) ? 0 : u->line;  // BRK holds it low
    if (tx) *out |= uart_role[i][0];
    if (!uart_rts(u)) *out |= uart_role[i][3];  // RTS is active low
    *oe |= uart_role[i][0] | uart_role[i][3];
  }
}

static void uart_reset(int i) {
  Uart *u = &uart[i];
  memset(u, 0, sizeof *u);
  u->cr = 0x300;
  u->ifls = 0x12;
  u->line = 1;
  u->rlast = 1;
  u->tx_at = 1;
  u->cts = uart_cts_level(i);
  u->rt_at = ~0ull;
  uart_clocks();
  ev_set(EV_UART0 + i, ~0ull);
  pins_refresh();
}

static u32 uart_read(int n, u32 r) {
  Uart *u = &uart[n];
  switch (r) {
    case 0x00: {
      if (!u->rx_n) return 0;
      u32 v = u->rxf[u->rx_h & 31];
      if (peeking) return v;
      u->rx_h++;
      u->rx_n--;
      took();
      u->rsr = (u->rsr & 8) | ((v >> 8) & 7);
      if (!u->rx_n) {
        u->ris &= ~(1u << 6);
        u->rt_at = ~0ull;
        update_irqs();
      }
      uart_flags(n);
      uart_schedule(n);
      return v;
    }
    case 0x04: return u->rsr;
    case 0x18: {
      u32 fr = 0;
      if (!u->tx_n) fr |= 0x80;
      if (u->rx_n >= uart_depth(u)) fr |= 0x40;
      if (u->tx_n >= uart_depth(u)) fr |= 0x20;
      if (!u->rx_n) fr |= 0x10;
      if (u->sending || u->tx_n) fr |= 0x08;
      if (!u->cts) fr |= 0x01;  // CTS asserted (low)
      return fr;
    }
    case 0x20: return u->ilpr;
    case 0x24: return u->ibrd;
    case 0x28: return u->fbrd;
    case 0x2c: return u->lcr;
    case 0x30: return u->cr;
    case 0x34: return u->ifls;
    case 0x38: return u->imsc;
    case 0x3c: return u->ris;
    case 0x40: return uart_irq(n);
    case 0x48: return u->dmacr;
    case 0xfe0: return 0x11;
    case 0xfe4: return 0x10;
    case 0xfe8: return 0x34;
    case 0xfec: return 0x00;
    case 0xff0: return 0x0d;
    case 0xff4: return 0xf0;
    case 0xff8: return 0x05;
    case 0xffc: return 0xb1;
  }
  return 0;
}

static void uart_write(int n, u32 r, u32 v) {
  Uart *u = &uart[n];
  u64 t = access_cycles();
  switch (r) {
    case 0x00:
      if (u->tx_n < uart_depth(u)) u->txf[(u->tx_h + u->tx_n++) & 31] = (u16)(v & 0xff);
      uart_flags(n);
      uart_start_tx(n, t);
      uart_flags(n);
      break;
    case 0x04: u->rsr = 0; break;
    case 0x20: u->ilpr = v & 0xff; break;
    case 0x24: u->ibrd = v & 0xffff; break;
    case 0x28: u->fbrd = v & 0x3f; break;
    case 0x2c:
      // This write is what puts the divisor to use, too (4.2.7.1).
      u->lcr = v & 0xff;
      u->div = u->ibrd + u->fbrd / 64.0;
      uart_clocks();
      pins_refresh();
      uart_flags(n);
      break;
    case 0x30:
      u->cr = v & 0xff87;
      if (u->cr & 0x200) u->rlast = uart_rx_level(n);
      pins_refresh();
      uart_start_tx(n, t);
      break;
    case 0x34: u->ifls = v & 0x3f; uart_flags(n); break;
    case 0x38: u->imsc = v & 0x7ff; update_irqs(); break;
    case 0x44: u->ris &= ~(wr_v & 0x7ff); update_irqs(); break;
    case 0x48: u->dmacr = v & 7; dma_kick(); break;
  }
  uart_schedule(n);
}

// ---------------------------------------------------------------- SPI

typedef struct {
  u32 cr0, cr1, cpsr, imsc, ris, dmacr;
  u16 txf[8], rxf[8];
  u32 tx_h, tx_n, rx_h, rx_n;
  // a word on its way: j counts half clock periods from t0
  u32 busy, word, in, n, j, whole;
  double half;
  u64 t0;
  u32 sck, tx, cs;
  // as a slave: the clock and select as last seen, and the bits so far
  u32 s_sck, s_cs, s_k, s_in, s_out;
} Spi;
static Spi spi[2];

static u32 spi_master(Spi *s) { return !(s->cr1 & 4); }
static u32 spi_bits(Spi *s) { return (s->cr0 & 15) + 1; }
static u32 spi_spo(Spi *s) { return (s->cr0 >> 6) & 1; }
static u32 spi_sph(Spi *s) { return (s->cr0 >> 7) & 1; }

static u32 spi_catching;  // going through words on demand, below: nothing waits on those
static int spi_fed[2] = {-1, -1};  // the DMA channel gone through along with them, or -1

static void spi_fill(int i, u32 v) {
  Spi *s = &spi[i];
  if (s->tx_n < 8) s->txf[(s->tx_h + s->tx_n++) & 7] = (u16)v;
}

static void spi_flags(int i) {
  Spi *s = &spi[i];
  if (spi_catching && spi_fed[i] >= 0)
    while (s->tx_n < 8 && dma_left(spi_fed[i]) > 1) dma_feed(spi_fed[i]);
  u32 was = spi_irq(i);
  s->ris = (s->ris & 3) | (s->rx_n >= 4 ? 4 : 0) | (s->tx_n <= 4 ? 8 : 0);
  if (s->rx_n && !s->busy && !s->tx_n) s->ris |= 2;  // receive timeout, near enough
  if (spi_catching) return;
  // The rest of the interrupt lines see to themselves.
  if (spi_irq(i) != was) update_irqs();
  // Its DMA requests only reach the DMA when they're on.
  if (s->dmacr && dma_on_spi(i)) dma_kick_dreq(16 + 2 * (u32)i, 17 + 2 * (u32)i);
}

static void spi_rx_push(int i, u32 v) {
  Spi *s = &spi[i];
  if (s->rx_n >= 8) {
    s->ris |= 1;  // overrun
    return;
  }
  s->rxf[(s->rx_h + s->rx_n++) & 7] = (u16)v;
}

static u32 spi_miso(int i) {
  Spi *s = &spi[i];
  if (s->cr1 & 1) return s->tx;  // loopback
  return role_in(spi_role[i][0], F_SPI, 0);
}

static u32 pio_reads(void);

static int spi_tap(int i);

// Whether a tap reads the port's clock but can't be handed its words: it takes bytes on the rising clock, which is
// what modes 0 and 3 send. In the others, or with its data on another pin, it has to go by the edges.
static u32 spi_tapped(int i) {
  Spi *s = &spi[i];
  if (!(spi_role[i][2] & sel_mask[F_SPI] & (tap_serial | tap_i2s))) return 0;
  return spi_tap(i) < 0 || ((s->cr0 >> 6) & 1) != ((s->cr0 >> 7) & 1) || (s->cr0 & 7) != 7;
}

// Whether anything follows the port's pins bit by bit: the circuit, a GPIO interrupt, a PIO program that reads them or
// such a tap. If nothing does, words go whole.
static u32 spi_watched(int i) {
  u32 pins = (spi_role[i][1] | spi_role[i][2] | spi_role[i][3]) & sel_mask[F_SPI];
  return (pins & (seen_mask | io_irq_pins | pio_reads())) || spi_tapped(i);
}

// Words on demand. While a port's words go whole, and neither an interrupt nor DMA waits on it, nothing happens at
// its moments that anything else could see, and each is known beforehand. So they aren't scheduler events, which
// stopped both cores twice a byte: they're gone through, in order and at their own cycles, when a register of the
// port is used, before a pin or what reads it changes, and when the cores stop.
// A DMA channel that only feeds the port from RAM is gone through with them, all but its last transfer, which is an
// event: that it's done is something others wait on. (It can then read RAM as late as the end of the cores' turn, as
// one core can the other's.)
static u64 spi_at[2] = {~0ull, ~0ull};
// The core that last wrote to the port. The cores take turns, so the other can be ahead of it: a word gone through
// up to there would be over, and its pins free to change, before this core got to it.
static Core *spi_user[2];

// How far port `i` can be gone through for something happening at `t`: to the core that uses it, if that's behind.
static u64 spi_reach(int i, u64 t) {
  // While DMA feeds it there's no end to its words to see before the event.
  if (spi_fed[i] >= 0) return t;
  Core *c = serving(), *u = spi_user[i];
  return c && u && c != u && u->cycles < t ? u->cycles : t;
}

static u32 spi_private(int i) {
  Spi *s = &spi[i];
  if (spi_catching) return spi_fed[i] < 0 || dma_left(spi_fed[i]) > 1;
  if (!s->whole || s->imsc || !spi_master(s)) return 0;
  // (The SDK leaves the DMA requests on; they matter only to a channel paced by them.)
  int k = s->dmacr ? dma_feeds_spi(i) : -1;
  return (k == -1 || (k >= 0 && (s->dmacr & 2))) && !spi_watched(i);
}

#define SPI_AHEAD 1000
// When the channel that feeds the port gets to its last transfer, the port's next moment being `t`, or a little before.
static u64 spi_fed_till(int i, u64 t) {
  Spi *s = &spi[i];
  // It moves one for each word that starts, once the FIFO is full.
  u32 free = 8 - s->tx_n, left = dma_left(spi_fed[i]) - 1, gap = spi_sph(s) ? 0 : (u32)at_frac(0, s->half, 2);
  if (left <= free) return t;
  left -= free + 1;
  // Not too far: each word is a note or two for the host, which has room for so many.
  if (left > SPI_AHEAD) left = SPI_AHEAD;
  return t + (s->busy ? gap : 0) + (u64)left * (at_frac(0, s->half, 2 * s->n) + gap);
}

// The port's next moment: on demand if it can be, or an event.
static void spi_next(int i, u64 t) {
  u32 priv = t != ~0ull && spi_private(i);
  spi_at[i] = priv ? t : ~0ull;
  spi_due = spi_at[0] < spi_at[1] ? spi_at[0] : spi_at[1];
  if (spi_catching && (priv || t == ~0ull)) return;
  spi_fed[i] = priv && (spi[i].dmacr & 2) ? dma_feeds_spi(i) : -1;
  u64 ev = !priv ? t : spi_fed[i] >= 0 ? spi_fed_till(i, t) : ~0ull;
  if (ev_at[EV_SPI0 + i] != ev) ev_set(EV_SPI0 + i, ev);
}

static int spi_sink(int i);
static void spi_event(int i, u64 t);

static double spi_half(Spi *s) {
  u32 cpsr = s->cpsr & 0xfe;
  double peri_per_bit = (double)(cpsr ? cpsr : 2) * (((s->cr0 >> 8) & 0xff) + 1);
  return peri_per_bit * hz_eff() / (clk_hz[CK_PERI] ? clk_hz[CK_PERI] : hz_eff()) / 2;
}

// A word for the part on the bus, at cycle `t`.
static void spi_give(int tap, u32 word, u32 n, u64 t) {
  for (u32 b = n; b >= 8; b -= 8) rec_push(t, 0, pin_out, pin_oe, 1, (u32)tap | 8u << 8, (word >> (b - 8)) & 0xff);
}

// The words of a port DMA feeds that end, with the next one started, by `till`: as spi_event and dma_feed would have
// them, one after another, with nothing else to look at in between.
static void spi_stream(int i, u64 till) {
  Spi *s = &spi[i];
  int k = spi_fed[i];
  u32 n = s->n, gap = spi_sph(s) ? 0 : (u32)at_frac(0, s->half, 2), len = (u32)at_frac(0, s->half, 2 * n);
  if (!s->busy || !s->whole || (s->cr1 & 3) != 2 || n != spi_bits(s) || s->half != spi_half(s)) return;
  u64 at = spi_at[i];
  if (at + gap > till || s->tx_n != 8 || dma_left(k) < 2) return;
  int tap = spi_sink(i);
  u32 in = spi_miso(i) ? (1u << n) - 1 : 0, word = s->word, last = word;
  do {
    spi_rx_push(i, in);
    last = word;
    word = s->txf[s->tx_h++ & 7];
    s->tx_n--;
    s->t0 = at + gap;
    if (tap >= 0) spi_give(tap, word, n, s->t0);
    dma_feed(k);
    at = s->t0 + len;
  } while (at + gap <= till && dma_left(k) > 1);
  s->word = word;
  s->tx = last & 1;
  s->in = 0;
  s->cs = 0;
  spi_stale = 1;
  spi_at[i] = at;
  spi_due = spi_at[0] < spi_at[1] ? spi_at[0] : spi_at[1];
  spi_flags(i);
}

static void spi_catchup(u64 t) {
  if (spi_catching) return;
  u64 reach[2] = {spi_reach(0, t), spi_reach(1, t)};
  spi_catching = 1;
  Core *saved_cur = cur, *saved_ev = ev_core;
  u64 saved_when = when;
  if (cur) ev_core = cur;
  cur = 0;
  for (;;) {
    int i = spi_at[1] < spi_at[0];
    if (spi_at[i] > reach[i]) i ^= 1;
    // (A select PIO drives can change between words.)
    if (spi_fed[i] >= 0 && !(tap_sels & (sel_mask[F_PIO0] | sel_mask[F_PIO1]))) {
      u64 o = spi_at[i ^ 1];
      spi_stream(i, o < reach[i] ? o : reach[i]);
    }
    u64 at = spi_at[i];
    if (at == ~0ull || at > reach[i]) break;
    spi_at[i] = ~0ull;
    spi_due = spi_at[i ^ 1];
    when = at;
    // A select PIO drives has to be where it is by then.
    if (tap_sels & (sel_mask[F_PIO0] | sel_mask[F_PIO1])) pio_sync(at);
    spi_event(i, at);
  }
  when = saved_when;
  cur = saved_cur;
  ev_core = saved_ev;
  spi_catching = 0;
}

// Once what watches the pins may have changed: a port something now waits on goes by events from here.
static void spi_settle(void) {
  for (int i = 0; i < 2; i++)
    if (spi_at[i] != ~0ull && (spi[i].dmacr || !spi_private(i))) spi_next(i, spi_at[i]);
}

// The port's event: its next moment, or with words on demand, the last transfer of the channel that feeds it.
static void spi_wake(int i, u64 t) {
  if (spi_at[i] == ~0ull) {
    spi_event(i, t);
    return;
  }
  spi_catchup(t);
  if (spi_at[i] != ~0ull) spi_next(i, spi_at[i]);
  dma_kick();
}

// The port drives its pins differently now. On demand, that waits till something looks at them.
static void spi_pins(int i) {
  if (spi_private(i)) spi_stale = 1;
  else pins_refresh();
}

// The tap on the port's clock and data out, if a part reads the bus whole, or -1.
static int spi_tap(int i) {
  u32 sck = spi_role[i][2] & sel_mask[F_SPI], tx = spi_role[i][3] & sel_mask[F_SPI];
  if (!sck || !tx) return -1;
  return tap_on(__builtin_ctz(sck), __builtin_ctz(tx));
}

// The tap that gets the port's words now, or -1. Mode 0 or 3 shifts on the rising edge, as the tap reads it; a word
// goes to the part only while its select is low (the port's own select is, while a word goes).
static int spi_sink(int i) {
  Spi *s = &spi[i];
  int k = spi_tap(i);
  if (k < 0 || spi_spo(s) != spi_sph(s)) return -1;
  u32 sel = taps[k].sel;
  u32 own = sel < NPINS && (spi_role[i][1] & sel_mask[F_SPI] & (1u << sel));
  return sel < NPINS && !own && pin_level(sel) ? -1 : k;
}

static void spi_start(int i, u64 t) {
  Spi *s = &spi[i];
  if (s->busy || !s->tx_n || !(s->cr1 & 2) || !spi_master(s)) return;
  s->word = s->txf[s->tx_h & 7];
  s->tx_h++;
  s->tx_n--;
  s->n = spi_bits(s);
  s->in = 0;
  s->j = 0;
  s->t0 = t;
  s->busy = 1;
  s->half = spi_half(s);
  s->whole = spi_private(i) || !spi_watched(i);
  s->cs = 0;
  if (s->whole) spi_next(i, at_frac(t, s->half, 2 * s->n));
  else {
    if (!spi_sph(s)) s->tx = (s->word >> (s->n - 1)) & 1;
    s->sck = spi_spo(s);
    spi_next(i, at_frac(t, s->half, 1));
  }
  spi_pins(i);
  if (s->whole) {
    int k = spi_sink(i);
    if (k >= 0) spi_give(k, s->word, s->n, t);
  }
  spi_flags(i);
}

static void spi_done(int i, u64 t) {
  Spi *s = &spi[i];
  spi_rx_push(i, s->in);
  s->busy = 0;
  s->sck = spi_spo(s);
  // With SPH 0 the select goes high between words; with SPH 1 it stays low while words follow.
  if (!s->tx_n || !spi_sph(s)) s->cs = 1;
  spi_pins(i);
  spi_next(i, ~0ull);
  if (s->tx_n) {
    if (spi_sph(s)) spi_start(i, t);
    else spi_next(i, at_frac(t, s->half, 2));  // a clock's gap with the select high
  }
  spi_flags(i);
}

static void spi_event(int i, u64 t) {
  Spi *s = &spi[i];
  if (!s->busy) {
    spi_start(i, t);
    return;
  }
  if (s->whole) {
    u32 b = spi_miso(i);
    s->in = b ? (1u << s->n) - 1 : 0;
    s->tx = s->word & 1;
    spi_done(i, t);
    return;
  }
  s->j++;
  u32 n = s->n, j = s->j, spo = spi_spo(s), sph = spi_sph(s);
  u32 bit = (j - 1) / 2;  // which bit, from the top
  if (j & 1) {
    s->sck = !spo;  // leading edge
    if (!sph) s->in = (s->in << 1) | spi_miso(i);
    else s->tx = (s->word >> (n - 1 - bit)) & 1;
  } else {
    s->sck = spo;  // trailing edge
    if (sph) s->in = (s->in << 1) | spi_miso(i);
    else if (bit + 1 < n) s->tx = (s->word >> (n - 2 - bit)) & 1;
  }
  pins_refresh();
  if (j >= 2 * n) spi_done(i, t);
  else spi_next(i, at_frac(s->t0, s->half, j + 1));
}

// As a slave, the clock and select come from outside.
static void spi_input(int i, u64 t) {
  (void)t;
  Spi *s = &spi[i];
  if (spi_master(s) || !(s->cr1 & 2)) return;
  u32 cs = role_in(spi_role[i][1], F_SPI, 1), sck = role_in(spi_role[i][2], F_SPI, spi_spo(s));
  u32 n = spi_bits(s), spo = spi_spo(s), sph = spi_sph(s);
  if (cs != s->s_cs) {
    s->s_cs = cs;
    if (!cs) {
      s->s_k = 0;
      s->s_in = 0;
      s->s_out = s->tx_n ? s->txf[s->tx_h & 7] : 0;
      if (s->tx_n) {
        s->tx_h++;
        s->tx_n--;
      }
      if (!sph) s->tx = (s->s_out >> (n - 1)) & 1;
    }
    pins_refresh();
    spi_flags(i);
  }
  if (sck != s->s_sck) {
    s->s_sck = sck;
    if (cs) return;
    int leading = sck != spo;
    if (leading == !sph) {
      s->s_in = (s->s_in << 1) | role_in(spi_role[i][3], F_SPI, 0);
      if (++s->s_k == n) {
        spi_rx_push(i, s->s_in);
        s->s_k = 0;
        s->s_in = 0;
        s->s_out = s->tx_n ? s->txf[s->tx_h & 7] : 0;
        if (s->tx_n) {
          s->tx_h++;
          s->tx_n--;
        }
        spi_flags(i);
      }
    } else {
      if (s->s_k < n) s->tx = (s->s_out >> (n - 1 - s->s_k)) & 1;
      pins_refresh();
    }
  }
}

static u32 spi_irq(int n) { return spi[n].ris & spi[n].imsc & 15; }

// Whether a word going whole is under way: its clock and data move with no event to say so, so whoever looks at
// the pins works them out for that moment.
static u32 spi_moving(void) { return (spi[0].busy && spi[0].whole) || (spi[1].busy && spi[1].whole); }

// Ports whose words go whole drive these clocks: their taps are handed the words (spi_start).
static u32 spi_whole_clocks(void) {
  return ((spi[0].whole ? spi_role[0][2] : 0) | (spi[1].whole ? spi_role[1][2] : 0)) & sel_mask[F_SPI];
}

// Where a word going whole is at cycle `t`: its clock and data, as going edge by edge would have them.
static void spi_level(const Spi *s, u64 t, u32 *sck, u32 *tx) {
  u32 j = t > s->t0 ? (u32)((double)(t - s->t0) / s->half) : 0;
  while (j && at_frac(s->t0, s->half, j) > t) j--;
  while (j < 2 * s->n && at_frac(s->t0, s->half, j + 1) <= t) j++;
  u32 spo = (s->cr0 >> 6) & 1, sph = (s->cr0 >> 7) & 1;
  *sck = spo ^ (j & 1);
  if (sph && !j) return;  // the last word's last bit, till the first edge
  u32 bit = (sph ? j - 1 : j) / 2;
  *tx = (s->word >> (bit < s->n ? s->n - 1 - bit : 0)) & 1;
}

static void spi_drive(u32 *out, u32 *oe) {
  for (int i = 0; i < 2; i++) {
    Spi *s = &spi[i];
    if (spi_master(s)) {
      u32 sck = s->busy ? s->sck : spi_spo(s), tx = s->tx;
      if (s->busy && s->whole) spi_level(s, access_cycles(), &sck, &tx);
      if (sck) *out |= spi_role[i][2];
      if (tx) *out |= spi_role[i][3];
      if (s->cs) *out |= spi_role[i][1];
      *oe |= spi_role[i][1] | spi_role[i][2] | spi_role[i][3];
    } else {
      // A slave drives its TX only while selected, and not if told not to (SOD).
      if (s->tx) *out |= spi_role[i][3];
      if ((s->cr1 & 2) && !s->s_cs && !(s->cr1 & 8)) *oe |= spi_role[i][3];
    }
  }
}

static void spi_reset(int i) {
  Spi *s = &spi[i];
  memset(s, 0, sizeof *s);
  s->cs = 1;
  s->s_cs = 1;
  s->ris = 8;  // the transmit FIFO is half empty or more
  spi_next(i, ~0ull);
  pins_refresh();
}

static u32 spi_sr(const Spi *s) {
  return (s->tx_n ? 0 : 1) | (s->tx_n < 8 ? 2 : 0) | (s->rx_n ? 4 : 0) | (s->rx_n >= 8 ? 8 : 0) | (s->busy || s->tx_n ? 16 : 0);
}

// The status register is most of what a program sending to a screen reads. Between the moments of words on demand
// nothing needs bringing up to date for it: true, with its value, if that's where `a` is being read.
static u32 spi_sr_now(u32 a, u32 *v) {
  if (a != 0x4003c00cu && a != 0x4004000cu) return 0;
  int i = a == 0x4004000cu;
  u64 t = access_cycles();
  if (spi_user[i] != cur || spi_at[i] == ~0ull || spi_at[i] <= t || ev_first <= t || pio_watched()) return 0;
  *v = spi_sr(&spi[i]);
  return 1;
}

static u32 spi_read(int n, u32 r) {
  Spi *s = &spi[n];
  switch (r) {
    case 0x00: return s->cr0;
    case 0x04: return s->cr1;
    case 0x08: {
      if (!s->rx_n) return 0;
      u32 v = s->rxf[s->rx_h & 7];
      if (peeking) return v;
      s->rx_h++;
      s->rx_n--;
      took();
      spi_flags(n);
      return v;
    }
    case 0x0c: return spi_sr(s);
    case 0x10: return s->cpsr;
    case 0x14: return s->imsc;
    case 0x18: return s->ris;
    case 0x1c: return spi_irq(n);
    case 0x24: return s->dmacr;
    case 0xfe0: return 0x22;
    case 0xfe4: return 0x10;
    case 0xfe8: return 0x34;
    case 0xfec: return 0x00;
    case 0xff0: return 0x0d;
    case 0xff4: return 0xf0;
    case 0xff8: return 0x05;
    case 0xffc: return 0xb1;
  }
  return 0;
}

static void spi_write(int n, u32 r, u32 v) {
  Spi *s = &spi[n];
  if (serving()) spi_user[n] = serving();
  u64 t = access_cycles();
  switch (r) {
    case 0x00:
      s->cr0 = v & 0xffff;
      if (!s->busy) s->sck = spi_spo(s);
      pins_refresh();
      break;
    case 0x04:
      s->cr1 = v & 15;
      pins_refresh();
      spi_start(n, t);
      break;
    case 0x08:
      if (s->tx_n < 8) s->txf[(s->tx_h + s->tx_n++) & 7] = (u16)v;
      spi_start(n, t);
      spi_flags(n);
      break;
    case 0x10: s->cpsr = v & 0xff; break;
    case 0x14: s->imsc = v & 15; update_irqs(); break;
    case 0x20: s->ris &= ~(wr_v & 3); update_irqs(); break;
    case 0x24: s->dmacr = v & 3; dma_kick(); break;
  }
  spi_settle();
}

// ---------------------------------------------------------------- I2C

enum {
  M_IDLE, M_START_A, M_START_B, M_BIT_SET, M_BIT_RISE, M_BIT_FALL, M_STOP_A, M_STOP_B, M_STOP_C,
  M_RESTART_A, M_RESTART_B, M_RESTART_C, M_RESTART_D, M_HOLD, M_ACK_WAIT, M_RX_FULL
};
// What an address byte is: a 7-bit address, the general call, a START byte, or a 10-bit address's first byte, its
// second, and its first again for a read.
enum { A_7BIT, A_CALL, A_SBYTE, A_10A, A_10B, A_10R };

typedef struct {
  u32 con, tar, sar, ss_h, ss_l, fs_h, fs_l, mask, raw, rx_tl, tx_tl, enable, sda_hold, abrt, dma_cr, dma_tdlr,
      dma_rdlr, sda_setup, ack_gc, spklen, nack_only;
  u16 txf[16];
  u16 rxf[16];
  u32 tx_h, tx_n, rx_h, rx_n;
  u32 abrt_hold;  // after an abort the TX FIFO stays flushed until TX_ABRT is cleared
  // master
  u32 st, byte, bit, reading, cmd, dir, active, ack, waiting_scl, busy_byte;
  u32 addr, again;     // the address byte (A_*) going out; the same command's next one, after a RESTART
  u32 first;           // the next byte received is the first after the address
  u32 scl, sda;  // what it drives: 1 lets the line go
  // slave
  u32 s_scl, s_sda, s_st, s_bits, s_byte, s_read, s_hold, s_out, s_rose, s_again, s_mine, s_10, s_full;
} I2c;
static I2c i2c[2];

// How long the clock is high and low (4.3.14.1).
static u32 i2c_hcnt(I2c *c) { return (((c->con >> 1) & 3) == 1 ? c->ss_h : c->fs_h) + c->spklen + 7; }
static u32 i2c_lcnt(I2c *c) { return (((c->con >> 1) & 3) == 1 ? c->ss_l : c->fs_l) + 1; }
static u32 i2c_scl_in(int i) { return role_in(i2c_role[i][1], F_I2C, 1); }
static u32 i2c_sda_in(int i) { return role_in(i2c_role[i][0], F_I2C, 1); }

static void i2c_flags(int i) {
  I2c *c = &i2c[i];
  c->raw &= ~0x14u;
  // With TX_EMPTY_CTRL, empty also means the last byte has finished going out.
  if (((c->enable & 1) || c->active) && c->tx_n <= c->tx_tl && (!(c->con & 0x100) || !c->busy_byte)) c->raw |= 0x10;
  if (c->rx_n > c->rx_tl) c->raw |= 0x04;
  update_irqs();
  dma_kick();
}

static void i2c_drive_lines(int i, u32 scl, u32 sda) {
  I2c *c = &i2c[i];
  if (c->scl == scl && c->sda == sda) return;
  c->scl = scl;
  c->sda = sda;
  pins_refresh();
}

static void i2c_at(int i, u64 t) { ev_set(EV_I2C0 + i, t); }

static void i2c_abort(int i, u32 why) {
  I2c *c = &i2c[i];
  c->abrt = why | (c->tx_n << 23);
  c->tx_n = 0;
  c->abrt_hold = 1;
  c->busy_byte = 0;
  c->raw |= 1u << 6;  // TX_ABRT
}

// The next command, if any; restart is whether it needs a repeated start first.
static int i2c_next_cmd(I2c *c, u32 *cmd) {
  if (!c->tx_n) return 0;
  *cmd = c->txf[c->tx_h & 15];
  c->tx_h++;
  c->tx_n--;
  return 1;
}

static void i2c_begin_byte(int i, u64 t, u32 byte, u32 reading) {
  I2c *c = &i2c[i];
  c->byte = byte;
  c->reading = reading;
  c->bit = 0;
  c->st = M_BIT_SET;
  i2c_at(i, t + (c->sda_hold & 0xffff));
}

static void i2c_received(I2c *c, u32 byte) {
  if (c->rx_n < 16) c->rxf[(c->rx_h + c->rx_n++) & 15] = (u16)((byte & 0xff) | (c->first << 11));  // FIRST_DATA_BYTE
  else c->raw |= 2;  // RX_OVER
  c->first = 0;
}

// After a byte's ninth clock: what comes next.
static void i2c_after_byte(int i, u64 t) {
  I2c *c = &i2c[i];
  u32 cmd;
  c->busy_byte = 0;
  if (c->cmd & 0x200) {  // STOP was asked for with this command
    c->st = M_STOP_A;
    i2c_at(i, t + (c->sda_hold & 0xffff));
    return;
  }
  if (!c->tx_n) {
    c->st = M_HOLD;  // hold the clock low until there's more to do
    i2c_flags(i);
    return;
  }
  u32 peek = c->txf[c->tx_h & 15];
  u32 read = (peek >> 8) & 1;
  if ((peek & 0x400) || read != c->dir) {
    c->st = c->con & 0x20 ? M_RESTART_A : M_STOP_A;  // IC_RESTART_EN
    i2c_at(i, t + (c->sda_hold & 0xffff));
    return;
  }
  i2c_next_cmd(c, &cmd);
  c->cmd = cmd;
  c->busy_byte = 1;
  i2c_flags(i);
  i2c_begin_byte(i, t, read ? 0 : cmd & 0xff, read);
}

static void i2c_send_address(int i, u64 t) {
  I2c *c = &i2c[i];
  u32 cmd;
  if (c->again) c->addr = c->again - 1;
  else {
    i2c_next_cmd(c, &cmd);
    c->cmd = cmd;
    c->dir = (cmd >> 8) & 1;
    c->busy_byte = 1;
    c->addr = c->tar & 0x800 ? (c->tar & 0x400 ? A_SBYTE : A_CALL) : c->con & 0x10 ? A_10A : A_7BIT;
    i2c_flags(i);
  }
  c->again = 0;
  c->st = M_BIT_SET;
  c->byte = c->addr == A_7BIT ? ((c->tar & 0x7f) << 1) | c->dir
            : c->addr == A_CALL ? 0
            : c->addr == A_SBYTE ? 1
            : 0xf0 | ((c->tar >> 7) & 6) | (c->addr == A_10R);
  c->reading = 0;
  c->bit = 0;
  c->ack = 2;  // 2: this is the address
  i2c_at(i, t + (c->sda_hold & 0xffff));
}

// The address byte's ninth clock is over: acknowledged or not, what now? Returns why to give up, or 0.
static u32 i2c_after_address(int i, u64 t, u32 nack) {
  I2c *c = &i2c[i];
  if (c->addr == A_SBYTE) {
    if (!nack) return 1u << 7;  // nothing should answer
    c->again = 1 + (c->con & 0x10 ? A_10A : A_7BIT);
  } else if (nack) {
    return c->addr == A_7BIT ? 1 : c->addr == A_CALL ? 1u << 4 : c->addr == A_10B ? 1u << 2 : 1u << 1;
  } else if (c->addr == A_10A) {
    c->addr = A_10B;
    i2c_begin_byte(i, t, c->tar & 0xff, 0);
    return 0;
  } else if (c->addr == A_10B && c->dir) {
    c->again = 1 + A_10R;
  }
  if (c->again) {
    c->st = M_RESTART_A;
    i2c_at(i, t + (c->sda_hold & 0xffff));
    return 0;
  }
  c->ack = 0;
  c->first = c->dir;
  i2c_begin_byte(i, t, c->dir ? 0 : c->cmd & 0xff, c->dir);
  return 0;
}

static void i2c_master_try(int i, u64 t) {
  I2c *c = &i2c[i];
  if (!(c->enable & 1) || !(c->con & 1) || c->abrt_hold) return;
  if (c->st == M_IDLE && c->tx_n) {
    if (c->enable & 4) return;  // TX_CMD_BLOCK
    u32 read = (c->txf[c->tx_h & 15] >> 8) & 1, restarts = (c->con >> 5) & 1, special = (c->tar >> 11) & 1;
    u32 why = special && !(c->tar & 0x400) ? (read ? 1u << 5 : 0)                     // a general call only writes
              : special && !restarts ? 1u << 9                                         // a START byte
              : (c->con & 0x10) && read && !restarts ? 1u << 10 : 0;                   // a 10-bit read
    if (why) {
      i2c_abort(i, why);
      return;
    }
    c->active = 1;
    c->raw |= 1u << 8;  // ACTIVITY
    c->again = 0;
    c->st = M_START_A;
    i2c_at(i, t);
  } else if (c->st == M_HOLD && c->tx_n) {
    i2c_after_byte(i, t);
  }
}

static void i2c_event(int i, u64 t) {
  I2c *c = &i2c[i];
  u32 h = i2c_hcnt(c), l = i2c_lcnt(c), hold = c->sda_hold & 0xffff;
  switch (c->st) {
    case M_START_A:
      i2c_drive_lines(i, 1, 0);
      c->raw |= 1u << 10;  // START_DET
      c->st = M_START_B;
      i2c_at(i, t + h);
      break;
    case M_START_B:
      i2c_drive_lines(i, 0, 0);
      i2c_send_address(i, t);
      break;
    case M_BIT_SET: {
      u32 v;
      if (c->bit < 8) v = c->reading ? 1 : (c->byte >> (7 - c->bit)) & 1;
      else v = c->reading ? c->ack : 1;  // our ACK when reading, else let the slave answer
      i2c_drive_lines(i, 0, v);
      c->st = M_BIT_RISE;
      i2c_at(i, t + (l > hold ? l - hold : 1));
      break;
    }
    case M_BIT_RISE:
      i2c_drive_lines(i, 1, c->sda);
      if (!i2c_scl_in(i)) {
        c->waiting_scl = 1;  // the slave is holding the clock low
        break;
      }
      c->st = M_BIT_FALL;
      i2c_at(i, t + h);
      break;
    case M_BIT_FALL: {
      u32 seen = i2c_sda_in(i);
      if (c->bit < 8 && c->reading) c->byte = (c->byte << 1) | seen;
      if (c->bit < 8 && !c->reading && c->sda && !seen) {  // another master is sending a 0 where this one's is a 1
        i2c_abort(i, 1u << 12);  // ARB_LOST
        c->st = M_IDLE;
        c->active = c->again = 0;
        i2c_drive_lines(i, 1, 1);
        i2c_flags(i);
        break;
      }
      u32 nack = c->bit == 8 && !c->reading && seen;
      i2c_drive_lines(i, 0, c->sda);
      if (c->bit < 8) {
        c->bit++;
        c->st = M_BIT_SET;
        if (c->bit == 8 && c->reading) {
          if (c->rx_n >= 16 && (c->con & 0x200)) {
            c->st = M_RX_FULL;  // RX_FIFO_FULL_HLD_CTRL: hold the clock till there's room
            break;
          }
        received:
          // Before our ACK: NACK the last byte before a stop or a restart.
          i2c_received(c, c->byte);
          u32 last = (c->cmd & 0x200) || (c->tx_n && ((c->txf[c->tx_h & 15] & 0x400) || !((c->txf[c->tx_h & 15] >> 8) & 1)));
          if (!(c->cmd & 0x200) && !c->tx_n) {
            c->st = M_ACK_WAIT;  // decided once the next command comes
            i2c_flags(i);
            break;
          }
          c->ack = last ? 1 : 0;
          i2c_flags(i);
        }
        i2c_at(i, t + hold);
        break;
      }
      // The ninth clock is over.
      u32 addressing = c->ack == 2;
      u32 why = addressing ? i2c_after_address(i, t, nack) : nack ? 8 : 0;
      if (why) {
        i2c_abort(i, why);  // address or data not acknowledged
        c->cmd |= 0x200;
        c->st = M_STOP_A;
        i2c_at(i, t + hold);
        i2c_flags(i);
        break;
      }
      if (!addressing) i2c_after_byte(i, t);
      break;
    }
    case M_RX_FULL:
      c->st = M_BIT_SET;
      goto received;
    case M_STOP_A:
      i2c_drive_lines(i, 0, 0);
      c->st = M_STOP_B;
      i2c_at(i, t + l);
      break;
    case M_STOP_B:
      i2c_drive_lines(i, 1, 0);
      if (!i2c_scl_in(i)) {
        c->waiting_scl = 1;
        break;
      }
      c->st = M_STOP_C;
      i2c_at(i, t + h);
      break;
    case M_STOP_C:
      i2c_drive_lines(i, 1, 1);
      c->raw |= 1u << 9;  // STOP_DET
      c->active = 0;
      c->st = M_IDLE;
      i2c_flags(i);
      i2c_master_try(i, t + l);
      break;
    case M_RESTART_A:
      i2c_drive_lines(i, 0, 1);
      c->st = M_RESTART_B;
      i2c_at(i, t + l);
      break;
    case M_RESTART_B:
      i2c_drive_lines(i, 1, 1);
      if (!i2c_scl_in(i)) {
        c->waiting_scl = 1;
        break;
      }
      c->st = M_RESTART_C;
      i2c_at(i, t + h);
      break;
    case M_RESTART_C:
      i2c_drive_lines(i, 1, 0);
      c->raw |= 1u << 12;  // RESTART_DET
      c->st = M_RESTART_D;
      i2c_at(i, t + h);
      break;
    case M_RESTART_D:
      i2c_drive_lines(i, 0, 0);
      i2c_send_address(i, t);
      break;
  }
}

// Slave: follow the lines as another master drives them. S_SKIP: not for this one; S_ENOUGH: the master has read all it wants.
enum { S_IDLE, S_ADDR, S_ADDR2, S_WRITE, S_READ, S_SKIP, S_ENOUGH };

// A byte has come in: keep it and acknowledge it, or neither (IC_SLV_DATA_NACK_ONLY).
static void i2c_slave_take(int i) {
  I2c *c = &i2c[i];
  if (!c->nack_only) i2c_received(c, c->s_byte);
  i2c_drive_lines(i, c->scl, c->nack_only);
  i2c_drive_lines(i, 1, c->nack_only);
  i2c_flags(i);
}

// The address that came in: is it this slave's?
static void i2c_slave_address(int i) {
  I2c *c = &i2c[i];
  u32 first = c->s_byte & 0xff, mine;
  c->first = 1;
  if (c->s_st == S_ADDR2) {
    mine = first == (c->sar & 0xff);
    c->s_10 = mine;
    c->s_st = mine ? S_WRITE : S_SKIP;
  } else if (first == 0 && c->ack_gc) {
    mine = 1;
    c->raw |= 1u << 11;  // GEN_CALL
    c->s_st = S_WRITE;
  } else if (c->con & 8) {  // a 10-bit address: its first byte, or that again for a read
    mine = (first & 0xfe) == (0xf0 | ((c->sar >> 7) & 6)) && (!(first & 1) || c->s_10);
    c->s_st = !mine ? S_SKIP : first & 1 ? S_READ : S_ADDR2;
  } else {
    mine = first >> 1 == (c->sar & 0x7f);
    c->s_st = !mine ? S_SKIP : first & 1 ? S_READ : S_WRITE;
  }
  if (!mine) return;
  if (first || c->s_st != S_WRITE) c->s_mine = 1;
  if (c->s_again) c->raw |= 1u << 12;  // RESTART_DET
  c->s_again = 0;
  if (c->s_st == S_READ && c->tx_n) i2c_abort(i, 1u << 13);  // SLVFLUSH_TXFIFO: left from the last time
  i2c_drive_lines(i, 1, 0);  // ACK
  i2c_flags(i);
}

static void i2c_slave_input(int i, u64 t) {
  I2c *c = &i2c[i];
  u32 scl = i2c_scl_in(i), sda = i2c_sda_in(i);
  u32 was_scl = c->s_scl, was_sda = c->s_sda;
  c->s_scl = scl;
  c->s_sda = sda;
  if (!(c->enable & 1) || (c->con & 0x40)) return;  // disabled, or slave mode off
  if (scl && was_scl && sda != was_sda && c->st == M_IDLE) {
    if (!sda) {  // START or repeated START
      c->raw |= 1u << 10;
      if (c->s_st == S_IDLE) c->s_10 = 0;
      c->s_again = c->s_mine;
      c->s_st = S_ADDR;
      c->s_bits = 0;
      c->s_byte = 0;
      c->s_rose = 0;
    } else {  // STOP
      if (c->s_st != S_IDLE && (c->s_mine || !(c->con & 0x80))) c->raw |= 1u << 9;  // STOP_DET_IFADDRESSED
      c->s_st = S_IDLE;
      c->s_mine = 0;
    }
    i2c_drive_lines(i, 1, 1);
    i2c_flags(i);
    return;
  }
  if (c->s_st == S_IDLE || c->s_st == S_SKIP || c->s_st == S_ENOUGH) return;
  if (scl && !was_scl) {
    c->s_rose = 1;
    // Rising clock: read the bit.
    if (c->s_bits < 8) {
      if (c->s_st != S_READ) c->s_byte = (c->s_byte << 1) | sda;
    } else if (c->s_st == S_READ && c->s_read && sda) {
      c->s_st = S_ENOUGH;  // the master NACKed: it has all it wants
      c->raw |= 1u << 7;  // RX_DONE
      i2c_flags(i);
    }
  } else if (!scl && was_scl && c->s_rose) {
    // Falling clock (after a bit, not the start's): the next bit, or the ACK.
    c->s_rose = 0;
    c->s_bits++;
    if (c->s_bits == 8) {
      if (c->s_st == S_ADDR || c->s_st == S_ADDR2) {
        c->s_read = 0;
        i2c_slave_address(i);
      } else if (c->s_st == S_WRITE) {
        if (c->rx_n >= 16 && (c->con & 0x200)) {
          c->s_full = 1;  // RX_FIFO_FULL_HLD_CTRL: hold the clock till there's room
          i2c_drive_lines(i, 0, 1);
          return;
        }
        i2c_slave_take(i);
      } else {
        c->s_read = 1;
        i2c_drive_lines(i, 1, 1);  // let the master ACK
      }
    } else if (c->s_bits == 9) {
      c->s_bits = 0;
      c->s_byte = 0;
      if (c->s_st == S_READ) {
        if (!c->tx_n) {
          c->raw |= 1u << 5;  // RD_REQ: hold the clock till there's a byte
          c->s_hold = 1;
          i2c_drive_lines(i, 0, 1);
          i2c_flags(i);
          return;
        }
        u32 cmd;
        i2c_next_cmd(c, &cmd);
        c->s_out = cmd & 0xff;
        i2c_drive_lines(i, 1, (c->s_out >> 7) & 1);
        i2c_flags(i);
      } else {
        i2c_drive_lines(i, 1, 1);
      }
    } else if (c->s_st == S_READ) {
      i2c_drive_lines(i, 1, (c->s_out >> (7 - c->s_bits)) & 1);
    }
  }
  (void)t;
}

// There's a byte to send, or room for one again: let the clock go.
static void i2c_slave_feed(int i) {
  I2c *c = &i2c[i];
  if (c->s_full && c->rx_n < 16) {
    c->s_full = 0;
    i2c_slave_take(i);
  }
  if (!c->s_hold || !c->tx_n) return;
  u32 cmd;
  i2c_next_cmd(c, &cmd);
  c->s_out = cmd & 0xff;
  c->s_hold = 0;
  // The data first, then the clock: SDA moving while the clock is high would be a start or a stop.
  i2c_drive_lines(i, 0, (c->s_out >> 7) & 1);
  i2c_drive_lines(i, 1, c->sda);
  i2c_flags(i);
}

static void i2c_input(int i, u64 t) {
  I2c *c = &i2c[i];
  if (c->waiting_scl && i2c_scl_in(i)) {
    c->waiting_scl = 0;
    i2c_event(i, t);
  }
  if (!(c->con & 1) || c->st == M_IDLE) i2c_slave_input(i, t);
}

static u32 i2c_irq(int n) { return i2c[n].raw & i2c[n].mask & 0x1fff; }

static void i2c_drive(u32 *out, u32 *oe) {
  (void)out;
  for (int i = 0; i < 2; i++) {
    // Open drain: it only ever pulls low.
    if (!i2c[i].sda) *oe |= i2c_role[i][0];
    if (!i2c[i].scl) *oe |= i2c_role[i][1];
  }
}

static void i2c_reset(int i) {
  I2c *c = &i2c[i];
  memset(c, 0, sizeof *c);
  c->con = 0x65;
  c->tar = 0x55;
  c->sar = 0x55;
  c->ss_h = 0x28;
  c->ss_l = 0x2f;
  c->fs_h = 0x06;
  c->fs_l = 0x0d;
  c->mask = 0x8ff;
  c->sda_hold = 1;
  c->sda_setup = 0x64;
  c->ack_gc = 1;
  c->spklen = 7;
  c->scl = c->sda = 1;
  c->s_scl = c->s_sda = 1;
  ev_set(EV_I2C0 + i, ~0ull);
  pins_refresh();
}

static u32 i2c_status(I2c *c) {
  return (c->active || c->s_st != S_IDLE ? 1 : 0) | (c->tx_n < 16 ? 2 : 0) | (c->tx_n ? 0 : 4) | (c->rx_n ? 8 : 0) |
         (c->rx_n >= 16 ? 16 : 0) | (c->active ? 32 : 0) | (c->s_st != S_IDLE ? 64 : 0);
}

static u32 i2c_clear(I2c *c, u32 bits) {
  if (peeking) return (c->raw & bits) ? 1 : 0;
  u32 was = c->raw & bits;
  c->raw &= ~bits;
  if (was) took();
  return was ? 1 : 0;
}

static u32 i2c_read(int n, u32 r) {
  I2c *c = &i2c[n];
  u32 v = 0;
  switch (r) {
    case 0x00: return c->con;
    case 0x04: return c->tar;
    case 0x08: return c->sar;
    case 0x10:
      if (!c->rx_n) {
        if (!peeking) c->raw |= 1;  // RX_UNDER
        return 0;
      }
      v = c->rxf[c->rx_h & 15];
      if (!peeking) {
        c->rx_h++;
        c->rx_n--;
        took();
        i2c_flags(n);
        if (c->st == M_RX_FULL) i2c_event(n, access_cycles());
        i2c_slave_feed(n);
      }
      return v;
    case 0x14: return c->ss_h;
    case 0x18: return c->ss_l;
    case 0x1c: return c->fs_h;
    case 0x20: return c->fs_l;
    case 0x2c: return i2c_irq(n);
    case 0x30: return c->mask;
    case 0x34: return c->raw;
    case 0x38: return c->rx_tl;
    case 0x3c: return c->tx_tl;
    case 0x40:
      v = i2c_clear(c, 0x1feb);
      if (!peeking) {
        c->abrt = 0;
        c->abrt_hold = 0;
      }
      break;
    case 0x44: v = i2c_clear(c, 1); break;
    case 0x48: v = i2c_clear(c, 2); break;
    case 0x4c: v = i2c_clear(c, 8); break;
    case 0x50: v = i2c_clear(c, 0x20); break;
    case 0x54:
      v = i2c_clear(c, 0x40);
      if (!peeking) {
        c->abrt = 0;
        c->abrt_hold = 0;
      }
      break;
    case 0x58: v = i2c_clear(c, 0x80); break;
    case 0x5c: v = i2c_clear(c, 0x100); break;
    case 0x60: v = i2c_clear(c, 0x200); break;
    case 0x64: v = i2c_clear(c, 0x400); break;
    case 0x68: v = i2c_clear(c, 0x800); break;
    case 0xa8: v = i2c_clear(c, 0x1000); break;
    case 0x6c: return c->enable;
    case 0x70: return i2c_status(c);
    case 0x74: return c->tx_n;
    case 0x78: return c->rx_n;
    case 0x7c: return c->sda_hold;
    case 0x80: return c->abrt;
    case 0x84: return c->nack_only;
    case 0x88: return c->dma_cr;
    case 0x8c: return c->dma_tdlr;
    case 0x90: return c->dma_rdlr;
    case 0x94: return c->sda_setup;
    case 0x98: return c->ack_gc;
    case 0x9c: return (c->enable & 1) | c->active;
    case 0xa0: return c->spklen;
    case 0xf4: return 0x000f0fee;
    case 0xf8: return 0x3230312a;
    case 0xfc: return 0x44570140;
    default: return 0;
  }
  update_irqs();
  return v;
}

static void i2c_write(int n, u32 r, u32 v) {
  I2c *c = &i2c[n];
  u64 t = access_cycles();
  // These can be written only while it's disabled.
  if ((c->enable & 1) && (r == 0 || r == 0x08 || (r >= 0x14 && r <= 0x20) || r == 0x84 || r == 0xa0)) return;
  switch (r) {
    case 0x00: c->con = v & 0x7ff; break;
    case 0x04: c->tar = v & 0xfff; break;
    case 0x08: c->sar = v & 0x3ff; break;
    case 0x10:
      if (c->abrt_hold || !(c->enable & 1)) break;  // flushed until TX_ABRT is cleared, and while it's disabled
      if (c->tx_n >= 16) {
        c->raw |= 8;  // TX_OVER
        break;
      }
      c->txf[(c->tx_h + c->tx_n++) & 15] = (u16)(v & 0x7ff);
      i2c_flags(n);
      if (c->st == M_ACK_WAIT) {
        u32 peek = c->txf[c->tx_h & 15];
        c->ack = ((peek & 0x400) || !((peek >> 8) & 1)) ? 1 : 0;
        c->st = M_BIT_SET;
        i2c_at(n, t);
      } else {
        i2c_master_try(n, t);
        i2c_slave_feed(n);
      }
      break;
    case 0x14: c->ss_h = (v & 0xffff) < 6 ? 6 : v & 0xffff; break;
    case 0x18: c->ss_l = (v & 0xffff) < 8 ? 8 : v & 0xffff; break;
    case 0x1c: c->fs_h = (v & 0xffff) < 6 ? 6 : v & 0xffff; break;
    case 0x20: c->fs_l = (v & 0xffff) < 8 ? 8 : v & 0xffff; break;
    case 0x30: c->mask = v & 0x1fff; break;
    case 0x38: c->rx_tl = v & 0xff; break;
    case 0x3c: c->tx_tl = v & 0xff; break;
    case 0x6c:
      if ((v & 2) && c->active) {
        i2c_abort(n, 1u << 16);  // user abort
        c->cmd |= 0x200;
        c->st = M_STOP_A;
        c->again = 0;
        i2c_at(n, t);
      }
      c->enable = v & 5;
      if (!(v & 1)) {
        // A master in the middle of a transfer goes on to its STOP, or without one holds the clock low until it's
        // enabled again and given more to do (4.3.10.3): the SDK disables it to change the address each time.
        c->tx_n = c->rx_n = 0;
        c->s_st = S_IDLE;
        c->s_hold = c->s_full = c->s_mine = 0;
        if (!c->active) i2c_drive_lines(n, 1, 1);
      } else {
        c->s_scl = i2c_scl_in(n);
        c->s_sda = i2c_sda_in(n);
        i2c_master_try(n, t);
      }
      break;
    case 0x7c: c->sda_hold = v; break;
    case 0x84: c->nack_only = v & 1; break;
    case 0x88: c->dma_cr = v & 3; break;
    case 0x8c: c->dma_tdlr = v & 15; break;
    case 0x90: c->dma_rdlr = v & 15; break;
    case 0x94: c->sda_setup = v & 0xff; break;
    case 0x98: c->ack_gc = v & 1; break;
    case 0xa0: c->spklen = (v & 0xff) ? v & 0xff : 1; break;
  }
  i2c_flags(n);
}
