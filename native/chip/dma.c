// DMA: twelve channels sharing one transfer a cycle, each paced by its DREQ, a
// pacing timer or nothing, with chaining, address rings, byte swapping, the sniffer
// and two interrupt lines. It runs lazily behind the cores, like the other blocks,
// caught up whenever it's looked at and at least every DMA_BATCH cycles while busy.

#define DMA_CH 12
#define DMA_BATCH 256

typedef struct {
  u32 read, write, count, reload, ctrl;
  u32 err;  // READ_ERROR or WRITE_ERROR, with AHB_ERROR
} Dch;
static Dch dch[DMA_CH];
static u32 dma_intr, dma_inte[2], dma_intf[2];
static u32 dma_timer[4];
static double dma_timer_due[4];
static u32 sniff_ctrl, sniff_data;
static u64 dma_t;      // cycle of the next transfer
static u32 dma_rr;     // round robin
static u32 dma_active; // inside a transfer: don't start another from it
static u32 dma_on;     // the channels that are busy, a bit each
static u32 dma_idle;   // none of them could move when last looked at: each waits for its request
#define EACH_BUSY(i) for (u32 m_ = dma_on, i; m_ && (i = (u32)__builtin_ctz(m_), 1); m_ &= m_ - 1)

static u32 dma_ints(int line) { return ((dma_intr & dma_inte[line]) | dma_intf[line]) & 0xfff; }
static u32 dma_irq(int line) { return dma_ints(line) ? 1 : 0; }

// (Software keeps the addresses aligned (2.5.1.1): RAM and registers don't look at the bits below the size.)
static u32 dma_bus_read(u32 a, u32 size) {
  if (size == 0) return rd8(a);
  if (size == 1) return rd16(a & ~1u);
  return rd32(a & ~3u);
}
static void dma_bus_write(u32 a, u32 v, u32 size) {
  if (size == 0) wr8(a, v);
  else if (size == 1) wr16(a & ~1u, v);
  else wr32(a & ~3u, v);
}

// Whether a channel paced by DREQ `treq` would move a word now.
static int dma_dreq(u32 treq) {
  if (treq < 16) return pio_dreq(treq);
  switch (treq) {
    case 16: case 18: return (spi[(treq - 16) >> 1].dmacr & 2) && spi[(treq - 16) >> 1].tx_n < 8;
    case 17: case 19: return (spi[(treq - 17) >> 1].dmacr & 1) && spi[(treq - 17) >> 1].rx_n > 0;
    case 20: case 22: {
      Uart *u = &uart[(treq - 20) >> 1];
      return (u->dmacr & 2) && u->tx_n < uart_depth(u);
    }
    case 21: case 23: {
      Uart *u = &uart[(treq - 21) >> 1];
      return (u->dmacr & 1) && u->rx_n > 0;
    }
    case 32: case 34: {
      I2c *c = &i2c[(treq - 32) >> 1];
      return (c->dma_cr & 2) && c->tx_n <= c->dma_tdlr && !c->abrt_hold;
    }
    case 33: case 35: {
      I2c *c = &i2c[(treq - 33) >> 1];
      return (c->dma_cr & 1) && c->rx_n > c->dma_rdlr;
    }
    case 36: return (adc_fcs & 8) && adc_fn >= adc_thresh();
    case 37: return xip_stream_ctr > 0;
    case 38: return (SSI_REG(0x4c) >> 1) & 1;
    case 39: ssi_fill(dma_t); return (SSI_REG(0x4c) & 1) && ssi_rx_n;
    case 0x3f: return 1;
  }
  if (treq >= 24 && treq < 32) return pwm[treq - 24].dreq > 0;
  if (treq >= 0x3b && treq <= 0x3e) return dma_timer_due[treq - 0x3b] <= (double)dma_t;
  return 0;
}

// Whether any running channel is paced by `treq` (so a block knows to keep its DREQ moments).
static int dma_uses(u32 treq) {
  EACH_BUSY(i)
    if (((dch[i].ctrl >> 15) & 0x3f) == treq) return 1;
  return 0;
}

// Whether a busy channel is paced by SPI port `i` (TREQ 16 and 17, or 18 and 19).
static u32 dma_on_spi(int i) {
  EACH_BUSY(k)
    if (((dch[k].ctrl >> 16) & 0x1f) == 8 + (u32)i) return 1;
  return 0;
}

// The channel that does nothing but copy RAM to SPI port `i`'s data register at its request, with more than its last
// transfer to go: nobody sees those but the port, so they can be gone through along with its words (serial.c). -1 if no
// channel waits on the port, -2 if one does some other way.
static int dma_feeds_spi(int i) {
  int k = -1;
  EACH_BUSY(j) {
    const Dch *c = &dch[j];
    if (((c->ctrl >> 16) & 0x1f) != 8 + (u32)i) continue;
    if (k >= 0 || !(c->ctrl & 1) || (c->ctrl & (1u << 15 | 1u << 5)) || c->count < 2) return -2;
    if (c->write != 0x4003c008u + 0x4000u * (u32)i) return -2;
    // All of it in RAM, so none of it can be a bus error.
    u32 off = c->read - 0x20000000u, size = (c->ctrl >> 2) & 3;
    if (off >= SRAM_SIZE) return -2;
    if ((c->ctrl & 0x10) && (!(c->ctrl & 0x3c0) || (c->ctrl & 0x400)) && c->count > (SRAM_SIZE - off) >> size) return -2;
    if ((sniff_ctrl & 1) && ((sniff_ctrl >> 1) & 15) == j) return -2;
    k = (int)j;
  }
  return k;
}
static u32 dma_left(int k) { return dch[k].count; }

static void dma_dreq_taken(u32 treq) {
  if (treq >= 24 && treq < 32 && pwm[treq - 24].dreq) pwm[treq - 24].dreq--;
  if (treq >= 0x3b && treq <= 0x3e) {
    u32 tm = dma_timer[treq - 0x3b], x = tm >> 16, y = tm & 0xffff;
    double every = x ? (double)(y ? y : 65536) / x : 1e18;
    double *due = &dma_timer_due[treq - 0x3b];
    if (*due < (double)dma_t - every) *due = (double)dma_t;
    *due += every;
  }
}

static u32 crc_step(u32 crc, u32 v, u32 bytes, u32 calc) {
  for (u32 k = 0; k < bytes; k++) {
    u32 b = (v >> (8 * k)) & 0xff;
    switch (calc) {
      case 0:  // CRC-32, IEEE 802.3
        crc ^= b << 24;
        for (int j = 0; j < 8; j++) crc = crc & 0x80000000u ? (crc << 1) ^ 0x04c11db7u : crc << 1;
        break;
      case 1:  // the same, bit-reversed
        crc ^= b;
        for (int j = 0; j < 8; j++) crc = crc & 1 ? (crc >> 1) ^ 0xedb88320u : crc >> 1;
        break;
      case 2:  // CRC-16-CCITT
        crc ^= b << 8;
        for (int j = 0; j < 8; j++) crc = crc & 0x8000 ? (crc << 1) ^ 0x1021 : crc << 1;
        crc &= 0xffff;
        break;
      case 3:  // the same, bit-reversed
        crc ^= b;
        for (int j = 0; j < 8; j++) crc = crc & 1 ? (crc >> 1) ^ 0x8408 : crc >> 1;
        crc &= 0xffff;
        break;
    }
  }
  return crc;
}

static void sniff(u32 v, u32 size) {
  u32 bytes = 1u << size;
  if (sniff_ctrl & (1u << 9)) {
    if (bytes == 4) v = __builtin_bswap32(v);
    else if (bytes == 2) v = (u32)__builtin_bswap16((u16)v);
  }
  u32 calc = (sniff_ctrl >> 5) & 15;
  if (calc <= 3) sniff_data = crc_step(sniff_data, v, bytes, calc);
  else if (calc == 0xe) sniff_data = (sniff_data ^ (u32)__builtin_popcount(v)) & 1;  // 1 for an odd number of ones
  else if (calc == 0xf) sniff_data += v;
}

static void dma_trigger(int i);

static void dma_finish(int i) {
  Dch *c = &dch[i];
  dma_on &= ~(1u << i);
  if (!(c->ctrl & (1u << 21))) dma_intr |= 1u << i;
  u32 chain = (c->ctrl >> 11) & 15;
  if (chain != (u32)i && chain < DMA_CH) dma_trigger((int)chain);
  update_irqs();
}

// The channel that moves next: round robin among those that can, the high priority ones first; -1 if none can.
static int dma_pick(void) {
  u32 rr = dma_rr % DMA_CH, m = (dma_on >> rr | dma_on << (DMA_CH - rr)) & ((1u << DMA_CH) - 1);
  int low = -1;
  for (; m; m &= m - 1) {
    int i = (int)((rr + (u32)__builtin_ctz(m)) % DMA_CH);
    u32 ctrl = dch[i].ctrl, high = ctrl & 2;
    if (!(ctrl & 1) || (!high && low >= 0) || (dch[i].count && !dma_dreq((ctrl >> 15) & 0x3f))) continue;
    if (high) return i;
    low = i;
  }
  return low;
}

static void dma_catchup(u64 t);

static void dma_trigger(int i) {
  Dch *c = &dch[i];
  if (!(c->ctrl & 1)) return;
  if (!dma_active) dma_catchup(access_cycles());
  // It doesn't matter to a channel that's already running, wherever the trigger comes from (2.5.2.1).
  if ((dma_on >> i) & 1) return;
  if (!dma_active) {
    // Triggered from outside (a core): what was already running catches up to now, and this channel's
    // transfers start after the write that triggered it, not in the stretch DMA is allowed to lag behind.
    u64 t = access_cycles();
    if (dma_t <= t) dma_t = t + 1;
  }
  c->count = c->reload;
  dma_on |= 1u << i;
  dma_idle = 0;
  // An SPI port that had nothing waiting on it does from here, and this core is the one that uses it.
  spi_upto(access_cycles());
  if (serving() && (c->write == 0x4003c008u || c->write == 0x40040008u)) spi_user[c->write == 0x40040008u] = serving();
  spi_settle();
  u32 treq = (c->ctrl >> 15) & 0x3f;
  if (treq >= 0x3b && treq <= 0x3e && dma_timer_due[treq - 0x3b] < (double)dma_t) dma_timer_due[treq - 0x3b] = (double)dma_t;
}

static u32 ring(u32 addr, u32 step, u32 bits) {
  if (!bits) return addr + step;
  u32 m = (1u << bits) - 1;
  return (addr & ~m) | ((addr + step) & m);
}

// The next transfer of a channel that feeds a port, but for its last.
static void dma_feed(int i) {
  Dch *c = &dch[i];
  u32 ctrl = c->ctrl, size = (ctrl >> 2) & 3;
  if (size == 3) size = 2;
  u32 v = dma_bus_read(c->read, size);
  if (size == 2 && (ctrl & (1u << 22))) v = __builtin_bswap32(v);
  else if (size == 1 && (ctrl & (1u << 22))) v = (u32)__builtin_bswap16((u16)v);
  // A byte goes to all four lanes of a register, so two of them reach this one.
  spi_fill(c->write == 0x40040008u, size ? v : v * 0x101u);
  if (ctrl & (1u << 4)) c->read = ring(c->read, 1u << size, (ctrl >> 10) & 1 ? 0 : (ctrl >> 6) & 15);
  c->count--;
}

// It read from an address with nothing at it, or wrote to one: it stops there, and interrupts, IRQ_QUIET or not.
static void dma_error(int i, u32 err) {
  bus_error = 0;
  dch[i].err |= 1u << 31 | err;
  dma_on &= ~(1u << i);
  dma_intr |= 1u << i;
  update_irqs();
}

static void dma_move(int i) {
  Dch *c = &dch[i];
  // Nothing to move: it's done, in the cycle it would have taken (so channels chained in a ring can't go round it
  // without time passing).
  if (!c->count) {
    dma_finish(i);
    return;
  }
  u32 ctrl = c->ctrl, size = (ctrl >> 2) & 3;
  if (size == 3) size = 2;
  u32 step = 1u << size, treq = (ctrl >> 15) & 0x3f;
  u32 v;
  // Reading XIP's stream FIFO through its DMA port takes a word off it.
  v = dma_bus_read(c->read, size);
  if (bus_error) {
    dma_error(i, 1u << 30);
    return;
  }
  if (size == 2 && (ctrl & (1u << 22))) v = __builtin_bswap32(v);
  else if (size == 1 && (ctrl & (1u << 22))) v = (u32)__builtin_bswap16((u16)v);
  if ((sniff_ctrl & 1) && ((sniff_ctrl >> 1) & 15) == (u32)i && (ctrl & (1u << 23))) sniff(v, size);
  dma_bus_write(c->write, v, size);
  if (bus_error) {
    dma_error(i, 1u << 29);
    return;
  }
  u32 rbits = (ctrl >> 6) & 15, wring = (ctrl >> 10) & 1;
  if (ctrl & (1u << 4)) c->read = ring(c->read, step, wring ? 0 : rbits);
  if (ctrl & (1u << 5)) c->write = ring(c->write, step, wring ? rbits : 0);
  dma_dreq_taken(treq);
  if (--c->count == 0) dma_finish(i);
}

// When the next request that comes by the clock does, after now: a pacing timer's, or the flash controller's next word.
static u64 dma_due(void) {
  u64 first = ~0ull;
  EACH_BUSY(i) {
    u32 treq = (dch[i].ctrl >> 15) & 0x3f;
    u64 at = ~0ull;
    if (!(dch[i].ctrl & 1)) continue;
    if (treq >= 0x3b && treq <= 0x3e) {
      double due = dma_timer_due[treq - 0x3b];
      if (due < 9e18) at = (u64)due + (due > (double)(u64)due);
    } else if (treq == 39 && ssi_left && (SSI_REG(0x4c) & 1)) at = ssi_next;
    if (at > dma_t && at < first) first = at;
  }
  return first;
}

// Moves everything that could have moved by cycle `t`, one transfer a cycle.
static void dma_catchup(u64 t) {
  if (dma_active) return;
  dma_active = 1;
  Core *saved_cur = cur, *saved_ev = ev_core;
  u64 saved_when = when;
  if (cur) ev_core = cur;
  cur = 0;
  if (dma_t < t - (t > DMA_BATCH * 4 ? DMA_BATCH * 4 : t)) dma_t = t - (t > DMA_BATCH * 4 ? DMA_BATCH * 4 : t);
  // What each channel was waiting for, if it has come, came now and not before.
  if (dma_idle && dma_t < t) dma_t = t;
  dma_idle = 0;
  int any = 0;
  while (dma_t <= t) {
    // An SPI port goes through its channel's transfers along with its words, so it has to be at this moment before
    // there's a transfer to pick: a write that brought it here would find its own word in the FIFO already, and no room.
    spi_upto(dma_t);
    int pick = dma_pick();
    if (pick < 0) {
      // A request that comes at its own time, with nothing else to say so, may have come since.
      u64 due = dma_due();
      if (due <= t) {
        dma_t = due;
        continue;
      }
      dma_idle = 1;
      break;
    }
    dma_rr = (u32)pick + 1;
    when = dma_t;
    dma_move(pick);
    dma_t++;
    any = 1;
  }
  if (dma_t <= t) dma_t = t;
  // Still busy: come back in a while. A channel waiting on a timer comes back when it's due.
  u64 next = ~0ull;
  EACH_BUSY(i) {
    Dch *c = &dch[i];
    if (!(c->ctrl & 1)) continue;
    u32 treq = (c->ctrl >> 15) & 0x3f;
    if ((!c->count || dma_dreq(treq)) && t + DMA_BATCH < next) next = t + DMA_BATCH;
  }
  u64 due = dma_due();
  if (due < next) next = due > t ? due : t + 1;
  ev_set(EV_DMA, next);
  ev_core = saved_ev;
  cur = saved_cur;
  when = saved_when;
  dma_active = 0;
  if (any) update_irqs();
}

static void dma_kick(void) {
  if (!dma_active && dma_on) dma_catchup(access_cycles());
}

// A request line changed: only a channel it paces can move because of it.
static void dma_kick_dreq(u32 a, u32 b) {
  if (dma_active) return;
  EACH_BUSY(i) {
    u32 treq = (dch[i].ctrl >> 15) & 0x3f;
    if (treq == a || treq == b) {
      dma_catchup(access_cycles());
      return;
    }
  }
}

static void dma_event(u64 t) { dma_catchup(t); }

static void dma_reset(void) {
  memset(dch, 0, sizeof dch);
  dma_on = dma_idle = 0;
  for (int i = 0; i < DMA_CH; i++) dch[i].ctrl = (u32)i << 11;  // CHAIN_TO itself: no chain
  dma_intr = dma_inte[0] = dma_inte[1] = dma_intf[0] = dma_intf[1] = 0;
  memset(dma_timer, 0, sizeof dma_timer);
  memset(dma_timer_due, 0, sizeof dma_timer_due);
  sniff_ctrl = sniff_data = 0;
  dma_rr = 0;
  ev_set(EV_DMA, ~0ull);
}

static u32 dma_read(u32 r) {
  if (!peeking) {
    spi_upto(access_cycles());
    dma_catchup(access_cycles());
  }
  if (r < 0x300) {
    int i = (int)(r >> 6);
    if (i >= DMA_CH) return 0;
    Dch *c = &dch[i];
    u32 ctrl = c->ctrl | c->err | ((dma_on >> i) & 1 ? 1u << 24 : 0);
    switch (r & 0x3c) {
      case 0x00: case 0x14: case 0x28: case 0x3c: return c->read;
      case 0x04: case 0x18: case 0x2c: case 0x34: return c->write;
      case 0x08: case 0x1c: case 0x24: case 0x38: return c->count;
      case 0x0c: case 0x10: case 0x20: case 0x30: return ctrl;
    }
    return 0;
  }
  if (r >= 0x800 && r < 0xb00) {
    int i = (int)((r - 0x800) >> 6);
    if (i >= DMA_CH) return 0;
    if ((r & 0x3f) == 0x04) return dch[i].reload;
    return 0;
  }
  switch (r) {
    case 0x400: return dma_intr;
    case 0x404: return dma_inte[0];
    case 0x408: return dma_intf[0];
    case 0x40c: return dma_ints(0);
    case 0x414: return dma_inte[1];
    case 0x418: return dma_intf[1];
    case 0x41c: return dma_ints(1);
    case 0x420: case 0x424: case 0x428: case 0x42c: return dma_timer[(r - 0x420) >> 2];
    case 0x434: return sniff_ctrl;
    case 0x438: {
      u32 v = sniff_data;
      if (sniff_ctrl & (1u << 10)) v = __builtin_bitreverse32(v);
      if (sniff_ctrl & (1u << 11)) v = ~v;
      return v;
    }
    case 0x444: return 0;
    case 0x448: return DMA_CH;
  }
  return 0;
}

static void dma_write(u32 r, u32 v) {
  spi_upto(access_cycles());
  dma_catchup(access_cycles());
  if (r < 0x300) {
    int i = (int)(r >> 6);
    if (i >= DMA_CH) return;
    Dch *c = &dch[i];
    u32 trig = 0;
    switch (r & 0x3c) {
      case 0x00: case 0x14: case 0x28: c->read = v; break;
      case 0x3c: c->read = v; trig = 1; break;
      case 0x04: case 0x18: case 0x34: c->write = v; break;
      case 0x2c: c->write = v; trig = 1; break;
      case 0x08: case 0x24: case 0x38: c->reload = v; break;
      case 0x1c: c->reload = v; trig = 1; break;
      case 0x10: case 0x20: case 0x30: c->ctrl = v & 0x00ffffffu; break;
      case 0x0c:
        c->ctrl = v & 0x00ffffffu;
        trig = 1;
        break;
    }
    u32 f = r & 0x3c;
    if (f == 0x0c || f == 0x10 || f == 0x20 || f == 0x30) {
      c->err &= ~v & (3u << 29);
      if (c->err) c->err |= 1u << 31;
    }
    // A null trigger (0) starts nothing, but with IRQ_QUIET it interrupts: the end of a chain (2.5.2.3).
    if (trig && v) dma_trigger(i);
    else if (trig && (c->ctrl & (1u << 21))) dma_intr |= 1u << i;
  } else {
    switch (r) {
      case 0x400: case 0x40c: case 0x41c: dma_intr &= ~(wr_v & 0xfff); break;
      case 0x404: dma_inte[0] = v & 0xfff; break;
      case 0x408: dma_intf[0] = v & 0xfff; break;
      case 0x414: dma_inte[1] = v & 0xfff; break;
      case 0x418: dma_intf[1] = v & 0xfff; break;
      case 0x420: case 0x424: case 0x428: case 0x42c: dma_timer[(r - 0x420) >> 2] = v; break;
      case 0x430:
        for (int i = 0; i < DMA_CH; i++)
          if ((v >> i) & 1) dma_trigger(i);
        break;
      case 0x434: sniff_ctrl = v & 0xfff; break;
      case 0x438: sniff_data = v; break;
      case 0x444:
        dma_on &= ~v;
        for (int i = 0; i < DMA_CH; i++)
          if ((v >> i) & 1) dch[i].count = 0;
        break;
    }
  }
  spi_settle();
  update_irqs();
  dma_catchup(access_cycles());
}
