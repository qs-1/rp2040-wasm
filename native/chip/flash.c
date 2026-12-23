// The flash: the SSI the chip talks to it through, the flash chip itself (a
// Winbond W25Q16JV, as on the Pico), and the XIP block. Reads through XIP come
// straight from the flash array (rp2040.c); everything else goes through here, as
// commands the flash answers a byte at a time: that's how the boot ROM loads boot
// stage 2, how the SDK reads the flash's unique ID, and how programs erase and
// write their file systems.

static void flash_invalidate(u32 off, u32 n) {
  if (traces_touch(off, n)) traces_undo();
  u32 from = (off >> 1) ? (off >> 1) - 1 : 0;
  for (u32 i = from; i <= ((off + n) >> 1) && i < FLASH_SIZE / 2; i++) dflash[i].op = 0, heat[i & 0xffff] = 0;
}

// ---------------------------------------------------------------- the flash chip

static u8 fl_cmd, fl_sr1, fl_sr2, fl_sr3;
static u32 fl_n, fl_addr;
static int fl_selected;
static const u8 FL_JEDEC[3] = {0xef, 0x40, 0x15};
static const u8 FL_UID[8] = {0xe6, 0x60, 0x58, 0x38, 0x83, 0x2a, 0x4c, 0x27};

static void fl_end(void) {
  if (!fl_selected) return;
  fl_selected = 0;
  // Programming, erasing and writing the status end with the chip deselected.
  if (fl_n && (fl_cmd == 0x02 || fl_cmd == 0x20 || fl_cmd == 0x52 || fl_cmd == 0xd8 || fl_cmd == 0xc7 ||
               fl_cmd == 0x60 || fl_cmd == 0x01 || fl_cmd == 0x31 || fl_cmd == 0x11))
    fl_sr1 &= ~2u;  // WEL
  fl_n = 0;
}

static void fl_erase(u32 addr, u32 size) {
  addr &= ~(size - 1) & (FLASH_SIZE - 1);
  memset(flash + addr, 0xff, size);
  flash_invalidate(addr, size);
}

static u8 fl_byte(u8 b) {
  fl_selected = 1;
  u32 n = fl_n++;
  int wel = (fl_sr1 >> 1) & 1;
  if (n == 0) {
    fl_cmd = b;
    fl_addr = 0;
    switch (b) {
      case 0x06: fl_sr1 |= 2; break;
      case 0x04: fl_sr1 &= ~2u; break;
      case 0xc7:
      case 0x60:
        if (wel) fl_erase(0, FLASH_SIZE);
        break;
    }
    return 0xff;
  }
  switch (fl_cmd) {
    case 0x03:
    case 0x0b:
      if (n <= 3) {
        fl_addr = (fl_addr << 8) | b;
        return 0xff;
      }
      if (fl_cmd == 0x0b && n == 4) return 0xff;  // dummy byte
      return flash[(fl_addr++) & (FLASH_SIZE - 1)];
    case 0x05: return fl_sr1;
    case 0x35: return fl_sr2;
    case 0x15: return fl_sr3;
    case 0x01:
      if (!wel) return 0xff;
      if (n == 1) fl_sr1 = (fl_sr1 & 3) | (b & 0xfc);
      if (n == 2) fl_sr2 = b;
      return 0xff;
    case 0x31:
      if (wel && n == 1) fl_sr2 = b;
      return 0xff;
    case 0x11:
      if (wel && n == 1) fl_sr3 = b;
      return 0xff;
    case 0x02:
      if (n <= 3) {
        fl_addr = (fl_addr << 8) | b;
        return 0xff;
      }
      if (wel) {
        u32 a = fl_addr & (FLASH_SIZE - 1);
        flash[a] &= b;
        flash_invalidate(a, 1);
        // Within a page it wraps round.
        fl_addr = (fl_addr & ~0xffu) | ((fl_addr + 1) & 0xff);
      }
      return 0xff;
    case 0x20:
    case 0x52:
    case 0xd8:
      if (n <= 3) fl_addr = (fl_addr << 8) | b;
      if (n == 3 && wel) fl_erase(fl_addr, fl_cmd == 0x20 ? 4096 : fl_cmd == 0x52 ? 32768 : 65536);
      return 0xff;
    case 0x9f: return n <= 3 ? FL_JEDEC[n - 1] : 0xff;
    case 0x90: return n <= 3 ? 0xff : ((n - 4) & 1) ? 0x14 : 0xef;
    case 0xab: return n <= 3 ? 0xff : 0x14;
    case 0x4b: return n <= 4 ? 0xff : n <= 12 ? FL_UID[n - 5] : 0xff;
  }
  return 0xff;
}

// ---------------------------------------------------------------- SSI

static u32 ssi_regs[0x100 / 4];
#define SSI_REG(off) ssi_regs[(off) >> 2]
static u32 ssi_rx[16];
static u32 ssi_rx_h, ssi_rx_n;
// While the SSI is still shifting out what it was given, a new byte carries on the
// same transfer; after a pause it starts a new one (the chip select went high).
static u64 ssi_busy_until;
// A bulk read in quad mode (the SDK's flash/ssi_dma): the frames to come, where from, and when the next is in.
static u32 ssi_left, ssi_from;
static u64 ssi_next, ssi_every;

static u32 ssi_forced(void) { return (qspi_ctrl[1] >> 8) & 3; }  // GPIO_QSPI_SS_CTRL OUTOVER

static void ssi_cs_changed(void) {
  if (ssi_forced() == 3) fl_end();
}

static void ssi_reset(void) {
  memset(ssi_regs, 0, sizeof ssi_regs);
  SSI_REG(0x00) = 0x70000;  // 8-bit frames... DFS_32 = 7
  SSI_REG(0xf4) = 0x3000000;
  ssi_rx_h = ssi_rx_n = 0;
  ssi_busy_until = 0;
  ssi_left = 0;
  fl_n = 0;
  fl_selected = 0;
}

static void ssi_push_rx(u32 v) {
  if (ssi_rx_n < 16) ssi_rx[(ssi_rx_h + ssi_rx_n++) & 15] = v;
}

// Takes in the frames of a bulk read that have come by `t`; with the FIFO full, it waits.
static void ssi_fill(u64 t) {
  while (ssi_left && ssi_next <= t && ssi_rx_n < 16) {
    // The first byte is the top one.
    ssi_push_rx(__builtin_bswap32(ld32(flash + (ssi_from & (FLASH_SIZE - 1) & ~3u))));
    ssi_from += 4;
    ssi_left--;
    ssi_next += ssi_every;
  }
}

static void ssi_dr_write(u32 v) {
  u64 t = access_cycles();
  u32 ctrlr0 = SSI_REG(0x00);
  u32 bits = ((ctrlr0 >> 16) & 31) + 1;
  u32 baud = SSI_REG(0x14) & 0xffff;
  if (!baud) baud = 2;
  u32 forced = ssi_forced();
  if (forced == 3) {
    ssi_push_rx(0xff);
    return;
  }
  if (forced != 2 && t >= ssi_busy_until) fl_end();
  ssi_busy_until = (t > ssi_busy_until ? t : ssi_busy_until) + (u64)bits * baud;
  if ((ctrlr0 >> 21) & 3) {
    u32 spi = SSI_REG(0xf4);
    if (((ctrlr0 >> 21) & 3) == 2 && ((ctrlr0 >> 8) & 3) == 3 && bits == 32 && !((spi >> 8) & 3)) {
      // Continuous quad reads, as XIP does them: the address and mode bits, the dummy cycles, then CTRLR1 + 1 words.
      ssi_left = (SSI_REG(0x04) & 0xffff) + 1;
      ssi_from = v >> 8;
      ssi_every = 8 * baud;
      ssi_next = t + (8 + ((spi >> 11) & 31) + 8) * baud;
      ssi_busy_until = ssi_next + (ssi_left - 1) * ssi_every;
      dma_kick();
      return;
    }
    // Otherwise boot stage 2 setting up XIP: nothing the flash needs to answer.
    ssi_push_rx(0);
    return;
  }
  // Frames of up to 32 bits go out a byte at a time, most significant first.
  u32 in = 0;
  for (int k = (int)((bits + 7) / 8) - 1; k >= 0; k--) in = (in << 8) | fl_byte((u8)(v >> (8 * k)));
  ssi_push_rx(in);
}

static u32 ssi_read(u32 off) {
  u64 t = access_cycles();
  ssi_fill(t);
  switch (off) {
    case 0x20: return 0;  // TXFLR
    case 0x24: return ssi_rx_n;
    case 0x28: {
      u32 busy = t < ssi_busy_until;
      return (busy ? 1 : 0) | 2 | 4 | (ssi_rx_n ? 8 : 0) | (ssi_rx_n >= 16 ? 16 : 0);
    }
    case 0x58: return 0x51535049;  // IDR
    case 0x5c: return 0x3430312a;  // SSI_VERSION_ID
  }
  if (off >= 0x60 && off < 0xf0) {
    if (!ssi_rx_n) return 0;
    u32 v = ssi_rx[ssi_rx_h & 15];
    ssi_rx_h++;
    ssi_rx_n--;
    took();
    return v;
  }
  return off < 0x100 ? SSI_REG(off) : 0;
}

static void ssi_write(u32 off, u32 v) {
  if (off >= 0x60 && off < 0xf0) {
    ssi_dr_write(v);
    return;
  }
  if (off == 0x08 && !(v & 1)) {
    // Disabled: the FIFOs empty and the transfer ends.
    ssi_rx_h = ssi_rx_n = ssi_left = 0;
    if (ssi_forced() != 2) fl_end();
    ssi_busy_until = 0;
  }
  if (off < 0x100) SSI_REG(off) = v;
}

// ---------------------------------------------------------------- XIP

static u32 xip_ctrl = 3, xip_stream_addr, xip_stream_ctr;
static u32 xip_stream_pop(void) {
  if (!xip_stream_ctr) return 0;
  u32 v = ld32(flash + (xip_stream_addr & (FLASH_SIZE - 1) & ~3u));
  xip_stream_addr += 4;
  xip_stream_ctr--;
  took();
  return v;
}

static u32 xip_ram_off(void) { return xip_ctrl & 9; }
static u32 xip_writable(u32 a) { return a >> 24 == 0x10 || (a - 0x11000000u < 0x3000000 && !(xip_ctrl & 2)); }

static u32 xip_ctrl_read(u32 off) {
  switch (off) {
    case 0x00: return xip_ctrl;
    case 0x08: return 0x1 | (xip_stream_ctr ? 0 : 2);  // STAT: flush ready, FIFO empty
    case 0x14: return xip_stream_addr;
    case 0x18: return xip_stream_ctr;
    case 0x1c: return peeking ? 0 : xip_stream_pop();
  }
  return 0;
}

static void xip_ctrl_write(u32 off, u32 v) {
  switch (off) {
    case 0x00: xip_ctrl = v & 0xb; break;
    case 0x14: xip_stream_addr = v; break;
    case 0x18:
      xip_stream_ctr = v & 0x3fffff;
      dma_kick();
      break;
  }
}

static u32 xip_aux_read(u32 r) {
  if (r == 0) return peeking ? 0 : xip_stream_pop();
  if (r == 8) return ssi_read(0x60);
  return 0;
}
