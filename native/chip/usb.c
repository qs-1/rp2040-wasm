// USB: the chip's device controller with its dual-port RAM, and the computer at the
// other end of the cable. The computer does what an operating system does with a
// new device: resets it, reads its descriptors, gives it an address, configures it
// and, if it's a CDC serial port, opens it (line coding, DTR) and from then on reads
// what the device sends and writes what the user types. Transfers happen in 1 ms
// frames at full speed, but only as fast as the firmware answers.

static u32 usb_main_ctrl, usb_sie_ctrl, usb_sie_status, usb_addr_endp, usb_int_ep_ctrl;
static u32 usb_buff_status, usb_buff_cpu, usb_ep_abort, usb_ep_abort_done, usb_ep_stall_arm, usb_nak_poll;
static u32 usb_ep_status_stall_nak, usb_muxing, usb_pwr, usb_inte, usb_intf;
static u32 usb_sof_read;        // DEV_SOF: a frame began since SOF_RD was read
static u32 usb_conn_changed;    // DEV_CONN_DIS
static u32 usb_ep_buf_sel[32];  // which half of a double-buffered endpoint is next
static u32 usb_plugged = 1;     // the cable is in

// ---------------------------------------------------------------- the device controller

static u32 usb_intr(void) {
  u32 v = 0;
  u32 st = usb_sie_status;
  if (usb_ep_status_stall_nak) v |= 1u << 19;
  if (usb_ep_abort_done) v |= 1u << 18;
  if (usb_sof_read) v |= 1u << 17;
  if (st & (1u << 17)) v |= 1u << 16;  // SETUP_REQ
  if (st & (1u << 11)) v |= 1u << 15;  // resume from host
  if (st & (1u << 4)) v |= 1u << 14;   // suspended
  if (usb_conn_changed) v |= 1u << 13;
  if (st & (1u << 19)) v |= 1u << 12;  // bus reset
  if (st & (1u << 0)) v |= 1u << 11;   // VBUS detected
  if (usb_buff_status) v |= 1u << 4;
  if (st & (1u << 18)) v |= 1u << 3;   // trans complete
  return v;
}
static u32 usb_ints(void) { return (usb_intr() & usb_inte) | usb_intf; }
static u32 usb_irq(void) { return usb_ints() ? 1 : 0; }

static u32 usb_vbus(void) {
  if (usb_pwr & (1u << 3)) return (usb_pwr >> 2) & 1;  // VBUS_DETECT_OVERRIDE_EN
  return usb_plugged;
}
// Whether the device is showing itself to the host (its D+ pull-up on).
static u32 usb_device_on(void) {
  return usb_plugged && (usb_main_ctrl & 1) && !(usb_main_ctrl & 2) && (usb_sie_ctrl & (1u << 16));
}

static void usb_status_refresh(void) {
  u32 st = usb_sie_status & ~((1u << 0) | (3u << 2) | (3u << 8) | (1u << 16));
  if (usb_vbus()) st |= 1;
  if (usb_device_on()) st |= (1u << 2) | (2u << 8);  // J state, full speed
  usb_sie_status = st;
}

static void host_device_changed(void);
static void host_poke(void);
static u32 host_frame(void);

static u32 usb_read(u32 r) {
  switch (r) {
    case 0x00: return usb_addr_endp;
    case 0x40: return usb_main_ctrl;
    case 0x48:
      if (!peeking && usb_sof_read) {
        usb_sof_read = 0;
        update_irqs();
      }
      return host_frame() & 0x7ff;
    case 0x4c: return usb_sie_ctrl;
    case 0x50: usb_status_refresh(); return usb_sie_status;
    case 0x54: return usb_int_ep_ctrl;
    case 0x58: return usb_buff_status;
    case 0x5c: return usb_buff_cpu;
    case 0x60: return usb_ep_abort;
    case 0x64: return usb_ep_abort_done;
    case 0x68: return usb_ep_stall_arm;
    case 0x6c: return usb_nak_poll;
    case 0x70: return usb_ep_status_stall_nak;
    case 0x74: return usb_muxing;
    case 0x78: return usb_pwr;
    case 0x8c: return usb_intr();
    case 0x90: return usb_inte;
    case 0x94: return usb_intf;
    case 0x98: return usb_ints();
  }
  if (r < 0x40) return ahb_misc[(0x1000 + r) >> 2];  // host-mode endpoint registers: unused
  return ahb_misc[(0x1000 + r) >> 2];
}

static void usb_write(u32 r, u32 v) {
  switch (r) {
    case 0x00: usb_addr_endp = v & 0xf007f; break;
    case 0x40:
      usb_main_ctrl = v & 0x80000003u;
      host_device_changed();
      break;
    case 0x4c:
      usb_sie_ctrl = v & 0xff07bf5fu;
      host_device_changed();
      break;
    case 0x50:
      // Write 1 to clear, and writing CONNECTED clears the connection-change interrupt.
      usb_sie_status &= ~(wr_v & 0xff0e0812u);
      if (wr_v & (1u << 16)) usb_conn_changed = 0;
      break;
    case 0x54: usb_int_ep_ctrl = v & 0xfffe; break;
    case 0x58: usb_buff_status &= ~wr_v; break;
    case 0x60:
      usb_ep_abort = v;
      usb_ep_abort_done |= v;  // nothing is ever half sent
      break;
    case 0x64: usb_ep_abort_done &= ~wr_v; break;
    case 0x68: usb_ep_stall_arm = v & 3; break;
    case 0x6c: usb_nak_poll = v; break;
    case 0x70: usb_ep_status_stall_nak &= ~wr_v; break;
    case 0x74: usb_muxing = v & 15; break;
    case 0x78:
      usb_pwr = v & 0x3f;
      host_device_changed();
      break;
    case 0x90: usb_inte = v & 0xfffff; break;
    case 0x94: usb_intf = v & 0xfffff; break;
    default: ahb_misc[(0x1000 + r) >> 2] = v; break;
  }
  update_irqs();
}

// The firmware changed the dual-port RAM: if it handed a buffer over, the host may go on.
static void usb_dpram_written(u32 off) {
  if (off >= 0x80 && off < 0x100) host_poke();
}

static void usb_reset(void) {
  usb_main_ctrl = usb_sie_ctrl = usb_sie_status = usb_addr_endp = usb_int_ep_ctrl = 0;
  usb_buff_status = usb_buff_cpu = usb_ep_abort = usb_ep_abort_done = usb_ep_stall_arm = usb_nak_poll = 0;
  usb_ep_status_stall_nak = usb_muxing = usb_pwr = usb_inte = usb_intf = 0;
  usb_sof_read = usb_conn_changed = 0;
  memset(usb_ep_buf_sel, 0, sizeof usb_ep_buf_sel);
  memset(usbram, 0, sizeof usbram);
  usb_nak_poll = 0x100010;
  ahb_misc[0x1084 >> 2] = 0x1f1f;  // USBPHY_TRIM
  host_device_changed();
}

// Endpoint `ep` in direction `in` (1: to the host): its buffer control word's address.
static u32 ep_bc_off(u32 ep, u32 in) { return 0x80 + ep * 8 + (in ? 0 : 4); }
static u32 ep_ctrl(u32 ep, u32 in) { return ep ? ld32(usbram + ep * 8 + (in ? 0 : 4)) : 0; }
static u32 ep_double(u32 ep, u32 in) {
  if (!ep) return (usb_sie_ctrl >> 30) & 1;
  return (ep_ctrl(ep, in) >> 30) & 1;
}
static u32 ep_buf_addr(u32 ep, u32 in, u32 half) {
  if (!ep) return 0x100 + half * 64;
  return (ep_ctrl(ep, in) & 0xffc0) + half * 64;
}

enum { TX_ACK, TX_NAK, TX_STALL, TX_NONE };

// The device's side of one transaction on endpoint `ep`. For IN, the data goes to
// `buf` (its length to *len); for OUT, `buf` and *len are what the host sends.
static int device_transfer(u32 addr, u32 ep, u32 in, u8 *buf, u32 *len) {
  if (!usb_device_on() || (usb_addr_endp & 0x7f) != addr) return TX_NONE;
  if (ep && !(ep_ctrl(ep, in) & (1u << 31))) return TX_NONE;
  u32 idx = ep * 2 + (in ? 0 : 1);
  u32 half = ep_double(ep, in) ? usb_ep_buf_sel[idx] : 0;
  u32 bco = ep_bc_off(ep, in);
  u32 bc = ld32(usbram + bco);
  u32 b = (bc >> (16 * half)) & 0xffff;
  if (b & (1u << 11)) {
    // A STALL on endpoint 0 needs arming too.
    if (ep || ((usb_ep_stall_arm >> (in ? 0 : 1)) & 1)) {
      if (ep ? (ep_ctrl(ep, in) >> 17) & 1 : (usb_sie_ctrl >> 31) & 1) usb_ep_status_stall_nak |= 1u << idx;
      return TX_STALL;
    }
  }
  if (!(b & (1u << 10))) {
    if (ep ? (ep_ctrl(ep, in) >> 16) & 1 : (usb_sie_ctrl >> 27) & 1) usb_ep_status_stall_nak |= 1u << idx;
    return TX_NAK;
  }
  u32 at = ep_buf_addr(ep, in, half);
  if (in) {
    u32 n = b & 0x3ff;
    if (n > 64) n = 64;
    memcpy(buf, usbram + at, n);
    *len = n;
    b &= ~((1u << 10) | (1u << 15));
  } else {
    u32 n = *len;
    memcpy(usbram + at, buf, n);
    b = (b & ~(0x3ffu | (1u << 10))) | n | (1u << 15);
  }
  bc = (bc & ~(0xffffu << (16 * half))) | (b << (16 * half));
  st32(usbram + bco, bc);
  // Which buffer is done, and the next one if it's double-buffered.
  usb_buff_status |= 1u << idx;
  if (half) usb_buff_cpu |= 1u << idx;
  else usb_buff_cpu &= ~(1u << idx);
  if (ep_double(ep, in)) usb_ep_buf_sel[idx] ^= 1;
  update_irqs();
  return TX_ACK;
}

static void device_setup(u32 addr, const u8 *pkt) {
  if (!usb_device_on() || (usb_addr_endp & 0x7f) != addr) return;
  memcpy(usbram, pkt, 8);
  usb_sie_status |= 1u << 17;
  usb_ep_stall_arm = 0;
  usb_ep_buf_sel[0] = usb_ep_buf_sel[1] = 0;
  update_irqs();
}

// A buffer control write with RESET set makes the next buffer the first.
static void usb_bc_reset_check(u32 off) {
  if (off < 0x80 || off >= 0x100) return;
  u32 bc = ld32(usbram + (off & ~3u));
  if (bc & (1u << 12)) {
    u32 ep = ((off & ~3u) - 0x80) / 8, in = !(off & 4);
    usb_ep_buf_sel[ep * 2 + (in ? 0 : 1)] = 0;
  }
}

static void usb_ram_stored(u32 off) {
  usb_bc_reset_check(off);
  usb_dpram_written(off);
}

// ---------------------------------------------------------------- the computer

// What the user types (to the device) and what the device sends back.
#define SER_CAP 65536u
static u8 ser_in[SER_CAP], ser_out[SER_CAP];
static u32 ser_in_h, ser_in_n, ser_out_n;

enum {
  H_OFF, H_DEBOUNCE, H_RESET, H_CTRL, H_READY,
};
// The control transfers it makes, in order, while bringing the device up.
enum {
  S_DEV8, S_SET_ADDR, S_DEV, S_CFG9, S_CFG, S_SET_CFG, S_LINE, S_DTR, S_DONE
};

typedef struct {
  u8 setup[8];
  u8 data[512];
  u32 len, done, stage;  // stage 0 setup, 1 data, 2 status
  u32 in;
} Ctrl;

static u32 host_state, host_step, host_addr, host_new_addr;
static u64 host_wait, host_frame0, host_next, host_sof_at;
static u32 host_ep0_size = 8;
static Ctrl host_ctrl;
static u8 host_cfg[512];
static u32 host_cfg_len;
static u32 cdc_comm_if = ~0u, cdc_note_ep, cdc_in_ep, cdc_out_ep, cdc_in_size = 64, cdc_out_size = 64;
static u32 host_toggle_in, host_toggle_out;

static u64 ms_cycles(u32 ms) { return (u64)ms * hz_eff() / 1000; }
// How long a transaction carrying `n` bytes takes on the wire: they, and 13 more for the token, the handshake and
// the gaps, at 12 Mbit/s. The host does each one at its end.
static u64 wire_cycles(u32 n) { return (u64)(n + 13) * hz_eff() * 2 / 3000000; }

static u32 host_frame(void) {
  u64 t = access_cycles();
  if (host_state == H_OFF || t < host_frame0) return 0;
  return (u32)((t - host_frame0) / ms_cycles(1));
}

static void host_at(u64 t) {
  host_next = t;
  ev_set(EV_USB, t);
}

static void host_device_changed(void) {
  usb_status_refresh();
  u64 t = access_cycles();
  if (usb_device_on()) {
    if (host_state == H_OFF) {
      host_state = H_DEBOUNCE;
      host_at(t + ms_cycles(20));
    }
  } else if (host_state != H_OFF) {
    host_state = H_OFF;
    usb_conn_changed = 1;
    cdc_comm_if = ~0u;
    cdc_note_ep = cdc_in_ep = cdc_out_ep = 0;
    ev_set(EV_USB, (usb_inte & (1u << 17)) ? t + ms_cycles(1) : ~0ull);
  }
  update_irqs();
}

static void host_poke(void) {
  if (host_state == H_CTRL || host_state == H_READY) {
    u64 t = access_cycles() + wire_cycles(0);
    if (t < host_next) host_at(t);
  }
}

static void ctrl_start(u8 rt, u8 req, u16 val, u16 idx, u16 len, const u8 *out) {
  Ctrl *c = &host_ctrl;
  u8 s[8] = {rt, req, (u8)val, (u8)(val >> 8), (u8)idx, (u8)(idx >> 8), (u8)len, (u8)(len >> 8)};
  memcpy(c->setup, s, 8);
  c->len = len;
  c->done = 0;
  c->stage = 0;
  c->in = rt >> 7;
  if (out && len) memcpy(c->data, out, len);
  host_state = H_CTRL;
}

static void host_next_step(void);

// Works through the control transfer under way, a transaction at a time. Returns
// whether it moved on (so the next transaction can follow at once).
static int ctrl_run(void) {
  Ctrl *c = &host_ctrl;
  if (c->stage == 0) {
    device_setup(host_addr, c->setup);
    host_toggle_in = host_toggle_out = 1;
    c->stage = c->len ? 1 : 2;
    return 1;
  }
  if (c->stage == 1) {
    u8 buf[64];
    u32 n = c->len - c->done;
    if (n > host_ep0_size) n = host_ep0_size;
    if (c->in) {
      u32 got = 0;
      int r = device_transfer(host_addr, 0, 1, buf, &got);
      if (r != TX_ACK) return r == TX_STALL ? (c->stage = 3, 1) : 0;
      if (got > c->len - c->done) got = c->len - c->done;
      memcpy(c->data + c->done, buf, got);
      c->done += got;
      if (got < host_ep0_size || c->done >= c->len) c->stage = 2;
    } else {
      memcpy(buf, c->data + c->done, n);
      int r = device_transfer(host_addr, 0, 0, buf, &n);
      if (r != TX_ACK) return r == TX_STALL ? (c->stage = 3, 1) : 0;
      c->done += n;
      if (c->done >= c->len) c->stage = 2;
    }
    return 1;
  }
  if (c->stage == 2) {
    u8 buf[64];
    u32 n = 0;
    int r = device_transfer(host_addr, 0, !c->in, buf, &n);
    if (r == TX_NAK || r == TX_NONE) return 0;
    if (r == TX_STALL) c->stage = 3;
    else c->stage = 4;
  }
  // Done (4) or stalled (3): on to the next thing.
  host_state = H_READY;
  host_next_step();
  return 1;
}

static void host_parse_cfg(void) {
  cdc_comm_if = ~0u;
  cdc_note_ep = cdc_in_ep = cdc_out_ep = 0;
  u32 cur_class = 0, cur_if = 0;
  for (u32 i = 0; i + 1 < host_cfg_len;) {
    u32 len = host_cfg[i], type = host_cfg[i + 1];
    if (len < 2 || i + len > host_cfg_len) break;
    if (type == 4 && len >= 9) {
      cur_if = host_cfg[i + 2];
      cur_class = host_cfg[i + 5];
      if (cur_class == 2 && cdc_comm_if == ~0u) cdc_comm_if = cur_if;
    } else if (type == 5 && len >= 7 && cur_class == 2 && cur_if == cdc_comm_if) {
      if (host_cfg[i + 2] & 0x80) cdc_note_ep = host_cfg[i + 2] & 15;
    } else if (type == 5 && len >= 7 && cur_class == 0x0a) {
      u32 ep = host_cfg[i + 2], attr = host_cfg[i + 3], size = host_cfg[i + 4] | host_cfg[i + 5] << 8;
      if ((attr & 3) == 2) {
        if ((ep & 0x80) && !cdc_in_ep) {
          cdc_in_ep = ep & 15;
          cdc_in_size = size;
        } else if (!(ep & 0x80) && !cdc_out_ep) {
          cdc_out_ep = ep & 15;
          cdc_out_size = size;
        }
      }
    }
    i += len;
  }
}

// What to do once the last control transfer is over.
static void host_next_step(void) {
  Ctrl *c = &host_ctrl;
  u32 ok = c->stage == 4;
  switch (host_step) {
    case S_DEV8:
      if (ok && c->done >= 8) host_ep0_size = c->data[7] ? c->data[7] : 8;
      host_step = S_SET_ADDR;
      ctrl_start(0x00, 5, (u16)host_new_addr, 0, 0, 0);
      return;
    case S_SET_ADDR:
      if (!ok) break;
      host_addr = host_new_addr;
      host_step = S_DEV;
      // The device gets 2 ms to take its new address.
      host_state = H_READY;
      host_wait = access_cycles() + ms_cycles(2);
      return;
    case S_DEV:
      host_step = S_CFG9;
      ctrl_start(0x80, 6, 0x0200, 0, 9, 0);
      return;
    case S_CFG9: {
      u32 total = ok && c->done >= 4 ? (c->data[2] | c->data[3] << 8) : 9;
      if (total > sizeof host_cfg) total = sizeof host_cfg;
      host_step = S_CFG;
      ctrl_start(0x80, 6, 0x0200, 0, (u16)total, 0);
      return;
    }
    case S_CFG:
      memcpy(host_cfg, c->data, c->done);
      host_cfg_len = c->done;
      host_parse_cfg();
      host_step = S_SET_CFG;
      ctrl_start(0x00, 9, host_cfg_len >= 6 ? host_cfg[5] : 1, 0, 0, 0);
      return;
    case S_SET_CFG:
      host_toggle_in = host_toggle_out = 0;
      if (cdc_comm_if == ~0u) {
        host_step = S_DONE;
        return;
      }
      host_step = S_LINE;
      {
        static const u8 coding[7] = {0x00, 0xc2, 0x01, 0x00, 0, 0, 8};  // 115200 8N1
        ctrl_start(0x21, 0x20, 0, (u16)cdc_comm_if, 7, coding);
      }
      return;
    case S_LINE:
      host_step = S_DTR;
      ctrl_start(0x21, 0x22, 3, (u16)cdc_comm_if, 0, 0);  // DTR and RTS
      return;
    case S_DTR:
      host_step = S_DONE;
      return;
  }
}

// Moves serial data each way, a packet at most; returns how long they took on the wire, or 0 if there were none.
static u64 host_bulk(void) {
  if (host_step != S_DONE || !cdc_in_ep) return 0;
  u64 took = 0;
  u8 buf[64];
  u32 n = 0;
  // The port's notifications (carrier and the like) are read, and not looked at.
  if (cdc_note_ep && device_transfer(host_addr, cdc_note_ep, 1, buf, &n) == TX_ACK) took += wire_cycles(n);
  if (device_transfer(host_addr, cdc_in_ep, 1, buf, &n) == TX_ACK) {
    for (u32 i = 0; i < n && ser_out_n < SER_CAP; i++) ser_out[ser_out_n++] = buf[i];
    took += wire_cycles(n);
  }
  if (ser_in_n && cdc_out_ep) {
    n = ser_in_n < cdc_out_size ? ser_in_n : cdc_out_size;
    if (n > 64) n = 64;
    for (u32 i = 0; i < n; i++) buf[i] = ser_in[(ser_in_h + i) % SER_CAP];
    if (device_transfer(host_addr, cdc_out_ep, 0, buf, &n) == TX_ACK) {
      ser_in_h = (ser_in_h + n) % SER_CAP;
      ser_in_n -= n;
      took += wire_cycles(n);
    }
  }
  return took;
}

static void usb_event(u64 t) {
  u64 next = ~0ull;
  // A frame starts every millisecond; firmware that asks is told so.
  if (host_state > H_RESET && t >= host_sof_at) {
    usb_sof_read = 1;
    host_sof_at = host_frame0 + (u64)(host_frame() + 1) * ms_cycles(1);
    update_irqs();
  }
  switch (host_state) {
    case H_DEBOUNCE:
      // Reset the bus for 10 ms.
      usb_sie_status |= 1u << 19;
      usb_addr_endp = 0;
      host_addr = 0;
      host_new_addr = 1;
      host_ep0_size = 8;
      host_state = H_RESET;
      usb_conn_changed = 1;
      update_irqs();
      next = t + ms_cycles(10);
      break;
    case H_RESET:
      usb_sie_status |= 1u << 16;  // CONNECTED
      host_frame0 = t;
      host_sof_at = t + ms_cycles(1);
      host_step = S_DEV8;
      ctrl_start(0x80, 6, 0x0100, 0, 8, 0);
      update_irqs();
      next = t + wire_cycles(8);
      break;
    case H_CTRL:
      // NAKed, it tries again in the next frame, or sooner if poked.
      next = t + (ctrl_run() ? wire_cycles(host_ep0_size) : ms_cycles(1));
      break;
    case H_READY:
      if (host_wait > t) {
        next = host_wait;
        break;
      }
      host_wait = 0;
      if (host_step == S_DEV) {
        ctrl_start(0x80, 6, 0x0100, 0, 18, 0);
        next = t + wire_cycles(8);
        break;
      }
      next = host_bulk();
      if (next) next += t;
      else next = cdc_in_ep ? t + ms_cycles(1) : ~0ull;
      break;
  }
  if (host_state > H_RESET && (usb_inte & (1u << 17)) && host_sof_at < next) next = host_sof_at;
  host_at(next);
}
