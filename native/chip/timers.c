// The 1 MHz timer with its four alarms, the watchdog, and the real-time clock.

// ---------------------------------------------------------------- timer

static u32 timer_alarm[4], timer_armed, timer_intr, timer_inte, timer_intf;
static u32 timer_latched_hi, timer_pending_hi;
// What the count is ahead of the chip's own time, in microseconds: writing the count (TIMELW) sets it, so the
// chip's time, which the host reads, goes on as it was.
static u64 timer_skew;
static u32 timer_paused, timer_dbgpause;
static u64 timer_held;  // where the count stands while it's paused

static u64 timer_now_us(void) { return timer_paused ? timer_held : cycles_to_us(access_cycles()) + timer_skew; }
static void timer_set(u64 t) {
  timer_held = t;
  timer_skew = t - cycles_to_us(access_cycles());
}
// The cycle at which the count reaches `tus` (or the time base's, if it has by then). The skew may be "negative",
// so the difference is taken round 2^64.
static u64 timer_at(u64 tus) {
  long long h = (long long)(tus - timer_skew);
  return h <= (long long)time_base_us ? time_base_cycles : us_to_cycles((u64)h);
}

static void timer_reset(void) {
  timer_set(0);
  timer_paused = 0;
  timer_dbgpause = 7;
  memset(timer_alarm, 0, sizeof timer_alarm);
  timer_armed = timer_intr = timer_inte = timer_intf = 0;
  timer_latched_hi = timer_pending_hi = 0;
  ev_set(EV_TIMER, ~0ull);
}

static u32 timer_irq(void) { return (timer_intr & timer_inte) | timer_intf; }

// When the soonest armed alarm goes off (it matches the low 32 bits of the count).
static void timer_schedule(void) {
  u64 best = ~0ull;
  if (timer_armed && !timer_paused) {
    u64 us = timer_now_us();
    u32 lo = (u32)us;
    for (int i = 0; i < 4; i++) {
      if (!((timer_armed >> i) & 1)) continue;
      u32 d = timer_alarm[i] - lo;
      u64 at = timer_at(us + (d ? d : 0x100000000ull));
      if (at < best) best = at;
    }
  }
  ev_set(EV_TIMER, best);
}

static void timer_fire_due(void) {
  u32 lo = (u32)timer_now_us();
  for (int i = 0; i < 4; i++)
    if (((timer_armed >> i) & 1) && timer_alarm[i] == lo) {
      timer_armed &= ~(1u << i);
      timer_intr |= 1u << i;
    }
}

static void timer_event(u64 t) {
  (void)t;
  timer_fire_due();
  update_irqs();
  timer_schedule();
}

static u32 timer_read(u32 r) {
  u64 t = timer_now_us();
  switch (r) {
    case 0x08: return timer_latched_hi;
    case 0x0c:
      if (!peeking) timer_latched_hi = (u32)(t >> 32);
      return (u32)t;
    case 0x10: case 0x14: case 0x18: case 0x1c: return timer_alarm[(r - 0x10) >> 2];
    case 0x20: return timer_armed;
    case 0x24: return (u32)(t >> 32);
    case 0x28: return (u32)t;
    case 0x2c: return timer_dbgpause;
    case 0x30: return timer_paused;
    case 0x34: return timer_intr;
    case 0x38: return timer_inte;
    case 0x3c: return timer_intf;
    case 0x40: return timer_irq();
  }
  return 0;
}

static void timer_write(u32 r, u32 v) {
  switch (r) {
    case 0x00: timer_pending_hi = v; break;
    case 0x04:
      // TIMELW after TIMEHW: the count takes the new value.
      timer_set(((u64)timer_pending_hi << 32) | v);
      break;
    case 0x10: case 0x14: case 0x18: case 0x1c: {
      int i = (int)(r - 0x10) >> 2;
      timer_alarm[i] = v;
      timer_armed |= 1u << i;
      break;
    }
    case 0x20: timer_armed &= ~wr_v; break;
    case 0x2c: timer_dbgpause = v & 6; break;
    case 0x30:
      timer_set(timer_now_us());
      timer_paused = v & 1;
      break;
    case 0x34: timer_intr &= ~wr_v; break;
    case 0x38: timer_inte = v & 0xf; break;
    case 0x3c: timer_intf = v & 0xf; break;
  }
  update_irqs();
  timer_schedule();
}

// ---------------------------------------------------------------- watchdog

static u32 wd_ctrl, wd_load, wd_reason, wd_scratch[8], wd_tick = 0x200;
static u64 wd_due_us;  // when it bites, in timer microseconds

static void wdog_schedule(void) {
  ev_set(EV_WDOG, (wd_ctrl & (1u << 30)) ? us_to_cycles(wd_due_us) : ~0ull);  // chip microseconds, not the count's
}

static void wdog_event(u64 t) {
  (void)t;
  wd_reason = 1;  // TIMER
  reset_request(RESET_WATCHDOG);
}

static u32 wdog_read(u32 r) {
  switch (r) {
    case 0x00: {
      u32 left = 0;
      if (wd_ctrl & (1u << 30)) {
        u64 us = cycles_to_us(access_cycles());
        // RP2040-E1: it counts down twice a microsecond.
        left = us < wd_due_us ? (u32)((wd_due_us - us) * 2) : 0;
      }
      return (wd_ctrl & 0xff000000u) | (left & 0xffffff);
    }
    case 0x04: return 0;
    case 0x08: return wd_reason;
    case 0x2c: return wd_tick | ((wd_tick >> 9) & 1) << 10;
  }
  if (r >= 0x0c && r < 0x2c) return wd_scratch[(r - 0x0c) >> 2];
  return 0;
}

static void wdog_write(u32 r, u32 v) {
  u64 us = cycles_to_us(access_cycles());
  switch (r) {
    case 0x00: {
      u32 was = wd_ctrl;
      wd_ctrl = v & 0x7f000000u;
      if ((v & (1u << 30)) && !(was & (1u << 30)) && wd_due_us < us) wd_due_us = us + wd_load / 2;
      if (v & (1u << 31)) {
        wd_reason = 2;  // FORCE
        reset_request(RESET_WATCHDOG);
      }
      break;
    }
    case 0x04:
      wd_load = v & 0xffffff;
      wd_due_us = us + wd_load / 2;
      break;
    case 0x2c: wd_tick = v & 0x3ff; break;
  }
  if (r >= 0x0c && r < 0x2c) wd_scratch[(r - 0x0c) >> 2] = v;
  wdog_schedule();
}

// ---------------------------------------------------------------- RTC

// The date and time as fields, as the chip keeps them; it ticks once a second of clk_rtc.
static u32 rtc_clkdiv, rtc_setup0, rtc_setup1, rtc_ctrl, rtc_irq0, rtc_irq1, rtc_inte, rtc_intf;
static u32 rtc_year, rtc_month, rtc_day, rtc_dotw, rtc_hour, rtc_min, rtc_sec;
static u32 rtc_match;  // the alarm matched at the last tick
static u64 rtc_next;

// It takes every fourth year for a leap year; software says when one isn't (FORCE_NOTLEAPYEAR).
static int rtc_leap(u32 y) { return !(rtc_ctrl & (1u << 8)) && y % 4 == 0; }
static u32 rtc_days(u32 y, u32 m) {
  static const u8 d[12] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
  return m == 2 && rtc_leap(y) ? 29 : (m >= 1 && m <= 12 ? d[m - 1] : 31);
}

static void rtc_check_match(void) {
  u32 a = rtc_irq0, b = rtc_irq1;
  int on = (a >> 28) & 1;
  int ok = on;
  if (ok && (a & (1u << 26)) && ((a >> 12) & 0xfff) != rtc_year) ok = 0;
  if (ok && (a & (1u << 25)) && ((a >> 8) & 15) != rtc_month) ok = 0;
  if (ok && (a & (1u << 24)) && (a & 31) != rtc_day) ok = 0;
  if (ok && (b & (1u << 31)) && ((b >> 24) & 7) != rtc_dotw) ok = 0;
  if (ok && (b & (1u << 30)) && ((b >> 16) & 31) != rtc_hour) ok = 0;
  if (ok && (b & (1u << 29)) && ((b >> 8) & 63) != rtc_min) ok = 0;
  if (ok && (b & (1u << 28)) && (b & 63) != rtc_sec) ok = 0;
  rtc_match = ok;
  update_irqs();
}

static u32 rtc_irq(void) { return ((rtc_match & rtc_inte) | rtc_intf) & 1; }

static void rtc_schedule(void) {
  if (!(rtc_ctrl & 1) || !clk_hz[CK_RTC]) {
    ev_set(EV_RTC, ~0ull);
    return;
  }
  ev_set(EV_RTC, rtc_next);
}

static void rtc_event(u64 t) {
  if (++rtc_sec >= 60) {
    rtc_sec = 0;
    if (++rtc_min >= 60) {
      rtc_min = 0;
      if (++rtc_hour >= 24) {
        rtc_hour = 0;
        rtc_dotw = (rtc_dotw + 1) % 7;
        if (++rtc_day > rtc_days(rtc_year, rtc_month)) {
          rtc_day = 1;
          if (++rtc_month > 12) {
            rtc_month = 1;
            rtc_year++;
          }
        }
      }
    }
  }
  rtc_check_match();
  rtc_next = t + sys_cycles((u64)rtc_clkdiv + 1, clk_hz[CK_RTC]);
  rtc_schedule();
}

static u32 rtc_read(u32 r) {
  switch (r) {
    case 0x00: return rtc_clkdiv;
    case 0x04: return rtc_setup0;
    case 0x08: return rtc_setup1;
    case 0x0c: return (rtc_ctrl & ~2u) | ((rtc_ctrl & 1) << 1);
    case 0x10: return rtc_irq0 | (rtc_irq0 >> 28 & 1) << 29;
    case 0x14: return rtc_irq1;
    case 0x18: return (rtc_year << 12) | (rtc_month << 8) | rtc_day;
    case 0x1c: return (rtc_dotw << 24) | (rtc_hour << 16) | (rtc_min << 8) | rtc_sec;
    case 0x20: return rtc_match;
    case 0x24: return rtc_inte;
    case 0x28: return rtc_intf;
    case 0x2c: return rtc_irq();
  }
  return 0;
}

static void rtc_write(u32 r, u32 v) {
  switch (r) {
    case 0x00: rtc_clkdiv = v & 0xffff; break;
    case 0x04: rtc_setup0 = v & 0xffff1f; break;
    case 0x08: rtc_setup1 = v & 0x71f3f3f; break;
    case 0x0c:
      if (v & (1u << 4)) {
        rtc_year = (rtc_setup0 >> 12) & 0xfff;
        rtc_month = (rtc_setup0 >> 8) & 15;
        rtc_day = rtc_setup0 & 31;
        rtc_dotw = (rtc_setup1 >> 24) & 7;
        rtc_hour = (rtc_setup1 >> 16) & 31;
        rtc_min = (rtc_setup1 >> 8) & 63;
        rtc_sec = rtc_setup1 & 63;
      }
      if ((v & 1) && !(rtc_ctrl & 1)) rtc_next = access_cycles() + sys_cycles((u64)rtc_clkdiv + 1, clk_hz[CK_RTC]);
      rtc_ctrl = v & 0x101;
      break;
    case 0x10: rtc_irq0 = v & 0x17ffff1f; break;
    case 0x14: rtc_irq1 = v & 0xf71f3f3f; break;
    case 0x24: rtc_inte = v & 1; break;
    case 0x28: rtc_intf = v & 1; break;
  }
  rtc_check_match();
  rtc_schedule();
}

static void rtc_reset(void) {
  rtc_clkdiv = rtc_setup0 = rtc_setup1 = rtc_ctrl = rtc_irq0 = rtc_irq1 = rtc_inte = rtc_intf = 0;
  rtc_year = rtc_month = rtc_day = rtc_dotw = rtc_hour = rtc_min = rtc_sec = 0;
  rtc_match = 0;
  ev_set(EV_RTC, ~0ull);
}
