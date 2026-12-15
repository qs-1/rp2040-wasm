// What the CPU side (rp2040.c) and the peripherals (chip/*.c) share. Everything is
// one translation unit: rp2040.c includes the peripheral files near its end.

// The moment of the current peripheral access or event, in clk_sys cycles.
static u64 when;
INLINE u64 access_cycles(void) { return cur ? cur->cycles : when; }

// What SIO's GPIO registers drive, and what the pins read (after pads and overrides).
static u32 gpio_out, gpio_oe, pin_in;
static u32 gpio_in(void);  // pin_in, with SPI words worked out on demand brought up to now

// A read that changed something (it took a word off a FIFO, say) counts as a store: a loop that makes it isn't
// only waiting, however alike its rounds look (idle_seen).
INLINE void took(void) { if (cur) cur->stores++; }

static u32 periph_read(u32 a);
static void periph_write(u32 a, u32 v);
static u32 xip_ctrl_read(u32 off);
static void xip_ctrl_write(u32 off, u32 v);
static u32 ssi_read(u32 off);
static void ssi_write(u32 off, u32 v);
static u32 qspi_in(void);
static void update_irqs(void);
static u32 core_lines(Core *c);
static void pins_refresh(void);
// SPI words worked out on demand (serial.c): when the soonest of them is due, and going through those due by `t`.
static u64 spi_due = ~0ull;
static void spi_catchup(u64 t);
INLINE void spi_upto(u64 t) { if (spi_due <= t) spi_catchup(t); }
static void flash_invalidate(u32 off, u32 n);
static int traces_touch(u32 off, u32 n);
static void traces_undo(void);
static void jit_forget(void);
static void sio_write(Core *c, u32 a, u32 v);
static u32 sio_read(Core *c, u32 a);
static u32 ppb_read(Core *c, u32 a);
static void ppb_write(Core *c, u32 a, u32 v);

// A reset the chip asked for: carried out at the end of the stretch being run.
enum { RESET_NONE = 0, RESET_SYSTEM, RESET_WATCHDOG };
static void reset_request(int kind);

static u32 dma_bus_read(u32 a, u32 size);
static void dma_bus_write(u32 a, u32 v, u32 size);
static void dma_kick(void);
static void dma_kick_dreq(u32 a, u32 b);
static int dma_dreq(u32 treq);
static int dma_uses(u32 treq);
static u32 dma_on_spi(int i);
static int dma_feeds_spi(int i);
static u32 dma_left(int k);
static void dma_feed(int k);
static void spi_settle(void);
static void usb_ram_stored(u32 off);
static void cross_wake(void);
