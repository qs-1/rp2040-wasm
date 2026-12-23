// What the core does to go faster must change nothing a program or a circuit could see.
import { readFileSync } from 'node:fs';
import { expect, it } from 'vitest';
import { RP2040 } from '../src/index.mjs';

const rom = readFileSync('dist/bootrom-b2.bin');
const uf2 = readFileSync('tests/fixtures/micropython.uf2');
const jit = process.env.PICO_JIT !== '0';

/**
 * MicroPython with `pins` watched, after `ms` with `code` pasted at its prompt: what it printed, every pin change (and with
 * `tap`, every word on SPI0), its state.
 */
async function run(code: string, { pins = 0, skip = true, ms = 600, speed = 0, tap = false } = {}) {
  const chip = await RP2040.create({ rom, jit });
  const x = chip.exports as any;
  x.rp_test_idle_skip(skip ? 1 : 0);
  chip.loadUf2(uf2);
  if (speed) chip.cpuSpeed = speed;
  chip.usb(true);
  x.rp_pins_seen(pins, 0);
  if (tap) x.rp_tap(0, 1, 18, 19, 31);
  const edges: number[] = [];
  const bytes: number[] = [];
  (chip as any).drain = () => {
    const n = x.rp_rec_n();
    const w = new Uint32Array(x.memory.buffer, x.rp_recs(), n * 8);
    for (let i = 0; i < n; i++)
      if (w[i * 8 + 5] === 1) bytes.push(w[i * 8 + 7]);
      else edges.push(w[i * 8], w[i * 8 + 3] & pins, w[i * 8 + 4] & pins);
    x.rp_rec_clear();
  };
  for (let i = 0; i < 1000; i++) chip.run(1000);
  chip.serialRead();
  chip.serialWrite(`\x05${code}\nprint('-end-')\n\x04`);
  for (let i = 0; i < ms; i++) chip.run(1000);
  const out = new TextDecoder().decode(chip.serialRead()).split('\r\n');
  const regs = [0, 1].flatMap((c) => Array.from({ length: 16 }, (_, r) => x.rp_core_reg(c, r) >>> 0));
  const said = out.filter((l) => l && !l.startsWith('===') && !l.startsWith('paste mode') && !l.startsWith('>>>'));
  expect(said.at(-1)).toBe('-end-');
  const words = Array.from({ length: bytes.length >> 1 }, (_, i) => (bytes[2 * i] << 8) | bytes[2 * i + 1]);
  return { said: said.slice(0, -1), edges, words, regs, cycles: chip.cycles };
}

it('skipping the rounds of a loop that waits leaves everything as running them does', async () => {
  // Both cores, a timer, sleeps (WFE), the flash's busy flag, SPI, a UART and the ADC.
  const code = `
import machine, time, _thread
from machine import Pin, ADC, SPI, UART, Timer
n = [0]
def tick(t): n[0] += 1
tm = Timer(freq=500, mode=Timer.PERIODIC, callback=tick)
def other(led, sleep):
    for i in range(40):
        led.toggle(); sleep(37)
def main():
    _thread.start_new_thread(other, (Pin(2, Pin.OUT), time.sleep_us))
    spi = SPI(0, baudrate=1_000_000, sck=Pin(18), mosi=Pin(19), miso=Pin(16))
    u = UART(1, 115200, tx=Pin(4), rx=Pin(5))
    f = open('x.txt', 'w'); f.write('hello' * 20); f.close()
    for i in range(8):
        spi.write(bytes(range(i)))
        u.write('hi')
        ADC(4).read_u16()
        time.sleep_ms(2)
main()
tm.deinit()
print(n[0] > 5)`;
  const pins = (1 << 2) | (1 << 4) | (1 << 18) | (1 << 19);
  const a = await run(code, { pins }),
    b = await run(code, { pins, skip: false });
  expect(a.said).toEqual(['True']);
  expect(a.edges.length).toBeGreaterThan(300);
  expect(a).toEqual(b);
});

it('a loop that empties a FIFO is not one that waits', async () => {
  // SPI looped back, eight zero words received: the loop reads the same flag and the same word each time round.
  const out = await run(`
from machine import mem32, Pin, SPI
import time
spi = SPI(0, baudrate=8_000_000, sck=Pin(18), mosi=Pin(19), miso=Pin(16))
S = 0x4003c000
mem32[S + 4] = 0; mem32[S + 4] = 3
for i in range(8): mem32[S + 8] = 0
time.sleep_us(50)
@micropython.asm_thumb
def drain(r0):
    ldr(r4, [r0, 0])
    ldr(r4, [r0, 4])
    mov(r3, 0x40)
    lsl(r3, r3, 24)
    mov(r1, 0x3c)
    lsl(r1, r1, 12)
    orr(r3, r1)
    mov(r5, 4)
    mov(r6, 0x40)
    lsl(r6, r6, 24)
    mov(r1, 0x54)
    lsl(r1, r1, 12)
    orr(r6, r1)
    ldr(r4, [r6, 0x28])
    label(LOOP)
    ldr(r1, [r3, 0x0c])
    tst(r1, r5)
    beq(END)
    ldr(r1, [r3, 0x08])
    b(LOOP)
    label(END)
    ldr(r0, [r6, 0x28])
    sub(r0, r0, r4)
print(drain(bytearray(8)))`);
  expect(Number(out.said[0])).toBeLessThanOrEqual(2);
});

it('SPI looks the same to the program whether or not anything follows its pins', async () => {
  // The clock pin as GPIO_IN reads it while a word goes out, its edges counted by GPIO interrupts and by PIO, and
  // the time words take.
  const code = `
from machine import mem32, Pin, SPI
import time, rp2, array
spi = SPI(0, baudrate=500_000, sck=Pin(18), mosi=Pin(19), miso=Pin(16))
S = 0x4003c000
@micropython.viper
def sample(b, n: int):
    p = ptr32(b); g = ptr32(0xd0000004); d = ptr32(0x4003c008)
    d[0] = 0xa5; d[0] = 0x3c
    for i in range(n): p[i] = (g[0] >> 18) & 3
b = array.array('I', [0] * 200)
sample(b, 200)
print(''.join(str(v) for v in b))
def words():
    t = time.ticks_us()
    for i in range(20): mem32[S + 8] = i; time.sleep_us(3)
    while mem32[S + 12] & 16: pass
    return time.ticks_diff(time.ticks_us(), t)
print(words())
n = [0]
def edge(p): n[0] += 1
spi.init(baudrate=10_000)
k = Pin(18); _ = k.irq(edge, Pin.IRQ_RISING, hard=True)
mem32[0x40014000 + 8 * 18 + 4] = 1
mem32[S + 8] = 0x55; time.sleep_ms(2)
_ = k.irq(None); print(n[0])
@rp2.asm_pio()
def count():
    label('n'); wait(0, gpio, 18); wait(1, gpio, 18); jmp(x_dec, 'n')
sm = rp2.StateMachine(0, count, freq=125_000_000); sm.exec('set(x, 31)'); _ = sm.active(1)
for i in range(3): mem32[S + 8] = 0x0f
time.sleep_ms(5); _ = sm.active(0); sm.exec('mov(isr, x)'); sm.exec('push()'); print(31 - sm.get())`;
  const seen = await run(code, { pins: (1 << 18) | (1 << 19) }),
    unseen = await run(code);
  expect(unseen.said).toEqual(seen.said);
  expect(unseen.said[0]).toMatch(/1.*0.*1/);
  expect(unseen.said.slice(2)).toEqual(['8', '24']);
});

it('a screen fed by one core while the other works gets every command as a command', async () => {
  // Core 1 sends a command with DC low and data with it high, over and over; core 0 changes another pin meanwhile.
  const chip = await RP2040.create({ rom, jit });
  const x = chip.exports as any;
  chip.loadUf2(uf2);
  chip.usb(true);
  x.rp_tap(0, 1, 18, 19, 17);
  x.rp_pins_seen((1 << 16) | (1 << 17), 0);
  let dc = 0;
  const wrong: string[] = [];
  let words = 0;
  (chip as any).drain = () => {
    const n = x.rp_rec_n();
    const w = new Uint32Array(x.memory.buffer, x.rp_recs(), n * 8);
    for (let i = 0; i < n; i++) {
      if (w[i * 8 + 5] === 1) {
        words++;
        const v = w[i * 8 + 7] & 0xff;
        if ((v === 0x2c) !== !dc) wrong.push(`${v.toString(16)} with DC ${dc}`);
      } else dc = (w[i * 8 + 3] >> 16) & 1;
    }
    x.rp_rec_clear();
  };
  for (let i = 0; i < 1000; i++) chip.run(1000);
  chip.serialWrite(`\x05
from machine import Pin, SPI
import _thread
spi = SPI(0, baudrate=8_000_000, sck=Pin(18), mosi=Pin(19), miso=Pin(4))
dc = Pin(16, Pin.OUT, value=1); cs = Pin(17, Pin.OUT, value=0); led = Pin(2, Pin.OUT)
@micropython.viper
def screen():
    d = ptr32(0x4003c008); s = ptr32(0x4003c00c); on = ptr32(0xd0000014); off = ptr32(0xd0000018)
    for i in range(2000):
        while s[0] & 16: pass
        off[0] = 0x10000
        d[0] = 0x2c
        while s[0] & 16: pass
        on[0] = 0x10000
        for k in range(6): d[0] = k + 1
@micropython.viper
def blink():
    flip = ptr32(0xd000001c)
    for i in range(200000): flip[0] = 4
_ = _thread.start_new_thread(screen, ())
blink()
print('-end-')
\x04`);
  for (let i = 0; i < 400; i++) chip.run(1000);
  expect(words).toBeGreaterThanOrEqual(14000);
  expect(wrong.slice(0, 5)).toEqual([]);
});

it('a part that reads on the rising clock gets what was on the wire just before it, in every SPI mode', async () => {
  const chip = await RP2040.create({ rom, jit });
  chip.loadUf2(uf2);
  chip.usb(true);
  const got: number[] = [];
  (chip as any).drain = () => {
    const x = chip.exports as any;
    const w = new Uint32Array(x.memory.buffer, x.rp_recs(), x.rp_rec_n() * 8);
    for (let i = 0; i < w.length; i += 8) if (w[i + 5] === 1) got.push(w[i + 7] & 0xff);
    x.rp_rec_clear();
  };
  chip.run(1_000_000);
  const sent = [0xa5, 0x01, 0x80, 0x7e, 0xc3, 0xff, 0x00, 0x5b];
  const send = (polarity: number, phase: number): number[] => {
    chip.serialWrite(
      `from machine import Pin, SPI; s = SPI(0, baudrate=1_000_000, polarity=${polarity}, phase=${phase}, sck=Pin(18), mosi=Pin(19), miso=Pin(16))\r`,
    );
    chip.run(50_000);
    // The clock went to its resting level, which can be an edge of its own: the part starts from here, as its select would have it.
    chip.tap(0, { mode: 'serial', clock: 18, data: 19, select: 31 });
    got.length = 0;
    chip.serialWrite(`s.write(bytes([${sent}]))\r`);
    chip.run(50_000);
    return got.slice();
  };
  expect(send(0, 0), 'mode 0').toEqual(sent);
  expect(send(1, 1), 'mode 3').toEqual(sent);
  expect(send(1, 0), 'mode 2').toEqual(sent);
  // In mode 1 the data changes as the clock rises, so each bit is read one late.
  expect(send(0, 1).slice(1), 'mode 1').toEqual(sent.slice(1).map((v, i) => ((sent[i] & 1) << 7) | (v >> 1)));
});

it('slower cores leave the clock, the timers and the peripherals as they are', async () => {
  // A PWM pin, a timer's interrupts and a UART, with the program counting as fast as it can meanwhile.
  const code = `
import time
from machine import Pin, PWM, Timer, UART
n = [0]
def tick(t): n[0] += 1
p = PWM(Pin(2)); p.freq(5000); p.duty_u16(20000)
u = UART(1, 115200, tx=Pin(4), rx=Pin(5))
def main():
    tm = Timer(freq=100, mode=Timer.PERIODIC, callback=tick)
    t0 = time.ticks_us(); k = 0
    while time.ticks_diff(time.ticks_us(), t0) < 200_000: k += 1
    n0 = n[0]; tm.deinit(); u.write('hello')
    print(k, n0)
main()`;
  const pins = (1 << 2) | (1 << 4);
  const whole = await run(code, { pins }),
    half = await run(code, { pins, speed: 0.5 }),
    again = await run(code, { pins, speed: 1 });
  expect(again).toEqual(whole);
  const [k, ticks] = whole.said[0].split(' ').map(Number);
  const [k2, ticks2] = half.said[0].split(' ').map(Number);
  expect(k2 / k).toBeGreaterThan(0.45);
  expect(k2 / k).toBeLessThan(0.55);
  expect(Math.abs(ticks2 - ticks)).toBeLessThanOrEqual(1);
  // The PWM's and the UART's edges are as far apart as before.
  const gaps = (r: typeof whole, pin: number) => {
    const at: number[] = [];
    let was = 0;
    for (let i = 0; i < r.edges.length; i += 3) {
      const level = (r.edges[i + 1] >> pin) & 1;
      if (level !== was) at.push(r.edges[i]);
      was = level;
    }
    return at.map((t, i) => t - (at[i - 1] ?? t));
  };
  expect(gaps(half, 2).slice(100, 400)).toEqual(gaps(whole, 2).slice(100, 400));
  expect(gaps(half, 4).slice(-20)).toEqual(gaps(whole, 4).slice(-20));
}, 60_000);

it('every word of rows DMA gives a busy SPI port gets out, in order', async () => {
  // Each row is started as soon as the last one's transfers are done, with words of it still in the port's FIFO, by a
  // loop that takes a little longer each time, while another channel copies at a pace of its own.
  const code = `
import array, uctypes
from machine import Pin, SPI
spi = SPI(0, baudrate=31_250_000, sck=Pin(18), mosi=Pin(19))
rows = array.array('H', range(160 * 8 + 4))
@micropython.viper
def send(at: int, n: int):
    cr0 = ptr32(0x4003c000); ch = ptr32(0x50000000 + 0x40 * 5)
    cr0[0] = (cr0[0] & 0xff00) | 15
    cr0[9] = 2
    ch[1] = int(0x4003c008)
    ch[0xb8] = 1 << 16 | 97 # TIMER0
    ch[16] = at; ch[17] = at + 2560; ch[18] = 1000000; ch[19] = 1 | 2 << 2 | 6 << 11 | 0x3b << 15
    for y in range(n):
        while ch[3] & 0x1000000: pass
        for k in range(y % 37): pass
        ch[0] = at + (y & 7) * 320
        ch[2] = 160
        ch[3] = 1 | 1 << 2 | 1 << 4 | 5 << 11 | 16 << 15
    while ch[3] & 0x1000000: pass
    while cr0[3] & 16: pass
send(uctypes.addressof(rows), 2000)`;
  for (const speed of [1, 0.6, 0.35]) {
    const { words } = await run(code, { speed, tap: true, ms: 800 });
    const sent = words.slice(-2000 * 160);
    expect(sent.length).toBe(2000 * 160);
    expect(sent.findIndex((w, i) => w !== i % (160 * 8))).toBe(-1);
  }
}, 60_000);

it('PIO sees the pins one core moves while the other asks PIO what it saw', async () => {
  const chip = await RP2040.create({ rom, jit });
  const write = (at: number, code: number[]) => code.forEach((h, i) => chip.write(at + 2 * i, h, 2));
  chip.loadUf2(uf2);
  chip.halt(0);
  chip.halt(1);
  chip.write(0x4000c000, 0); // everything out of reset
  // PIO0 counts pulses on GPIO2, down from 0 in x: wait 1; wait 0; jmp x--, 0; the mov and push are forced later.
  [0x20a0, 0x2020, 0x0040].forEach((ins, i) => chip.write(0x50200048 + 4 * i, ins));
  chip.write(0x502000cc, 2 << 12); // wrap 2 to 0
  chip.write(0x502000dc, 2 << 15); // IN_BASE
  chip.write(0x40014014, 5); // GPIO2: SIO
  chip.write(0xd0000024, 4, 4, 0); // and an output
  chip.write(0x50200000, 1);
  // Core 0 polls PIO's FIFO levels: ldr r1, [r0, #12]; b .-2
  write(0x20001000, [0x68c1, 0xe7fd]);
  // Core 1 makes 100 pulses, 900 cycles each way: str r1, [r0, #0x1c] (GPIO_OUT_XOR); movs r2, #225; lsls r2, #1; subs r2, #1; bne; subs r3, #1; bne; b .
  write(0x20002000, [0x61c1, 0x22e1, 0x0052, 0x3a01, 0xd1fd, 0x3b01, 0xd1f8, 0xe7fe]);
  chip.setReg(0, 0, 0x50200000);
  chip.setReg(1, 0, 0xd0000000);
  chip.setReg(1, 1, 4);
  chip.setReg(1, 3, 200);
  for (const core of [0, 1] as const) {
    chip.setReg(core, 19, 1);
    chip.setReg(core, 15, 0x20001000 + 0x1000 * core);
    chip.halt(core, false);
  }
  chip.runCycles(400_000);
  chip.write(0x502000d8, 0xa0c1); // mov isr, x
  chip.write(0x502000d8, 0x8000); // push
  expect(-chip.read(0x50200020) >>> 0).toBe(100);
});

it('PIO sees its own pins at every moment, whatever a core does to others meanwhile', async () => {
  const chip = await RP2040.create({ rom, jit });
  chip.loadUf2(uf2);
  chip.halt(0);
  chip.halt(1);
  chip.write(0x4000c000, 0);
  // State machine 0: a square wave of 64 cycles on GPIO2. Machine 1 counts its pulses, down from 0 in x.
  [0xff01, 0xff00, 0x20a0, 0x2020, 0x0042].forEach((ins, i) => chip.write(0x50200048 + 4 * i, ins));
  chip.write(0x502000cc, 1 << 12); // wrap 1 to 0
  chip.write(0x502000dc, (1 << 26) | (2 << 5)); // SET: one pin from GPIO2
  chip.write(0x502000d8, 0xe081); // set pindirs, 1
  chip.write(0x502000e4, (4 << 12) | (2 << 7)); // wrap 4 to 2
  chip.write(0x502000f4, 2 << 15); // IN_BASE
  chip.write(0x502000f0, 2); // jmp 2
  chip.write(0x40014014, 6); // GPIO2: PIO0
  chip.write(0x4001401c, 5); // GPIO3: SIO
  chip.write(0xd0000024, 8, 4, 0);
  // Core 0 toggles GPIO3: str r1, [r0, #0x1c]; b .-2
  [0x61c1, 0xe7fd].forEach((h, i) => chip.write(0x20001000 + 2 * i, h, 2));
  chip.setReg(0, 0, 0xd0000000);
  chip.setReg(0, 1, 8);
  chip.setReg(0, 19, 1);
  chip.setReg(0, 15, 0x20001000);
  const edges: number[] = [];
  chip.watch((1 << 2) | (1 << 3));
  chip.onChange = (c) => edges.push(c.timeUs);
  chip.write(0x50200000, 3);
  chip.halt(0, false);
  chip.runCycles(64_000);
  chip.write(0x502000f0, 0xa0c1); // mov isr, x
  chip.write(0x502000f0, 0x8000); // push
  const count = -chip.read(0x50200024) >>> 0;
  expect(Math.abs(count - 1000)).toBeLessThan(2);
  expect(edges.every((t, i) => !i || t >= edges[i - 1])).toBe(true); // told in order
});

it('the time never jumps, a cycle at a time through a program setting up its clocks', async () => {
  const chip = await RP2040.create({ rom, jit });
  chip.loadUf2(uf2);
  let [was, most, least] = [0, 0, 0];
  for (let i = 0; i < 120_000; i++) {
    chip.exports.rp_run(1);
    const now = chip.timeUs;
    most = Math.max(most, now - was);
    least = Math.min(least, now - was);
    was = now;
  }
  expect(chip.clockHz).toBeGreaterThan(100e6); // it got through that
  expect(most).toBeLessThan(1);
  expect(least).toBeGreaterThan(-1);
});
