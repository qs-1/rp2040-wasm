// What the core does to go faster must change nothing a program or a circuit could see.
import { readFileSync } from 'node:fs';
import { expect, it } from 'vitest';
import { RP2040 } from '../src/index.mjs';

const rom = readFileSync('dist/bootrom-b2.bin');
const uf2 = readFileSync('tests/fixtures/micropython.uf2');
const jit = process.env.PICO_JIT !== '0';

/** MicroPython with `pins` watched, after `ms` with `code` pasted at its prompt: what it printed, every pin change, its state. */
async function run(code: string, { pins = 0, skip = true, ms = 600, speed = 0 } = {}) {
  const chip = await RP2040.create({ rom, jit });
  const x = chip.exports as any;
  x.rp_test_idle_skip(skip ? 1 : 0);
  chip.loadUf2(uf2);
  if (speed) chip.cpuSpeed = speed;
  chip.usb(true);
  x.rp_pins_seen(pins, 0);
  const edges: number[] = [];
  (chip as any).drain = () => {
    const n = x.rp_rec_n();
    const w = new Uint32Array(x.memory.buffer, x.rp_recs(), n * 8);
    for (let i = 0; i < n; i++) edges.push(w[i * 8], w[i * 8 + 3] & pins, w[i * 8 + 4] & pins);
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
  return { said: said.slice(0, -1), edges, regs, cycles: chip.cycles };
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
