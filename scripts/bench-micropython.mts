// Real firmware: MicroPython counting in a busy loop for 4 s of chip time, on this core (interpreted and with the
// JIT) and on rp2040js (from tests/rp2040js, after npm test has fetched it, set up as its own demo does). The fair
// measure is loops per second of real time: the two emulators don't count chip time quite alike.
//   npm run bench:micropython
import { existsSync, readFileSync } from 'node:fs';
import { RP2040 } from '../src/index.mjs';

const uf2 = readFileSync(new URL('../tests/fixtures/micropython.uf2', import.meta.url));
const LOOP =
  '\x05import time\nt=time.ticks_ms()\nn=0\nwhile time.ticks_diff(time.ticks_ms(), t) < 4000:\n    n += 1\nprint("n", n)\n\x04';
const DONE = /\nn (\d+)/;

async function ours(jit: boolean) {
  const chip = await RP2040.create({ jit });
  chip.loadUf2(uf2);
  chip.usb(true);
  const dec = new TextDecoder();
  let out = '';
  while (!out.includes('>>> ')) {
    chip.run(10_000);
    out += dec.decode(chip.serialRead());
  }
  chip.serialWrite(LOOP);
  out = '';
  const t0 = performance.now();
  const c0 = chip.timeUs;
  while (!DONE.test(out)) {
    chip.run(10_000);
    out += dec.decode(chip.serialRead());
  }
  return { wall: (performance.now() - t0) / 1000, chip: (chip.timeUs - c0) / 1e6, loops: Number(out.match(DONE)![1]) };
}

async function rp2040js() {
  const dir = new URL('../tests/rp2040js/rp2040js/', import.meta.url);
  if (!existsSync(new URL('src/rp2040.ts', dir))) return null;
  const { RP2040: JS } = await import(new URL('src/rp2040.ts', dir).href);
  const { SimulationClock } = await import(new URL('src/clock/simulation-clock.ts', dir).href);
  const { USBCDC } = await import(new URL('src/usb/cdc.ts', dir).href);
  const { ConsoleLogger, LogLevel } = await import(new URL('src/utils/logging.ts', dir).href);
  const { bootromB1 } = await import(new URL('demo/bootrom.ts', dir).href);
  const clock = new SimulationClock();
  const mcu = new JS(clock);
  mcu.loadBootrom(bootromB1);
  mcu.logger = new ConsoleLogger(LogLevel.Error);
  for (let o = 0; o + 512 <= uf2.length; o += 512)
    mcu.flash.set(uf2.subarray(o + 32, o + 32 + uf2.readUInt32LE(o + 16)), uf2.readUInt32LE(o + 12) - 0x10000000);
  mcu.core.PC = 0x10000000;
  const cdc = new USBCDC(mcu.usbCtrl);
  let out = '';
  cdc.onDeviceConnected = () => cdc.sendSerialByte(13);
  cdc.onSerialData = (b: Uint8Array) => (out += new TextDecoder().decode(b));
  // its Simulator's loop, at 125 MHz
  const step = (n: number) => {
    for (let i = 0; i < n; i++) {
      if (mcu.core.waiting) {
        const t = clock.nanosToNextAlarm;
        clock.tick(t);
        i += t / 8;
      } else clock.tick(mcu.core.executeInstruction() * 8);
    }
  };
  while (!out.includes('>>> ')) step(100_000);
  for (const c of LOOP) cdc.sendSerialByte(c.charCodeAt(0));
  out = '';
  const t0 = performance.now();
  const c0 = clock.nanos;
  while (!DONE.test(out)) step(100_000);
  return { wall: (performance.now() - t0) / 1000, chip: (clock.nanos - c0) / 1e9, loops: Number(out.match(DONE)![1]) };
}

for (const [name, run] of [
  ['interpreter', () => ours(false)],
  ['JIT', () => ours(true)],
  ['rp2040js', rp2040js],
] as const) {
  const r = await run();
  if (!r) console.log(`${name.padEnd(12)} (run npm test first to fetch it)`);
  else
    console.log(
      `${name.padEnd(12)} ${(r.chip / r.wall).toFixed(2)}x real time, ${Math.round(r.loops / r.wall).toLocaleString('en')} loops a second`,
    );
}
