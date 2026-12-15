// Runs a .uf2 and prints what it sends on its USB serial port and on UART0.
//   node examples/run-uf2.mjs program.uf2 [seconds] [--rom bootrom-b2.bin]
// Typing goes to the USB serial port.
import { readFileSync } from 'node:fs';
import { RP2040 } from '../src/index.mjs';

const args = process.argv.slice(2);
const romAt = args.indexOf('--rom');
const rom = readFileSync(romAt >= 0 ? args.splice(romAt, 2)[1] : 'bootrom-b2.bin');
const [file, seconds = 'Infinity'] = args;
if (!file) {
  console.error('usage: node examples/run-uf2.mjs program.uf2 [seconds] [--rom bootrom-b2.bin]');
  process.exit(1);
}

const chip = await RP2040.create({ rom });
chip.loadUf2(readFileSync(file));
chip.usb(true);

if (process.stdin.isTTY) process.stdin.setRawMode(true);
process.stdin.on('data', (d) => (d[0] === 3 && process.stdin.isTTY ? process.exit(0) : chip.serialWrite(d)));

// In steps of 10 ms of chip time, kept to real time.
const start = performance.now();
const end = Number(seconds) * 1e6;
const tick = () => {
  if (chip.timeUs >= end) process.exit(0);
  chip.run(10_000);
  process.stdout.write(chip.serialRead());
  process.stdout.write(chip.uartRead(0));
  setTimeout(tick, Math.max(0, chip.timeUs / 1000 - (performance.now() - start)));
};
tick();
