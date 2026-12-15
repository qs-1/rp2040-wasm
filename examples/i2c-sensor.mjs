// A temperature sensor on I2C (a TMP102-like register map at 0x48) for MicroPython to read.
//   node examples/i2c-sensor.mjs [--rom bootrom-b2.bin]
import { readFileSync } from 'node:fs';
import { i2cRegisters } from '../src/devices.mjs';
import { RP2040 } from '../src/index.mjs';

const args = process.argv.slice(2);
const romAt = args.indexOf('--rom');
const chip = await RP2040.create({ rom: readFileSync(romAt >= 0 ? args[romAt + 1] : 'bootrom-b2.bin') });
chip.loadUf2(readFileSync(new URL('../tests/fixtures/micropython.uf2', import.meta.url)));
chip.usb(true);

// Register 0: the temperature, 12 bits in 1/16 °C, left-aligned.
const sensor = i2cRegisters(chip, { scl: 5, sda: 4, address: 0x48 });
const setTemperature = (c) => {
  const v = Math.round(c * 16) << 4;
  sensor.registers[0] = (v >> 8) & 0xff;
  sensor.registers[1] = v & 0xff;
};

chip.serialWrite(
  '\x05from machine import I2C, Pin\nimport time\ni2c = I2C(0, scl=Pin(5), sda=Pin(4))\n' +
    "for i in range(5):\n    hi, lo = i2c.readfrom_mem(0x48, 0, 2)\n    print('%.2f C' % (((hi << 8 | lo) >> 4) / 16))\n    time.sleep_ms(100)\n\x04",
);
const decoder = new TextDecoder();
let out = '';
for (let ms = 0; ms < 3000; ms += 10) {
  setTemperature(21 + ms / 100); // warming up
  chip.run(10_000);
  out += decoder.decode(chip.serialRead());
}
console.log(out.split('\r\n').filter((l) => l.endsWith(' C')).join('\n'));
