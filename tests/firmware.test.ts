// Real firmware: MicroPython (tests/fixtures/micropython.uf2, the official v1.29.0 build), through the API.
import { readFileSync } from 'node:fs';
import { describe, expect, it } from 'vitest';
import { RP2040, uf2Blocks } from '../src/index.mjs';

const uf2 = readFileSync('tests/fixtures/micropython.uf2');

/** Runs till the serial port has said `text`, or `seconds` of chip time; returns what it said. */
function until(chip: RP2040, text: string, seconds = 5): string {
  let said = '';
  const dec = new TextDecoder();
  for (let t = 0; t < seconds * 1e6 && !said.includes(text); t += 10_000) {
    chip.run(10_000);
    said += dec.decode(chip.serialRead(), { stream: true });
  }
  return said;
}

async function micropython(jit: boolean): Promise<RP2040> {
  // The core and the boot ROM from beside the package, as create() finds them.
  const chip = await RP2040.create({ jit });
  chip.loadUf2(uf2);
  chip.usb(true);
  expect(until(chip, '>>> ')).toContain('MicroPython v1.29.0');
  return chip;
}

describe.each([false, true])('MicroPython, JIT %s', (jit) => {
  it('boots, opens USB serial and answers at its prompt', async () => {
    const chip = await micropython(jit);
    chip.serialWrite('print(sum(range(1000)))\r');
    expect(until(chip, '499500\r\n>>> ')).toContain('499500');
  });

  it('runs a thread on core 1, and blinks a pin the host watches', async () => {
    const chip = await micropython(jit);
    const edges: number[] = [];
    let level = 0;
    chip.watch(1 << 15);
    chip.onChange = (c) => {
      if (c.kind !== 'pins') return;
      const now = c.oe & c.out & (1 << 15);
      if (now !== level) edges.push(c.timeUs);
      level = now;
    };
    chip.serialWrite(
      '\x05import _thread, machine, time\n' +
        'out = []\n' +
        "_thread.start_new_thread(lambda: out.append(machine.mem32[0xd0000000]), ())\n" + // SIO CPUID
        'time.sleep_ms(50)\n' +
        "print('core', out[0])\n" +
        "p = machine.Pin(15, machine.Pin.OUT)\n" +
        'for i in range(6):\n    p.toggle()\n    time.sleep_ms(20)\n' +
        "print('done')\n\x04",
    );
    const said = until(chip, 'done\r\n');
    expect(said).toContain('core 1');
    expect(edges.length).toBe(6);
    // 20 ms apart, as the chip's own timer has it
    for (let i = 1; i < edges.length; i++) expect(Math.abs(edges[i] - edges[i - 1] - 20_000)).toBeLessThan(500);
  });

  it('reads the ADC and a pin the host drives', async () => {
    const chip = await micropython(jit);
    chip.adc(0, 1.65);
    chip.drive(1 << 2, 1 << 2);
    chip.serialWrite("from machine import ADC, Pin\rprint('adc', ADC(0).read_u16() >> 8, 'pin', Pin(2, Pin.IN).value())\r");
    // 1.65 V of 3.3: 2048 of 4096, scaled to 16 bits
    expect(until(chip, ' pin 1\r\n')).toMatch(/adc 12[789] pin 1/);
  });
});

it("a .uf2 for several chips gives only the RP2040's blocks", () => {
  const block = (family: number, flags: number, byte: number) => {
    const b = Buffer.alloc(512);
    [0x0a324655, 0x9e5d5157, flags, 0x10000000, 256, 0, 1, family].forEach((v, i) => b.writeUInt32LE(v >>> 0, i * 4));
    return b.fill(byte, 32, 288);
  };
  const [rp2040, rp2350] = [0xe48bff56, 0xe48bff59];
  const said = uf2Blocks(
    Buffer.concat([block(rp2040, 0x2000, 1), block(rp2350, 0x2000, 2), block(rp2040, 0x2001, 3), block(0, 0, 4)]),
  );
  expect(said.map((b) => b.data[0])).toEqual([1, 4]); // not the Pico 2's, nor one that isn't for the flash
});
