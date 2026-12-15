// The devices in src/devices.mjs against MicroPython's own drivers: the chip's I2C, SPI and UART blocks, its
// bit-banged SoftI2C and SoftSPI, and a UART made with PIO.
import { readFileSync } from 'node:fs';
import { describe, expect, it } from 'vitest';
import { i2cDevice, i2cRegisters, spiDevice, uartDevice } from '../src/devices.mjs';
import { RP2040 } from '../src/index.mjs';

const rom = readFileSync('dist/bootrom-b2.bin');
const uf2 = readFileSync('tests/fixtures/micropython.uf2');
const jit = process.env.PICO_JIT !== '0';

/** MicroPython at its prompt. */
async function micropython(): Promise<RP2040> {
  const chip = await RP2040.create({ rom, jit });
  chip.loadUf2(uf2);
  chip.usb(true);
  expect(said(chip, '>>> ')).toContain('MicroPython');
  return chip;
}

/** Runs till the serial port has said `text`, or `seconds` of chip time; returns what it said. */
function said(chip: RP2040, text: string, seconds = 5): string {
  let out = '';
  const dec = new TextDecoder();
  for (let t = 0; t < seconds * 1e6 && !out.includes(text); t += 5_000) {
    chip.run(5_000);
    out += dec.decode(chip.serialRead(), { stream: true });
  }
  return out;
}

/** Runs `code` (paste mode) and returns what it printed. */
function python(chip: RP2040, code: string): string {
  chip.serialWrite(`\x05${code}\nprint('-end-')\n\x04`);
  const out = said(chip, '-end-\r\n');
  said(chip, '>>> ');
  // Paste mode echoes each line after '=== '.
  const lines = out.split('\r\n').filter((l) => !l.startsWith('==='));
  return lines.slice(lines.findIndex((l) => l.includes('paste mode')) + 1, lines.indexOf('-end-')).join('\n');
}

// An address nobody answers: the rp2 port's I2C raises EIO, MicroPython's SoftI2C ENODEV.
describe.each([
  ['I2C', 'I2C(0, scl=Pin(5), sda=Pin(4), freq=400_000)', 5],
  ['I2C at 100 kHz', 'I2C(0, scl=Pin(5), sda=Pin(4), freq=100_000)', 5],
  ['SoftI2C', 'SoftI2C(scl=Pin(5), sda=Pin(4), freq=100_000)', 19],
])('an I2C register device, through %s', (_, bus, errno) => {
  it('is found, written and read back', async () => {
    const chip = await micropython();
    const { registers } = i2cRegisters(chip, { scl: 5, sda: 4, address: 0x48 });
    registers[0x20] = 0xab;
    registers[0x21] = 0xcd;
    const out = python(
      chip,
      `from machine import Pin, I2C, SoftI2C\ni2c = ${bus}\nprint(i2c.scan())\n` +
        `i2c.writeto_mem(0x48, 0x10, b'\\x12\\x34\\x56')\nprint(i2c.readfrom_mem(0x48, 0x10, 3).hex(), i2c.readfrom_mem(0x48, 0x20, 2).hex())\n` +
        `try:\n    i2c.writeto(0x49, b'x')\nexcept OSError as e:\n    print('nack', e.errno)`,
    );
    expect(out.split(/\r?\n/)).toEqual(['[72]', '123456 abcd', `nack ${errno}`]);
    expect([...registers.subarray(0x10, 0x13)]).toEqual([0x12, 0x34, 0x56]);
  });
});

it('an I2C device can NACK a byte, and hears starts and stops', async () => {
  const chip = await micropython();
  const seen: string[] = [];
  i2cDevice(chip, {
    scl: 5,
    sda: 4,
    address: 0x30,
    onStart: (read) => seen.push(read ? 'R' : 'W'),
    onWrite: (b) => (seen.push(b.toString(16)), b !== 0xee),
    onRead: () => 0x5a,
    onStop: () => seen.push('P'),
  });
  const out = python(
    chip,
    `from machine import Pin, I2C\ni2c = I2C(0, scl=Pin(5), sda=Pin(4))\nprint(i2c.writeto(0x30, b'\\x01\\x02'), i2c.readfrom(0x30, 2).hex())\n` +
      `print(i2c.writeto(0x30, b'\\x03\\xee\\x04'))`,
  );
  // writeto gives the number of bytes ACKed
  expect(out.split(/\r?\n/)).toEqual(['2 5a5a', '1']);
  expect(seen.join(' ')).toBe('W 1 2 P R P W 3 ee P');
});

/** SPI as the modes define it: CPHA 0 samples on the leading edge, CPHA 1 on the trailing; data moves on the other. */
const BOOK_SPI = `class BookSPI:
    def __init__(self, cpol, cpha):
        self.cpol, self.cpha = cpol, cpha
        self.sck = Pin(18, Pin.OUT, value=cpol)
        self.mosi = Pin(19, Pin.OUT, value=0)
        self.miso = Pin(16, Pin.IN)
    def write_readinto(self, data, buf):
        for k, b in enumerate(data):
            r = 0
            for i in range(8):
                v = (b >> (7 - i)) & 1
                if self.cpha:
                    self.sck(1 - self.cpol)
                    self.mosi(v)
                    self.sck(self.cpol)
                    r = (r << 1) | self.miso()
                else:
                    self.mosi(v)
                    self.sck(1 - self.cpol)
                    r = (r << 1) | self.miso()
                    self.sck(self.cpol)
            buf[k] = r`;

describe.each([0, 1, 2, 3] as const)('an SPI device in mode %i', (mode) => {
  it.each([
    ['SPI', `SPI(0, baudrate=2_000_000, polarity=${mode >> 1}, phase=${mode & 1}, sck=Pin(18), mosi=Pin(19), miso=Pin(16))`],
    ['SoftSPI', `SoftSPI(baudrate=500_000, polarity=${mode >> 1}, phase=${mode & 1}, sck=Pin(18), mosi=Pin(19), miso=Pin(16))`],
    // MicroPython's SoftSPI sets MOSI before the first edge in every mode, and the SPI block changes it with the
    // clock: neither would show a target taking the wrong edge. This master moves MOSI only where the mode says.
    ['a master bit-banged by the book', `BookSPI(${mode >> 1}, ${mode & 1})`],
  ])('answers a JEDEC ID read through %s', async (_, bus) => {
    const chip = await micropython();
    const got: number[] = [];
    // A flash chip: command 0x9f answers its ID; anything else, 0x00.
    let reply: number[] = [];
    spiDevice(chip, {
      sck: 18,
      mosi: 19,
      miso: 16,
      cs: 17,
      mode,
      onSelect: () => ((reply = []), 0xff),
      onByte: (b) => {
        got.push(b);
        if (b === 0x9f && got.length === 1) reply = [0xef, 0x40, 0x16];
        return reply.shift() ?? 0x00;
      },
    });
    const out = python(
      chip,
      `from machine import Pin, SPI, SoftSPI\ncs = Pin(17, Pin.OUT, value=1)\n${BOOK_SPI}\nspi = ${bus}\nbuf = bytearray(4)\n` +
        `cs(0)\nspi.write_readinto(b'\\x9f\\x00\\x00\\x00', buf)\ncs(1)\nprint(buf.hex())`,
    );
    expect(out).toBe('ffef4016');
    expect(got).toEqual([0x9f, 0, 0, 0]);
  });
});

describe('a UART device', () => {
  it('talks with the UART block both ways', async () => {
    const chip = await micropython();
    let heard = '';
    const uart = uartDevice(chip, { tx: 0, rx: 1, baud: 115200, onByte: (b) => (heard += String.fromCharCode(b)) });
    python(chip, `from machine import UART, Pin\nu = UART(0, 115200, tx=Pin(0), rx=Pin(1))\nu.write(b'hello, device')\nimport time\ntime.sleep_ms(5)`);
    expect(heard).toBe('hello, device');
    uart.write('and hello, chip');
    expect(python(chip, `time.sleep_ms(5)\nprint(u.read())`)).toBe("b'and hello, chip'");
  });

  it('hears a UART made with PIO', async () => {
    const chip = await micropython();
    let heard = '';
    uartDevice(chip, { tx: 8, baud: 115200, onByte: (b) => (heard += String.fromCharCode(b)) });
    python(
      chip,
      [
        'import rp2, time',
        'from machine import Pin',
        '@rp2.asm_pio(sideset_init=rp2.PIO.OUT_HIGH, out_init=rp2.PIO.OUT_HIGH, out_shiftdir=rp2.PIO.SHIFT_RIGHT)',
        'def uart_tx():',
        '    pull()',
        '    set(x, 7).side(0) [7]',
        '    label("bit")',
        '    out(pins, 1) [6]',
        '    jmp(x_dec, "bit")',
        '    nop().side(1) [6]',
        'sm = rp2.StateMachine(0, uart_tx, freq=8 * 115200, sideset_base=Pin(8), out_base=Pin(8))',
        'sm.active(1)',
        "for c in b'from PIO':",
        '    sm.put(c)',
        'time.sleep_ms(5)',
      ].join('\n'),
    );
    expect(heard).toBe('from PIO');
  });
});
