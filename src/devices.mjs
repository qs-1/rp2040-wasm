// Devices on the chip's pins, for a program to talk to: an I2C target, an SPI target and the far end of a UART.
// Each works on the wires, edge by edge, as the part would: so it answers the chip's I2C, SPI and UART blocks, PIO
// programs and bit-banged code alike. They're built on RP2040.connect and RP2040.at, as a device of your own can be.

const bit = (levels, gpio) => (levels >>> gpio) & 1;

/**
 * An I2C target (7-bit address) on `scl` and `sda`, with the bus's pull-ups. onWrite gets each byte the controller
 * writes and returns false to NACK it; onRead gives each byte the controller reads. onStart (read: true for a read)
 * comes when the controller addresses it, onStop at a stop.
 */
export function i2cDevice(chip, { scl, sda, address, onWrite = () => true, onRead = () => 0xff, onStart, onStop }) {
  const SCL = 1 << scl;
  const SDA = 1 << sda;
  // 'idle': not addressed; 'addr', 'write', 'read': in a 9-clock frame, `n` rising edges into it.
  let state = 'idle';
  let n = 0;
  let byte = 0;
  let reading = false;
  let addressed = false;
  let acked = false;
  let out = 0;

  const link = chip.connect({ pins: SCL | SDA, drives: SDA, pullUp: SCL | SDA, stop: SCL | SDA, onLevels });
  const sdaTo = (v) => link.set(sda, v ? null : 0); // open drain: low, or let go

  function onLevels(levels, changed) {
    const c = bit(levels, scl);
    const d = bit(levels, sda);
    if (!(changed & SCL)) {
      // SDA moving while SCL is high: a start (falling) or a stop (rising).
      if (!c) return;
      if (state !== 'idle') sdaTo(1);
      if (!d) {
        state = 'addr';
        n = byte = 0;
      } else {
        if (addressed) onStop?.();
        state = 'idle';
        addressed = false;
      }
      return;
    }
    if (state === 'idle') return;
    if (c) {
      // rising: the controller samples, or the target does
      n++;
      if (state === 'read') {
        if (n === 9) acked = !d;
      } else if (n <= 8) byte = ((byte << 1) | d) & 0xff;
      return;
    }
    // falling: the target sets SDA up for the next clock
    if (state === 'read') {
      if (n < 8) sdaTo((out >> (7 - n)) & 1);
      else if (n === 8) sdaTo(1);
      else if (acked) next();
      else {
        state = 'idle';
        sdaTo(1);
      }
      return;
    }
    if (n === 8) {
      if (state === 'addr') {
        if (byte >> 1 !== address) {
          state = 'idle';
          return;
        }
        reading = !!(byte & 1);
        addressed = true;
        onStart?.(reading);
        sdaTo(0);
      } else sdaTo(onWrite(byte) === false ? 1 : 0);
    } else if (n === 9) {
      if (state === 'addr' && reading) {
        state = 'read';
        next();
      } else {
        sdaTo(1);
        state = 'write';
        n = byte = 0;
      }
    }
  }
  function next() {
    out = onRead() & 0xff;
    n = 0;
    sdaTo((out >> 7) & 1);
  }
  return { disconnect: () => link.disconnect() };
}

/**
 * The usual I2C register file: a write's first byte sets the register pointer, the bytes after it are written from
 * there; a read reads from the pointer. The pointer moves on with each byte. `registers` is live.
 */
export function i2cRegisters(chip, { scl, sda, address, registers = new Uint8Array(256) }) {
  let pointer = 0;
  let first = false;
  const device = i2cDevice(chip, {
    scl,
    sda,
    address,
    onStart: (read) => {
      first = !read;
    },
    onWrite: (b) => {
      if (first) pointer = b;
      else registers[pointer++ % registers.length] = b;
      first = false;
      return true;
    },
    onRead: () => registers[pointer++ % registers.length],
  });
  return { ...device, registers };
}

/**
 * An SPI target on `sck`, `mosi`, `miso` and, if given, a chip select `cs` (active low), in SPI `mode` 0-3, most
 * significant bit first. onByte gets each byte from the controller and returns the byte to send back during the
 * next one, as a real target can; onSelect gives the first byte to send.
 */
export function spiDevice(chip, { sck, mosi, miso, cs, mode = 0, onByte = () => 0xff, onSelect, onDeselect }) {
  const cpol = (mode >> 1) & 1;
  const cpha = mode & 1;
  const SCK = 1 << sck;
  const CS = cs === undefined ? 0 : 1 << cs;
  let selected = cs === undefined;
  let n = 0;
  let inByte = 0;
  let out = 0xff;

  const link = chip.connect({ pins: SCK | (1 << mosi) | CS, drives: 1 << miso, stop: SCK | CS, onLevels });
  const put = () => link.set(miso, (out >> (7 - n)) & 1);
  const begin = () => {
    n = inByte = 0;
    out = (onSelect?.() ?? 0xff) & 0xff;
    if (!cpha) put();
  };
  if (selected) begin();

  function onLevels(levels, changed) {
    if (changed & CS) {
      selected = !bit(levels, cs);
      if (selected) begin();
      else {
        link.set(miso, null);
        onDeselect?.();
      }
    }
    if (!selected || !(changed & SCK)) return;
    const leading = bit(levels, sck) !== cpol;
    if (leading === !cpha) {
      // sample
      inByte = ((inByte << 1) | bit(levels, mosi)) & 0xff;
      if (++n === 8) {
        out = onByte(inByte) & 0xff;
        n = inByte = 0;
      }
    } else put(); // shift out the next bit
  }
  return { disconnect: () => link.disconnect() };
}

/**
 * The far end of a UART: what the chip sends on `tx` comes to onByte; write() sends to the chip's `rx`. 8 data bits,
 * no parity, one stop bit, at `baud`.
 */
export function uartDevice(chip, { tx, rx, baud = 115200, onByte = () => {} }) {
  const T = 1e6 / baud; // µs a bit
  // receiving: edges on tx since a start bit
  let start = -1;
  let edges = [];
  // sending
  let free = 0;

  const link = chip.connect({
    pins: tx === undefined ? 0 : 1 << tx,
    drives: rx === undefined ? 0 : 1 << rx,
    onLevels(levels, changed, timeUs) {
      const v = bit(levels, tx);
      if (start >= 0) edges.push([timeUs, v]);
      else if (!v) {
        start = timeUs;
        edges = [];
        chip.at(start + 9.5 * T, frame);
      }
    },
  });
  if (rx !== undefined) link.set(rx, 1); // idle

  const levelAt = (t) => {
    let v = 0;
    for (const [at, level] of edges) if (at <= t) v = level;
    return v;
  };
  function frame() {
    let byte = 0;
    for (let i = 0; i < 8; i++) byte |= levelAt(start + (1.5 + i) * T) << i;
    const end = start + 9.5 * T;
    const stopBit = levelAt(end);
    start = -1;
    if (stopBit) onByte(byte);
    // The next start bit, if it's already been seen.
    const later = edges.filter(([at]) => at > end);
    const next = later.findIndex(([, v]) => !v);
    if (next >= 0) {
      start = later[next][0];
      edges = later.slice(next + 1);
      chip.at(start + 9.5 * T, frame);
    }
  }

  return {
    /** Sends bytes to the chip, one after another, from now. */
    write(data) {
      if (rx === undefined) throw new Error('no rx pin');
      const bytes = typeof data === 'string' ? new TextEncoder().encode(data) : data;
      let t = Math.max(free, chip.timeUs);
      for (const b of bytes) {
        const frameBits = [0, ...Array.from({ length: 8 }, (_, i) => (b >> i) & 1), 1];
        frameBits.forEach((v, i) => chip.at(t + i * T, () => link.set(rx, v)));
        t += 10 * T;
      }
      free = t;
    },
    disconnect: () => link.disconnect(),
  };
}
