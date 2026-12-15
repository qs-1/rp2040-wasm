// Helpers for rp2040js tests rewritten to reach bredbord's core through registers, pins and time only.
import { Chip } from '../chip.js';

export const RESETS = 0x4000c000;
export const IO_BANK0 = 0x40014000;
export const ATOMIC_XOR = 0x1000;
export const ATOMIC_SET = 0x2000;
export const ATOMIC_CLR = 0x3000;
export const NVIC_ISER = 0xe000e100;
export const NVIC_ICER = 0xe000e180;
export const NVIC_ISPR = 0xe000e200;
export const NVIC_ICPR = 0xe000e280;
export const VTOR = 0xe000ed08;

/** A chip with both cores halted and every peripheral out of reset, as firmware would leave it. */
export function peripheralChip(): Chip {
  const chip = new Chip();
  chip.haltCores();
  chip.write(RESETS | ATOMIC_CLR, 0x01ffffff);
  return chip;
}

/** pico-sdk's pll_init(): powered up, then the post dividers. */
export function initPll(chip: Chip, base: number, { refdiv = 1, fbdiv = 125, postdiv1 = 6, postdiv2 = 2 } = {}) {
  chip.write(base + 0x00, refdiv); // CS
  chip.write(base + 0x08, fbdiv); // FBDIV_INT
  chip.write(base + 0x04, 0); // PWR: all on (pico-sdk powers up the VCO, then the post dividers)
  chip.write(base + 0x0c, (postdiv1 << 16) | (postdiv2 << 12)); // PRIM
}

/** Pin changes recorded since the last clear: [cycle, levels of the seen pins]. */
export function pinEdges(chip: Chip): Array<[number, number]> {
  const x = chip.x;
  const n = x.rp_rec_n();
  const w = new Uint32Array(x.memory.buffer, x.rp_recs(), n * 8);
  const out: Array<[number, number]> = [];
  for (let i = 0; i < n; i++) if (w[i * 8 + 5] === 0) out.push([w[i * 8 + 1] * 2 ** 32 + w[i * 8], w[i * 8 + 3]]);
  x.rp_rec_clear();
  return out;
}

function sendUart0(chip: Chip, byte: number) {
  const UART0 = 0x40034000;
  chip.write(IO_BANK0 + 0x04, 2); // GPIO0_CTRL: FUNCSEL UART0 TX
  chip.x.rp_pins_seen(1, 0);
  chip.write(UART0 + 0x30, 0x301); // UARTCR: UARTEN TXE RXE
  pinEdges(chip);
  const t0 = chip.cycles;
  chip.write(UART0 + 0x00, byte);
  chip.run(Math.ceil(chip.clkSys / 1000)); // 1 ms: a frame at 9600 baud or more
  return pinEdges(chip).filter(([t]) => t >= t0);
}

/** Sends 0x55 on UART0 (TX on GP0) as it stands, and measures the baud rate on the pin: start bit to stop bit. */
export function measureUart0(chip: Chip, byte = 0x55) {
  const edges = sendUart0(chip, byte);
  const start = edges.find(([, v]) => !(v & 1))![0];
  const rises = edges.filter(([, v]) => v & 1);
  // With 0x55 the last rise starts the stop bit, 9 bit times after the start bit.
  const stop = rises[rises.length - 1][0];
  const bitCycles = (stop - start) / 9;
  return { baud: chip.clkSys / bitCycles, bitCycles };
}

/** Sends `byte` on UART0 and reads the data bits back off the pin, each in its middle. */
export function readUart0(chip: Chip, byte: number, bitCycles: number) {
  const edges = sendUart0(chip, byte);
  const start = edges.find(([, v]) => !(v & 1))![0];
  const level = (t: number) => {
    let v = 1;
    for (const [et, ev] of edges) if (et <= t) v = ev & 1;
    return v;
  };
  let data = 0;
  for (let i = 0; i < 8; i++) data |= level(start + bitCycles * (1.5 + i)) << i;
  if (level(start + bitCycles * 9.5) !== 1) throw new Error('no stop bit');
  return data;
}
