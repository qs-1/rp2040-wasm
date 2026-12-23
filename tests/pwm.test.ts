// PWM's edges, as a circuit sees them, at the moments the counter, the divider and the compare values make them.
import { beforeAll, expect, it } from 'vitest';
import { RP2040 } from '../src/index.mjs';

const PWM = 0x40050000;
let chip: RP2040;
beforeAll(async () => {
  chip = await RP2040.create();
});

/** The cycles GPIO0 stays high and low, one after another, for `cycles` run `step` at a time. */
function widths({ div = 16, top = 9, cc = 1, phase = 0, cycles = 100_000, step = 100_000 }) {
  chip.reset();
  chip.halt(0);
  chip.halt(1);
  chip.write(0x4000c000, 0); // everything out of reset
  chip.write(0x40008030, 2); // clk_ref from the crystal, 12 MHz, and clk_sys from that
  chip.write(0x40014004, 4); // GPIO0: PWM0 A
  chip.write(PWM + 0x04, div); // in sixteenths
  chip.write(PWM + 0x10, top);
  chip.write(PWM + 0x0c, cc);
  chip.watch(1);
  chip.runCycles(1); // what the setting up changed is told of here
  const at: number[] = [];
  chip.onChange = (c) => {
    if (c.kind === 'pins' && c.changed & 1) at.push(Math.round((c.timeUs - from) * 12));
  };
  const from = chip.timeUs;
  chip.write(PWM, 1 | phase);
  for (let i = 0; i < cycles; i += step) chip.runCycles(step);
  chip.onChange = null;
  return at.slice(1).map((t, i) => t - at[i]);
}

it.each([
  { div: 16, top: 9, cc: 1 }, // one cycle high in ten
  { div: 16, top: 9, cc: 9 }, // and one low
  { div: 31, top: 0xfc03, cc: 0x2394, cycles: 4_000_000 }, // MicroPython's 1 kHz at 125 MHz
  { div: 16 * 3 + 5, top: 999, cc: 333, cycles: 2_000_000 },
  { div: 27, top: 299, cc: 100, phase: 2 }, // up and down
])('every pulse is as long as it should be: %o', (given) => {
  const { div, top, cc, phase } = { phase: 0, ...given };
  const updown = phase ? 2 : 1;
  const high = (cc * updown * div) / 16;
  const low = ((top + 1 - cc) * updown * div) / 16;
  for (const step of [given.cycles ?? 100_000, 997]) {
    const got = widths({ ...given, step });
    expect(got.length).toBeGreaterThan(50);
    // A cycle either way where the divider has a fraction. The first is high or low, by where it was started.
    const [even, odd] = got[0] - high < 2 && high - got[0] < 2 && Math.abs(got[1] - low) < 2 ? [high, low] : [low, high];
    const wrong = got.flatMap((w, i) => (Math.abs(w - (i % 2 ? odd : even)) >= (div % 16 ? 1.01 : 0.01) ? [[i, w]] : []));
    expect(wrong.slice(0, 5)).toEqual([]);
  }
});

it('a new compare value waits for the counter to wrap, though nobody was looking at the last wraps', () => {
  widths({ top: 999, cc: 100, cycles: 1 });
  chip.watch(0);
  const level = () => (chip.read(0xd0000004, 4, 0) & 1) as number;
  chip.runCycles(5500 - 1);
  expect(level()).toBe(0);
  chip.write(PWM + 0x0c, 900);
  chip.write(PWM, 1); // as the SDK's pwm_set_enabled does
  expect(level()).toBe(0);
  chip.runCycles(600);
  expect(level()).toBe(1);
});
