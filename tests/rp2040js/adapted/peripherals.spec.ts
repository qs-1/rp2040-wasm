// rp2040js's timer, PWM, DMA, clocks and UART specs, through registers, pins and chip time instead of
// MockClock and rp2040js objects (rp2040.clkSys, uart.baudRate, listeners).
import { describe, expect, it } from 'vitest';
import { Chip } from '../chip.js';
import { ATOMIC_CLR, ATOMIC_SET, initPll, measureUart0, NVIC_ISPR, peripheralChip, readUart0 } from './helpers.js';

const MHz = 1_000_000;
const us = (chip: Chip, n: number) => Math.ceil((n * chip.clkSys) / MHz);

describe('RPTimer', () => {
  const ALARM1 = 0x40054014;
  const ALARM2 = 0x40054018;
  const ALARM3 = 0x4005401c;
  const ARMED = 0x40054020;
  const INTR = 0x40054034;
  const INTR_CLEAR = INTR | ATOMIC_CLR;
  const INTE = 0x40054038;
  const INTF = 0x4005403c;
  const INTS = 0x40054040;

  it('should set Alarm 1 to armed when writing to ALARM1 register', () => {
    const chip = peripheralChip();
    chip.write(ALARM1, 0x1000);
    expect(chip.read(ARMED)).toEqual(0x2);
  });

  it('should disarm Alarm 2 when writing 0x4 to the ARMED register', () => {
    const chip = peripheralChip();
    chip.write(ALARM2, 0x1000);
    expect(chip.read(ARMED)).toEqual(0x4);
    chip.write(ARMED, 0xff);
    expect(chip.read(ARMED)).toEqual(0);
  });

  it('should generate an IRQ 3 interrupt when Alarm 3 fires', () => {
    const chip = peripheralChip();
    chip.write(ALARM3, 1000);
    expect(chip.read(ARMED)).toEqual(0x8);
    expect(chip.read(INTR)).toEqual(0);
    chip.run(us(chip, 2000));
    expect(chip.read(ARMED)).toEqual(0);
    expect(chip.read(INTR)).toEqual(0x8);
    expect(chip.read(INTS)).toEqual(0);
    expect(chip.read(NVIC_ISPR) & 0xf).toBe(0);
    chip.write(INTE, 0xff);
    expect(chip.read(INTS)).toEqual(0x8);
    expect(chip.read(NVIC_ISPR) & 0xf).toBe(0x8);
    chip.write(INTR_CLEAR, 0x8);
    expect(chip.read(INTS)).toEqual(0);
    // rp2040js drops the NVIC pending bit with the line. ARMv6-M (B3.4.1): an interrupt stays pending until it is
    // taken or software clears it, so it is still pending here, till NVIC_ICPR.
    expect(chip.read(NVIC_ISPR) & 0xf).toBe(0x8);
    chip.write(NVIC_ISPR + 0x80, 0x8);
    expect(chip.read(NVIC_ISPR) & 0xf).toBe(0);
  });

  it('should fire Alarm 3 at its microsecond, not before', () => {
    const chip = peripheralChip();
    const now = chip.read(0x40054028); // TIMERAWL
    chip.write(ALARM3, now + 1000);
    chip.run(us(chip, 999));
    expect(chip.read(INTR)).toEqual(0);
    chip.run(us(chip, 2));
    expect(chip.read(INTR)).toEqual(0x8);
  });

  it('should generate an interrupt if INTF is 1 even when the INTE bit is 0', () => {
    const chip = peripheralChip();
    expect(chip.read(INTS)).toEqual(0);
    expect(chip.read(INTE)).toEqual(0);
    chip.write(INTF, 0x4);
    expect(chip.read(INTS)).toEqual(0x4);
  });
});

describe('RPPWM', () => {
  const PWM_BASE = 0x40050000;
  const CH0_CSR = PWM_BASE + 0x00;
  const CH0_CTR = PWM_BASE + 0x08;
  const CH0_TOP = PWM_BASE + 0x10;
  const PWM_INTR = PWM_BASE + 0xa4;
  const CSR_PH_ADV = 1 << 7;
  const CSR_PH_RET = 1 << 6;
  const CSR_EN = 1 << 0;

  it('should advance the counter by 1 when setting the PH_ADV bit', () => {
    const chip = peripheralChip();
    chip.write(CH0_CSR, CSR_EN);
    chip.write(CH0_CTR, 10);
    chip.write(CH0_CSR | ATOMIC_SET, CSR_PH_ADV);
    expect(chip.read(CH0_CTR)).toEqual(11);
  });

  it('should retard the counter by 1 when setting the PH_RET bit', () => {
    const chip = peripheralChip();
    chip.write(CH0_CSR, CSR_EN);
    chip.write(CH0_CTR, 10);
    chip.write(CH0_CSR | ATOMIC_SET, CSR_PH_RET);
    expect(chip.read(CH0_CTR)).toEqual(9);
  });

  it('should self-clear the PH_ADV and PH_RET bits', () => {
    const chip = peripheralChip();
    chip.write(CH0_CSR, CSR_EN | CSR_PH_ADV | CSR_PH_RET);
    expect(chip.read(CH0_CSR) & (CSR_PH_ADV | CSR_PH_RET)).toEqual(0);
  });

  it('should wrap around to TOP when retarding the counter past zero', () => {
    const chip = peripheralChip();
    chip.write(CH0_CSR, CSR_EN);
    chip.write(CH0_CTR, 0);
    chip.write(CH0_CSR | ATOMIC_SET, CSR_PH_RET);
    expect(chip.read(CH0_CTR)).toEqual(0xffff);
  });

  it('should not change the counter when the channel is not running', () => {
    const chip = peripheralChip();
    chip.write(CH0_CTR, 10);
    chip.write(CH0_CSR | ATOMIC_SET, CSR_PH_ADV);
    expect(chip.read(CH0_CTR)).toEqual(10);
  });

  it('should apply the advance when EN and PH_ADV are set in the same write', () => {
    const chip = peripheralChip();
    chip.write(CH0_CSR, CSR_EN);
    chip.write(CH0_CTR, 10);
    chip.write(CH0_CSR, 0);
    chip.write(CH0_CSR, CSR_EN | CSR_PH_ADV);
    expect(chip.read(CH0_CTR)).toEqual(11);
  });

  it('should not advance the counter on the write that clears EN', () => {
    const chip = peripheralChip();
    chip.write(CH0_CSR, CSR_EN);
    chip.write(CH0_CTR, 10);
    chip.write(CH0_CSR, CSR_PH_ADV);
    expect(chip.read(CH0_CTR)).toEqual(10);
  });

  it('should bring the wrap interrupt forward by one cycle when advancing', () => {
    // rp2040js: 1000 cycles at 125 MHz is 8000 ns, pulled in to 7992 ns. Here in cycles of clk_sys.
    const chip = peripheralChip();
    chip.write(CH0_TOP, 999);
    chip.write(CH0_CSR, CSR_EN);
    chip.write(CH0_CTR, 0);
    chip.write(CH0_CSR | ATOMIC_SET, CSR_PH_ADV);
    chip.run(998);
    expect(chip.read(PWM_INTR) & 1).toEqual(0);
    chip.run(1);
    expect(chip.read(PWM_INTR) & 1).toEqual(1);
  });
});

describe('DMA', () => {
  const CH2_WRITE_ADDR = 0x50000084;
  const CH2_TRANS_COUNT = 0x50000088;
  const CH2_AL1_CTRL = 0x50000090;
  const CH2_AL3_READ_ADDR_TRIG = 0x500000bc;
  const CH6_READ_ADDR = 0x50000180;
  const CH6_WRITE_ADDR = 0x50000184;
  const CH6_TRANS_COUNT = 0x50000188;
  const CH6_CTRL_TRIG = 0x5000018c;
  const INTR = 0x50000400;
  const EN = 1 << 0;
  const DATA_SIZE_SHIFT = 2;
  const INCR_WRITE = 1 << 5;
  const INCR_READ = 1 << 4;
  const CHAIN_TO_SHIFT = 11;
  const TREQ_SEL_SHIFT = 15;
  const BUSY = 1 << 24;
  const TREQ_PERMANENT = 0x3f;

  it('should support DMA channel chaining', () => {
    const cpu = peripheralChip();
    const CHUNKS_ADDR = [0x20001000, 0x20001100, 0x20002200, 0x20002300];
    const DEST_ADDR = 0x20008000;
    const DMA_CONTROL_BLOCK_ADDR = 0x2000a000;
    for (let i = 0; i < 4; i++) {
      cpu.write(CHUNKS_ADDR[i], 0x10 * (2 * i + 1));
      cpu.write(CHUNKS_ADDR[i] + 4, 0x10 * (2 * i + 2));
      cpu.write(DMA_CONTROL_BLOCK_ADDR + 4 * i, CHUNKS_ADDR[i]);
    }
    cpu.write(DMA_CONTROL_BLOCK_ADDR + 16, 0);
    cpu.write(CH2_WRITE_ADDR, DEST_ADDR);
    cpu.write(CH2_TRANS_COUNT, 2);
    cpu.write(
      CH2_AL1_CTRL,
      EN | (6 << CHAIN_TO_SHIFT) | INCR_WRITE | INCR_READ | (TREQ_PERMANENT << TREQ_SEL_SHIFT) | (2 << DATA_SIZE_SHIFT),
    );
    cpu.write(CH6_WRITE_ADDR, CH2_AL3_READ_ADDR_TRIG);
    cpu.write(CH6_READ_ADDR, DMA_CONTROL_BLOCK_ADDR);
    cpu.write(CH6_TRANS_COUNT, 1);
    cpu.write(CH6_CTRL_TRIG, EN | INCR_READ | (TREQ_PERMANENT << TREQ_SEL_SHIFT) | (2 << DATA_SIZE_SHIFT));
    expect(cpu.read(CH6_CTRL_TRIG) & BUSY).toEqual(BUSY);
    cpu.run(us(cpu, 32));
    expect(cpu.read(CH2_AL3_READ_ADDR_TRIG)).toEqual(0);
    expect(cpu.read(CH2_AL1_CTRL) & BUSY).toEqual(0);
    expect(cpu.read(CH6_CTRL_TRIG) & BUSY).toEqual(0);
    expect(cpu.read(INTR)).toEqual((1 << 2) | (1 << 6));
    for (let i = 0; i < 8; i++) expect(cpu.read(DEST_ADDR + 4 * i, 2)).toEqual(0x10 * (i + 1));
    expect(cpu.read(DEST_ADDR + 32, 2)).toEqual(0x0);
  });

  it('should not dispatch the offset just past the channel registers to a non-existent channel', () => {
    const cpu = peripheralChip();
    expect(() => cpu.read(0x50000300)).not.toThrow();
    expect(() => cpu.write(0x50000300, 0x1234)).not.toThrow();
    expect(cpu.read(0x50000000 + 11 * 0x40 + 0x04)).toEqual(0); // CH11_WRITE_ADDR untouched
  });
});

describe('RPClocks', () => {
  const CLOCKS_BASE = 0x40008000;
  const CLK_REF_CTRL = CLOCKS_BASE + 0x30;
  const CLK_REF_DIV = CLOCKS_BASE + 0x34;
  const CLK_SYS_CTRL = CLOCKS_BASE + 0x3c;
  const CLK_SYS_DIV = CLOCKS_BASE + 0x40;
  const CLK_PERI_CTRL = CLOCKS_BASE + 0x48;
  const PLL_SYS_BASE = 0x40028000;
  const PLL_USB_BASE = 0x4002c000;
  const UART0_BASE = 0x40034000;
  const UARTIBRD = UART0_BASE + 0x24;
  const UARTFBRD = UART0_BASE + 0x28;
  const UARTLCR_H = UART0_BASE + 0x2c;
  const CLK_REF_SRC_XOSC = 0x2;
  const CLK_SYS_SRC_AUX = 0x1;
  const CLK_SYS_AUXSRC_PLL_SYS = 0x0 << 5;
  const CLK_SYS_AUXSRC_XOSC = 0x3 << 5;
  const CLK_PERI_ENABLE = 1 << 11;
  const CLK_PERI_AUXSRC_CLK_SYS = 0x0 << 5;
  const CLK_PERI_AUXSRC_PLL_USB = 0x2 << 5;

  function setSysClock(chip: Chip, pllConfig = {}) {
    initPll(chip, PLL_SYS_BASE, pllConfig);
    chip.write(CLK_REF_CTRL, CLK_REF_SRC_XOSC);
    chip.write(CLK_SYS_CTRL, CLK_SYS_SRC_AUX | CLK_SYS_AUXSRC_PLL_SYS);
  }
  const initPllUsb = (chip: Chip) => initPll(chip, PLL_USB_BASE, { fbdiv: 40, postdiv1: 5, postdiv2: 2 });

  it('should run clk_sys from the ROSC until the firmware configures the clock tree (rp2040js: 125 MHz)', () => {
    // RP2040 datasheet 2.15: out of reset clk_ref and clk_sys run from the ring oscillator, nominally 6.5 MHz.
    const chip = peripheralChip();
    expect(chip.clkSys).toEqual(6.5 * MHz);
  });

  it('should compute a 200 MHz clk_sys, the arduino-pico default for the Pico', () => {
    const chip = peripheralChip();
    setSysClock(chip, { fbdiv: 100, postdiv1: 6, postdiv2: 1 });
    expect(chip.clkSys).toEqual(200 * MHz);
  });

  it('should apply the CLK_SYS_DIV integer and fractional divisor', () => {
    const chip = peripheralChip();
    setSysClock(chip);
    chip.write(CLK_SYS_DIV, (2 << 8) | 128);
    expect(chip.clkSys).toEqual(50 * MHz);
  });

  it('should treat a CLK_SYS_DIV integer part of 0 as a divide by 2^16', () => {
    const chip = peripheralChip();
    setSysClock(chip);
    chip.write(CLK_SYS_DIV, 0);
    expect(chip.clkSys).toEqual(Math.floor((125 * MHz) / 0x10000));
  });

  it('should run clk_sys straight off the crystal when AUXSRC selects xosc', () => {
    const chip = peripheralChip();
    chip.write(CLK_SYS_CTRL, CLK_SYS_SRC_AUX | CLK_SYS_AUXSRC_XOSC);
    expect(chip.clkSys).toEqual(12 * MHz);
  });

  it('should follow clk_ref when CLK_SYS_CTRL.SRC selects it', () => {
    const chip = peripheralChip();
    chip.write(CLK_REF_CTRL, CLK_REF_SRC_XOSC);
    chip.write(CLK_REF_DIV, 2 << 8);
    chip.write(CLK_SYS_CTRL, 0);
    expect(chip.clkSys).toEqual(6 * MHz);
  });

  // clk_peri is seen through the UART it clocks: the baud rate measured on its TX pin.
  function uartAt115200on48MHz(chip: Chip) {
    chip.write(UARTIBRD, 26);
    chip.write(UARTFBRD, 3);
    chip.write(UARTLCR_H, 0x70);
  }

  it('clk_peri should follow clk_sys when AUXSRC selects it', () => {
    const chip = peripheralChip();
    setSysClock(chip, { fbdiv: 100, postdiv1: 6, postdiv2: 1 });
    chip.write(CLK_PERI_CTRL, CLK_PERI_ENABLE | CLK_PERI_AUXSRC_CLK_SYS);
    chip.write(UARTIBRD, 108); // 200e6 / (16 * 115200) = 108.51
    chip.write(UARTFBRD, 33);
    chip.write(UARTLCR_H, 0x70);
    expect(measureUart0(chip).baud).toBeCloseTo(200e6 / (16 * (108 + 33 / 64)), -1);
  });

  it('clk_peri should run at 48 MHz off the USB PLL, as arduino-pico does above 125 MHz', () => {
    const chip = peripheralChip();
    initPllUsb(chip);
    setSysClock(chip, { fbdiv: 100, postdiv1: 6, postdiv2: 1 });
    chip.write(CLK_PERI_CTRL, CLK_PERI_ENABLE | CLK_PERI_AUXSRC_PLL_USB);
    uartAt115200on48MHz(chip);
    expect(Math.round(measureUart0(chip).baud)).toBeCloseTo(115177, -1);
  });

  it('clk_peri stops while its generator is disabled (rp2040js: keeps the last good 125 MHz)', () => {
    // CLK_PERI_CTRL.ENABLE "starts and stops the clock generator cleanly": with it clear, the UART has no clock.
    const chip = peripheralChip();
    initPllUsb(chip);
    chip.write(CLK_PERI_CTRL, CLK_PERI_AUXSRC_PLL_USB); // ENABLE clear
    uartAt115200on48MHz(chip);
    expect(() => measureUart0(chip)).toThrow(); // no start bit on the pin
    chip.write(CLK_PERI_CTRL, CLK_PERI_ENABLE | CLK_PERI_AUXSRC_PLL_USB);
    expect(Math.abs(measureUart0(chip).baud / 115177 - 1)).toBeLessThan(1 / (9 * 56));
  });

  it('should re-time the UART when clk_peri changes after the divider is set', () => {
    const chip = peripheralChip();
    initPllUsb(chip);
    uartAt115200on48MHz(chip);
    chip.write(CLK_PERI_CTRL, CLK_PERI_ENABLE | CLK_PERI_AUXSRC_PLL_USB);
    // clk_sys is still the 6.5 MHz ROSC here, and edges land on its cycles: within a cycle over the 9 bits measured.
    expect(Math.abs(measureUart0(chip).baud / 115177 - 1)).toBeLessThan(1 / (9 * 56));
  });
});

describe('UART', () => {
  const UART0 = 0x40034000;
  function at125MHz() {
    const chip = peripheralChip();
    initPll(chip, 0x40028000, { fbdiv: 125, postdiv1: 6, postdiv2: 2 }); // 1500 / 12 = 125 MHz
    chip.write(0x40008030, 2); // clk_ref: xosc
    chip.write(0x4000803c, 1); // clk_sys: pll_sys
    chip.write(0x40008048, (1 << 11) | 0); // clk_peri: clk_sys
    return chip;
  }

  it('should send 8 data bits when UARTLCR_H.WLEN is 3', () => {
    const chip = at125MHz();
    chip.write(UART0 + 0x24, 67);
    chip.write(UART0 + 0x28, 52);
    chip.write(UART0 + 0x2c, 0x70);
    const { bitCycles } = measureUart0(chip, 0x55);
    for (const byte of [0x55, 0xd5, 0x81, 0xff, 0x00]) expect(readUart0(chip, byte, bitCycles)).toEqual(byte);
  });

  it('should time the bits from UARTIBRD, UARTFBRD (datasheet 4.2.7.1: 115207 baud)', () => {
    const chip = at125MHz();
    expect(chip.clkSys).toEqual(125 * MHz);
    chip.write(UART0 + 0x24, 67);
    chip.write(UART0 + 0x28, 52);
    chip.write(UART0 + 0x2c, 0x70);
    expect(measureUart0(chip).baud).toBeCloseTo(115207, -1);
  });
});
