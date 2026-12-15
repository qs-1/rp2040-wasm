import type { RP2040 } from './index.mjs';

export interface Device {
  /** Takes it off the pins. */
  disconnect(): void;
}

/** An I2C target with a 7-bit address on `scl` and `sda`. The device adds the bus pull-ups. */
export function i2cDevice(
  chip: RP2040,
  options: {
    scl: number;
    sda: number;
    address: number;
    /** Each byte the controller writes; return false to NACK it. */
    onWrite?: (byte: number) => boolean | void;
    /** Each byte the controller reads. */
    onRead?: () => number;
    /** The controller has addressed it, to read or to write. */
    onStart?: (read: boolean) => void;
    onStop?: () => void;
  },
): Device;

/**
 * The usual register file: a write's first byte sets the register pointer, and the bytes after it are written from
 * there. Reads read from the pointer. The pointer moves on with each byte.
 */
export function i2cRegisters(
  chip: RP2040,
  options: { scl: number; sda: number; address: number; registers?: Uint8Array },
): Device & { registers: Uint8Array };

/** An SPI target, most significant bit first. Without `cs` it's always selected. */
export function spiDevice(
  chip: RP2040,
  options: {
    sck: number;
    mosi: number;
    miso: number;
    cs?: number;
    mode?: 0 | 1 | 2 | 3;
    /** Each byte from the controller; returns the byte to send back during the next one, as a real target does. */
    onByte?: (byte: number) => number;
    /** Selected: returns the first byte to send. */
    onSelect?: () => number;
    onDeselect?: () => void;
  },
): Device;

/** The far end of a UART: 8 data bits, no parity, 1 stop bit. */
export function uartDevice(
  chip: RP2040,
  options: { tx?: number; rx?: number; baud?: number; onByte?: (byte: number) => void },
): Device & {
  /** Sends to the chip's `rx`, a byte after another, from now. */
  write(data: string | Uint8Array): void;
};
