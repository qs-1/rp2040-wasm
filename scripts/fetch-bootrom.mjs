// Downloads the RP2040 B2 boot ROM (the official release of raspberrypi/pico-bootrom-rp2040) and writes its
// 16 KB image to bootrom-b2.bin, the file the core needs at start-up. It isn't part of this repository: see NOTICE.md.
//   node scripts/fetch-bootrom.mjs [out]
import { createHash } from 'node:crypto';
import { writeFileSync } from 'node:fs';

const URL_ELF = 'https://github.com/raspberrypi/pico-bootrom-rp2040/releases/download/b2/b2.elf';
const SHA256 = '9c19b46f068c21f90d200c514faad4a0d5cecfc978f155b8c9d25cb6bc2efd81';
const out = process.argv[2] ?? 'bootrom-b2.bin';

const res = await fetch(URL_ELF);
if (!res.ok) throw new Error(`${URL_ELF}: ${res.status}`);
const elf = new Uint8Array(await res.arrayBuffer());
const v = new DataView(elf.buffer);
if (v.getUint32(0) !== 0x7f454c46 || elf[4] !== 1 || elf[5] !== 1) throw new Error('not a 32-bit little-endian ELF');

// The ROM is what its loadable segments put below 16 KB.
const rom = new Uint8Array(16384);
const phoff = v.getUint32(28, true), phentsize = v.getUint16(42, true), phnum = v.getUint16(44, true);
for (let i = 0; i < phnum; i++) {
  const p = phoff + i * phentsize;
  if (v.getUint32(p, true) !== 1) continue; // PT_LOAD
  const offset = v.getUint32(p + 4, true), paddr = v.getUint32(p + 12, true), filesz = v.getUint32(p + 16, true);
  if (paddr >= rom.length || !filesz) continue;
  rom.set(elf.subarray(offset, offset + Math.min(filesz, rom.length - paddr)), paddr);
}
const sum = createHash('sha256').update(rom).digest('hex');
if (sum !== SHA256) throw new Error(`unexpected ROM image (sha256 ${sum})`);
writeFileSync(out, rom);
console.log('wrote', out);
