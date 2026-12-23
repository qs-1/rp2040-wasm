// Fetches rp2040js (MIT, github.com/wokwi/rp2040js) at a fixed commit into rp2040js/, and copies its driver-based
// specs into upstream/, pointed at this core (driver.ts). Neither folder is kept in this repository.
// The two UDF tests need rp2040js's onBreak hook: they're skipped here and rewritten in adapted/. Where the two
// emulators disagree and the datasheet sides with this one, or doesn't settle it, the test is kept as it.fails.
import { execFileSync } from 'node:child_process';
import { existsSync, mkdirSync, readFileSync, writeFileSync } from 'node:fs';

const COMMIT = 'a4068f7b65aafd313a9bf41c1256252f7a0df0c6'; // v1.4.3
const here = new URL('./', import.meta.url);
const clone = new URL('rp2040js/', here);
const git = (...args) => execFileSync('git', ['-C', clone.pathname.replace(/^\/(\w:)/, '$1'), ...args], { stdio: 'inherit' });

if (!existsSync(new URL('.git', clone))) {
  mkdirSync(clone, { recursive: true });
  git('init', '-q');
  git('fetch', '-q', '--depth', '1', 'https://github.com/wokwi/rp2040js.git', COMMIT);
  git('checkout', '-q', 'FETCH_HEAD');
}

const specs = {
  'instructions.spec.ts': {
    from: 'src/instructions.spec.ts',
    skip: ['should execute a `udf 1` instruction', 'should execute a `udf.w #0` (T2 encoding) instruction'],
    fails: {
      // It's a HardFault: bit 0 of a vector says Thumb, and has to be set (ARMv6-M B1.5.6).
      'should raise an SVCALL exception when `svc` instruction runs': 'the address in its vector table is even',
    },
  },
  'sio.spec.ts': { from: 'src/sio.spec.ts', skip: [] },
  // Peripheral specs: some clk_sys cycles pass between the test's accesses, as on a real bus.
  'pio.spec.ts': {
    from: 'src/peripherals/pio.spec.ts',
    skip: [],
    opts: '{ tick: 1000 }',
    fails: {
      // DBG_PADOUT is documented as bits 31:0, unmasked; rp2040js keeps only GPIO 0-29.
      'should execute a `MOV PINS, ~X` instruction': 'DBG_PADOUT bits 30-31',
      'should correctly `MOV PINS, ::X` instruction': 'DBG_PADOUT bits 30-31',
      'should correctly execute a program with `PULL` instruction': 'DBG_PADOUT bits 30-31',
      // A disabled state machine runs only what's written to SMx_INSTR; here it runs it on its next clock.
      'should correctly execute the `OUT EXEC` instructions': 'OUT EXEC on a disabled state machine',
      // rp2040js's assembler puts noBlock into the Block bit, so this PULL is non-blocking: no TXSTALL (3.4.7).
      'should set TXSTALL flag in FDEBUG when trying to pull from an empty TX FIFO and only clear it after TX is no longer stalled':
        'non-blocking PULL',
    },
  },
};
mkdirSync(new URL('upstream/', here), { recursive: true });
for (const [name, { from, skip, opts, fails = {} }] of Object.entries(specs)) {
  const at = new URL(from, clone);
  let s = readFileSync(at, 'utf8');
  s = s.replace(/from '(?:\.\.\/)+test-utils\/create-test-driver\.js'/, "from '../driver.js'");
  // Other relative imports: into the clone, from upstream/.
  s = s.replace(/from '(\.\.?\/[^']+)'/g, (m, path) => {
    if (path === '../driver.js') return m;
    const target = new URL(path, at).href.slice(clone.href.length);
    return `from '../rp2040js/${target}'`;
  });
  if (opts) s = s.replace('createTestDriver()', `createTestDriver(${opts})`);
  for (const t of skip) {
    const i = s.indexOf(`it('${t}'`);
    if (i < 0) throw new Error(`no test ${t} in ${name}`);
    s = s.slice(0, i) + 'it.skip' + s.slice(i + 2);
  }
  for (const [t, why] of Object.entries(fails)) {
    const i = s.indexOf(`it('${t}'`);
    if (i < 0) throw new Error(`no test ${t} in ${name}`);
    s = s.slice(0, i) + `// differs: ${why} (see sync.mjs)\n  it.fails` + s.slice(i + 2);
  }
  writeFileSync(new URL(`upstream/${name}`, here), `// copied from rp2040js (MIT) by sync.mjs; do not edit\n${s}`);
}
console.log('rp2040js', COMMIT.slice(0, 8), 'specs in tests/rp2040js/upstream');
