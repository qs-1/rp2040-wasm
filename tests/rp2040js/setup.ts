// With PICO_JIT=1, notes per spec file how many single steps ran as compiled blocks.
import { appendFileSync } from 'node:fs';
import { afterAll, expect } from 'vitest';
import { jitStats, USE_JIT } from './chip.js';
afterAll(() => {
  if (!USE_JIT) return;
  const name = expect.getState().testPath?.split(/[\\/]/).pop();
  appendFileSync('jit-stats.txt', `${name}: ${jitStats.compiled} steps compiled, ${jitStats.interpreted} interpreted\n`);
});
