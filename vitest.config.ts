import { defineConfig } from 'vitest/config';

export default defineConfig({
  test: {
    include: ['tests/**/*.test.ts', 'tests/rp2040js/upstream/*.spec.ts', 'tests/rp2040js/adapted/*.spec.ts'],
    setupFiles: ['tests/rp2040js/setup.ts'],
    testTimeout: 60_000,
  },
});
