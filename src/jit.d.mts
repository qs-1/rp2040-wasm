export interface Jit {
  /** Compiles and installs the blocks the core has queued as hot. */
  pump(): void;
  stats: { blocks: number; modules: number; ms: number; failed: number };
}
export function createJit(instance: WebAssembly.Instance): Jit;
