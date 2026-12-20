# Contributing

Contributions are welcome. This repository focuses on keeping `@kviria/frames` fast, mathematically truthful, deterministic, and free of runtime dependencies.

## Development Setup

```bash
npm install
npm run check
npm run bench
```

## Guidelines

1. **Zero runtime dependencies:** `src/` must remain pure standard TypeScript/ES2022 with no runtime `dependencies` and no Node-only imports so it runs identically in browsers, Node.js, Bun, Deno, and edge runtimes.
2. **Geometric invariants:** Changes to street-side, egocentric, barrier, or intrinsic frame primitives must preserve rotational invariance, antipodal symmetry, corridor-band reversal invariance, and barrier symmetry in `test/property-invariants.test.ts`.
3. **Strict epistemic separation:** Never conflate missing geometry (`no_basis`) with geometric impossibility (`ill_posed`) or proximity/boundary uncertainty (`ambiguous`).
4. **Strict typing & linting:** Run `npm run check` (`typecheck`, `lint`, `build`, `test`) before opening a pull request.
5. **English only:** Code, comments, documentation, and commit messages are written in English.
