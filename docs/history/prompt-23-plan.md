<!-- Full handoff, moved verbatim from docs/progress.md on 2026-12-19. Summary and current open questions: docs/progress.md. -->

## Prompt 23 planning (2026-12-19)

Split propagation work into 12 sessions in [prompt_23_prompts.md](../../prompt_23_prompts.md). Implementation starts with 23a, the independent Python P.526 reference. The LOS interpolation choice remains open for 23b and the optional ITM integration decision for 23k. No simulator, contract, dependency or golden changes.

The document checks passed. `cargo xtask ci` stopped in the CLI quickstart test outside the sandbox. The reference consumer missed the acknowledgement deadline for stream 0, block 0, also reproduced with the isolated quickstart test.
