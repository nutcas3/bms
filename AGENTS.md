# Project rules

- **No source file may exceed 600 lines.** Split by responsibility:
  driver crates split codec/command tables/NTC/PWM/driver struct into
  modules; test modules split by topic into a `tests/` submodule tree;
  firmware splits tasks/hardware-adapter/persistence into module files.
  `scripts/verify.sh` enforces the limit — a violation fails the gate.
- `scripts/verify.sh` is the required gate before every commit: fmt,
  workspace tests, clippy with warnings denied, embedded check/build for
  thumbv7em-none-eabihf in both feature configurations, memory budget
  validation, and the simulator scenario sweep.
- Never push without explicit user instruction.
- Never add generated-by or co-authored-by trailers to commit messages.
