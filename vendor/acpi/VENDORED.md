Vendored from https://gitlab.redox-os.org/redox-os/acpi.git branch redox-6.x commit 90cbe88, with a ConnectField fix (see src/aml/mod.rs).

- `aml/mod.rs` `do_logical_op`: a Buffer left operand no longer `panic!()`s
  when the right operand is not a Buffer (the SP3's `TPWR._STA` compares a
  1-bit GPIO field, read as a buffer, with `One`), and buffers longer than
  4 bytes no longer overflow the copy. Buffers convert to an integer from up
  to 8 little-endian bytes.
- `aml/mod.rs` `initialize_namespace`: runs `_REG(space, 1)` on every device
  for SystemMemory/SystemIO/PciConfig and each installed handler (upstream
  TODO), and no longer panics on a non-integer `_STA`.
- `aml/mod.rs` `SuperNameIfExists`: `LevelDoesNotExist` resolves to an
  unresolved reference, so `CondRefOf` of a path under a missing scope is
  false instead of an error (EC `_REG` → `PNOT` on the Surface Pro 3).
- `aml/mod.rs` `Notify`: no longer fails with `LibUnimplemented` (which
  aborted EC `_REG`, lid `_Q36`, `ALSD._STA`, ...). The target resolves to its
  path and the call is queued in `NOTIFICATIONS` (64 max); the OS drains it
  with `take_notifications()`.
