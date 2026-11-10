Vendored from https://gitlab.redox-os.org/redox-os/acpi.git branch redox-6.x commit 90cbe88, with a ConnectField fix (see src/aml/mod.rs).

- `aml/mod.rs` `do_logical_op`: a Buffer left operand no longer `panic!()`s
  when the right operand is not a Buffer (the SP3's `TPWR._STA` compares a
  1-bit GPIO field, read as a buffer, with `One`), and buffers longer than
  4 bytes no longer overflow the copy. Buffers convert to an integer from up
  to 8 little-endian bytes.
