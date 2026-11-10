# MLAN provenance

NXP's OS-independent FullMAC host driver core ("MLAN"), BSD-3-Clause
(see `LICENSE` and the NXP BSD header in every file).

Taken unmodified from Fuchsia, which imported it from NXP's website after
Google's open-source review (`README.fuchsia`: "License: BSD"):

* repository: https://fuchsia.googlesource.com/fuchsia
* commit: 2235f03772874a91f05ee4952f8996f7c0f13c0a
* path: src/connectivity/wlan/drivers/third_party/nxp/nxpfmac/mlan/
* fetched: 2026-11-09

Includes `mlan_pcie.c`/`mlan_pcie.h` with `PCIE8897` support. Fuchsia
itself built only the SDIO variant (`SD8987`).

NXP's Linux release of the same code (mwifiex / mxm_wifiex) is GPL-2.0;
that copy is not used here. `mlan_module.c` is only for Linux builds
(`MODULE_LICENSE("Dual BSD/GPL")`) and is not compiled.

Keep these files unmodified where possible; put Redox-specific glue in
`../src/` (Rust) or `../shim/` (C).
