# Provenance of the nouveau files that carry no licence notice

Upstream: Linux, `drivers/gpu/drm/nouveau`, commit `8e6c3adc3a617e5bc13163945af4cbece30ee0f3`
(https://git.kernel.org/pub/scm/linux/kernel/git/torvalds/linux.git).

42 of the 1066 vendored files contain no licence notice. This file records why they are treated
as MIT, like the rest of nouveau. Method: the full Linux history was read (blobless clone) for each
file; the evidence below is from that history. The out-of-tree repository
gitlab.freedesktop.org/skeggsb/nouveau could not be read (it answers automated clients with a
bot challenge, which was not bypassed); nothing here depends on it.

## Evidence (applies to all 42 files)

1. **Single original author, the nouveau maintainer.** Every file was first added by Ben Skeggs
   (Red Hat; one file under an NVIDIA address), in commits that also add or change MIT-licensed
   files of the same directories. No file ever carried a licence notice, not even in its first
   version, and none was ever labelled GPL in the tree.
2. **Maintainer statement.** Commit `b0f84a84fff1` (Ben Skeggs, 2019-07-05, "drm/nouveau: fix
   bogus GPL-2 license header"): "The bulk SPDX addition made all these files into GPL-2.0
   licensed files. However the remainder of the project is MIT-licensed, these files were simply
   missing the boiler plate and got caught up in the global update." The same fix was sent
   earlier by Ilia Mirkin (`b7019ac550eb`, 2019-06-19). The commit touches the Kbuild files; it
   states the licence of the whole project and the cause of the missing boilerplate.
3. **Project licence.** `nouveau_drm.c` declares `MODULE_LICENSE("GPL and additional rights")`
   (the kernel tag for the MIT-style grant), and `nouveau_ttm.c` is `GPL-2.0 OR MIT`
   (`eee3dc56e22e`, "This is dual licensed under GPL-2.0 or MIT").
4. **Derived files** (listed in the table) were moved out of files that do carry the MIT text.
5. **Later contributors** (listed per file) are other nouveau/DRM developers working under the
   same project licence.

Limit of this evidence: it is project-level and by the author, not a per-file notice. If anyone
wants a stricter bar, the 27 files that the aarch64 build actually includes (`needed.txt`) are the
ones that would have to be rewritten first.

## Per file

| file (under `src/`) | first added | author | contributors (commits) | origin |
|---|---|---|---|---|
| `include/nvfw/acr.h` | `22dcda45a3d1` 2020-01-15 | Ben Skeggs | Ben Skeggs(2) | new file |
| `include/nvfw/pmu.h` | `86ce2a71539c` 2020-01-15 | Ben Skeggs | Ben Skeggs(3); Timur Tabi(1) | 7 of 25 lines moved from nvkm/falcon/msgqueue_0137c63d.c (MIT) |
| `include/nvfw/sec2.h` | `86ce2a71539c` 2020-01-15 | Ben Skeggs | Ben Skeggs(5); Timur Tabi(1) | 5 of 15 lines moved from nvkm/falcon/msgqueue_0148cdec.c (MIT) |
| `include/nvif/clb069.h` | `13e957290647` 2018-05-08 | Ben Skeggs | Ben Skeggs(2) | new file |
| `include/nvif/disp.h` | `0d4a2c5767dc` 2018-05-08 | Ben Skeggs | Ben Skeggs(5) | new file |
| `include/nvif/fifo.h` | `cc36205085bb` 2018-05-08 | Ben Skeggs | Ben Skeggs(2) | new file |
| `include/nvif/if0008.h` | `eea5cf0f0170` 2017-11-01 | Ben Skeggs | James Jones(1); Ben Skeggs(1) | new file |
| `include/nvif/if000a.h` | `eaf1a69110f4` 2017-11-01 | Ben Skeggs | Ben Skeggs(2) | new file |
| `include/nvif/if000b.h` | `957e18a70da1` 2017-11-01 | Ben Skeggs | Ben Skeggs(1) | new file |
| `include/nvif/if000c.h` | `806a73356537` 2017-11-01 | Ben Skeggs | Ben Skeggs(5); Danilo Krummrich(1); Alistair Popple(1) | new file |
| `include/nvif/if000d.h` | `5b17f3624efa` 2017-11-01 | Ben Skeggs | Ben Skeggs(2) | new file |
| `include/nvif/if500b.h` | `0766116157bf` 2017-11-01 | Ben Skeggs | Ben Skeggs(1) | new file |
| `include/nvif/if500d.h` | `9f6219fde745` 2017-11-01 | Ben Skeggs | Ben Skeggs(2) | new file |
| `include/nvif/if900b.h` | `68af607d269c` 2017-11-01 | Ben Skeggs | Ben Skeggs(1) | new file |
| `include/nvif/if900d.h` | `540a1dde57bf` 2017-11-01 | Ben Skeggs | Ben Skeggs(2) | new file |
| `include/nvif/ifb00d.h` | `5f300fed6455` 2017-11-01 | Ben Skeggs | Ben Skeggs(2) | new file |
| `include/nvif/ifc00d.h` | `8e39abff4588` 2017-11-01 | Ben Skeggs | Ben Skeggs(4) | new file |
| `include/nvif/mem.h` | `c83c4097eba8` 2017-11-01 | Ben Skeggs | Ben Skeggs(3) | new file |
| `include/nvif/mmu.h` | `eea5cf0f0170` 2017-11-01 | Ben Skeggs | Ben Skeggs(3); James Jones(1) | new file |
| `include/nvif/push006c.h` | `d9a91300ae21` 2020-06-22 | Ben Skeggs | Ben Skeggs(1) | new file |
| `include/nvif/push206e.h` | `d9a91300ae21` 2020-06-22 | Ben Skeggs | Ben Skeggs(1) | new file |
| `include/nvif/push507c.h` | `34cf8cae288e` 2020-06-20 | Ben Skeggs | Ben Skeggs(2) | new file |
| `include/nvif/push906f.h` | `d9a91300ae21` 2020-06-22 | Ben Skeggs | Ben Skeggs(2) | new file |
| `include/nvif/pushc37b.h` | `bea8395ccf17` 2020-06-21 | Ben Skeggs | Ben Skeggs(1) | new file |
| `include/nvif/pushc97b.h` | `6cc6e08d4542` 2025-02-04 | Ben Skeggs | Ben Skeggs(1) | new file |
| `include/nvif/timer.h` | `ed3d1489d271` 2020-02-17 | Ben Skeggs | Ben Skeggs(1) | 7 of 15 lines moved from include/nvif/device.h (MIT) |
| `include/nvif/user.h` | `37e1c45a58b5` 2018-05-08 | Ben Skeggs | Ben Skeggs(3) | new file |
| `include/nvif/vmm.h` | `920d2b5ef215` 2017-11-01 | Ben Skeggs | Ben Skeggs(3); Danilo Krummrich(1) | new file |
| `include/nvkm/core/falcon.h` | `a128bbfacc06` 2020-01-15 | Ben Skeggs | Ben Skeggs(23); Timur Tabi(1) | new file |
| `include/nvkm/core/oclass.h` | `1f474be9a89e` 2017-11-01 | Ben Skeggs | Ben Skeggs(2) | 14 of 15 non-trivial lines removed from include/nvkm/core/object.h (MIT notice text) in the same commit |
| `include/nvkm/subdev/fault.h` | `1ce466894b53` 2018-05-08 | Ben Skeggs | Ben Skeggs(12); Thierry Reding(2) | new file |
| `include/nvkm/subdev/gsp.h` | `78cdadb8405e` 2019-02-12 | Ben Skeggs | Ben Skeggs(26); Timur Tabi(4); Lyude Paul(4); Zhi Wang(3); Dave Airlie(2); Maxime Ripard(1); Colin Ian King(1) | new file |
| `nvkm/engine/ce/fuc/gf100.fuc3` | `bd6c5cab95a4` 2015-01-14 | Ben Skeggs | Ben Skeggs(1) | new file |
| `nvkm/engine/ce/fuc/gt215.fuc3` | `bd6c5cab95a4` 2015-01-14 | Ben Skeggs | Ben Skeggs(1) | new file |
| `nvkm/engine/fifo/runl.h` | `d94470e9d150` 2022-06-01 | Ben Skeggs | Ben Skeggs(16) | new file |
| `nvkm/subdev/acr/priv.h` | `67e7c6cf8f52` 2020-01-15 | Ben Skeggs | Ben Skeggs(9); Mikko Perttunen(1) | new file |
| `nvkm/subdev/fault/priv.h` | `36780d7eee82` 2018-05-08 | Ben Skeggs | Ben Skeggs(10); Thierry Reding(1) | new file |
| `nvkm/subdev/mmu/mem.h` | `eaf1a69110f4` 2017-11-01 | Ben Skeggs | Ben Skeggs(4) | new file |
| `nvkm/subdev/mmu/umem.h` | `c83c4097eba8` 2017-11-01 | Ben Skeggs | Ben Skeggs(2) | new file |
| `nvkm/subdev/mmu/ummu.h` | `eea5cf0f0170` 2017-11-01 | Ben Skeggs | Ben Skeggs(1) | new file |
| `nvkm/subdev/mmu/uvmm.h` | `920d2b5ef215` 2017-11-01 | Ben Skeggs | Ben Skeggs(1) | new file |
| `nvkm/subdev/mmu/vmm.h` | `806a73356537` 2017-11-01 | Ben Skeggs | Ben Skeggs(28); Dave Airlie(3); Zheng Bin(1); Ralph Campbell(1); Danilo Krummrich(1); Alistair Popple(1) | new file |

## DRM layer (`src-drm/`, added with `fetch-drm.sh`)

Two headers of the nouveau DRM layer carry no notice. They are treated as MIT on the same evidence and
rule as the 42 files above (decision of the project orchestrator, 2026-12-24: single original author Ben
Skeggs, no notice at any point in the history). History read through the GitHub commits API for the
Linux tree; both files are new files (not moved out of a licensed file) added by Ben Skeggs with no notice
in their first version, and no later commit adds, removes or changes a notice.

| file (under `src-drm/nouveau/`) | first added | author | contributors (commits) | origin |
|---|---|---|---|---|
| `nouveau_vmm.h` | `24e8375b1bfd` 2017-10-31 | Ben Skeggs | Ben Skeggs(7) | new file |
| `nouveau_mem.h` | `9ce523cc3bf2` 2017-10-31 | Ben Skeggs | Ben Skeggs(9); Christian König(5); Dave Airlie(1); Danilo Krummrich(1); Arunpravin Paneer Selvam(1) | new file (later commits are TTM API renames and the VM_BIND change) |

`nouveau_svm.h` has no notice either, was written by several authors (Ben Skeggs, Jérôme Glisse, Ralph
Campbell, Balbir Singh) and is **not vendored**: `lkpi/include/redox/nouveau-drm/nouveau_svm.h` is a small
stand-in of our own (BSD-2-Clause) that disables SVM.
`nouveau_ttm.c` is `GPL-2.0 OR MIT` and is used under the MIT option, as recorded above.
