TARGET ?= x86_64-unknown-redox
LINKER ?= $(shell redoxer env which $(shell redoxer env printenv LD))
BUILD_TYPE ?= release
BUILD_FLAGS ?= --release
CARGO ?= redoxer
CARGO_HOST ?= env -u CARGO -u RUSTFLAGS cargo

SRC_DIR ?= $(CURDIR)
BUILD_DIR ?= $(shell pwd)/target/$(TARGET)/build
DESTDIR ?= ./sysroot
SYSROOT ?= $(shell pwd)/target/$(TARGET)/sysroot
TARGET_DIR = $(BUILD_DIR)/$(TARGET)/$(BUILD_TYPE)
BUILD_FLAGS +=  --target-dir $(BUILD_DIR)

INITFS_BINS = ipcd init libc-try logd ramfs randd udsd zerod \
	acpid fbbootlogd hwd inputd lived \
	pcid pcid-spawner rtcd vesad
# xhcid + usbhubd + usbscsid: a USB disk (the SP3's SD card) can be the root.
INITFS_DRIVERS_BINS = nvmed virtio-blkd virtio-gpud xhcid usbhubd usbscsid
BASE_BINS = btctl fbcond getty inputd pcid pcid-spawner backlight battery netlogd redoxerd audiod dhcpd ptyd netstack nbdd netbench usbctl
DRIVERS_BINS = axged cdcecmd smscd lan75xxd btusbd mrvl8897d wilcd i2chidd e1000d ihdad ihdgd ixgbed rtl8139d rtl8168d \
	usbhidd usbhubd usbscsid virtio-netd xhcid dwc2d
SELFTEST_DIRS := $(patsubst selftests/%/Cargo.toml,%,$(wildcard selftests/*/Cargo.toml))
TEST_BINS := $(addsuffix -selftest,$(SELFTEST_DIRS))

ifneq (,$(filter i586-unknown-redox i686-unknown-redox x86_64-unknown-redox,$(TARGET)))
    INITFS_BINS += ps2d
    INITFS_DRIVERS_BINS += ahcid ided
    # Intel PCH TCO watchdog and the SP3 PCI/EC probe (port I/O)
    BASE_BINS += tcowd pciprobe
    DRIVERS_BINS += ac97d sb16d vboxd
endif

# FIXME fuse-abi's layout tests require structs containing a u64 to be 8-byte
# aligned on every target, but on 32-bit x86 they are only 4-byte aligned, so
# the crate fails to compile there. Remove this and add virtio-fsd directly to
# DRIVERS_BINS once fuse-abi is fixed.
ifeq (,$(filter i586-unknown-redox i686-unknown-redox,$(TARGET)))
    DRIVERS_BINS += virtio-fsd
endif

ifeq ($(TARGET),aarch64-unknown-redox)
	INITFS_BINS += bcm2835-sdhcid
	# devicetree platform drivers (started by hwd from hwd.d/*.toml)
	DRIVERS_BINS += pl061d genetd cpswd dpaad imxwdt rtiwdt udma-test
	# SD card (root filesystem): from the initfs hwd.d (hwd-initfs.toml)
	INITFS_DRIVERS_BINS += sdhcid zynqmp-gpiod wilcd bwfmd
	# TI K3: tiscid (power/clocks) and the Cadence USB3 xHCI (usb1 root disk) from the initfs hwd.d
	INITFS_DRIVERS_BINS += tiscid
endif

# i915d links drivers/graphics/lkpi/out/liblkpi.a, built for x86_64 by
# drivers/graphics/lkpi/build.sh (run fetch-vendor.sh, check.sh, build.sh
# before cooking base).
ifeq ($(TARGET),x86_64-unknown-redox)
    DRIVERS_BINS += i915d
endif

# For testing/benchmarking only
# BASE_BINS += drawbench

INITFS_CARGO_ARGS = $(foreach bin,$(INITFS_BINS),-p $(bin))
INITFS_DRIVERS_CARGO_ARGS = $(foreach bin,$(INITFS_DRIVERS_BINS),-p $(bin))
BASE_CARGO_ARGS = $(foreach bin,$(BASE_BINS),-p $(bin))
DRIVERS_CARGO_ARGS = $(foreach bin,$(DRIVERS_BINS),-p $(bin))
TEST_CARGO_ARGS = $(foreach bin,$(TEST_BINS),-p $(bin))

.PHONY: all base install install-base test test-gui test-ipcd selftests test-selftests test-virtio-fs

all: base
install: install-base

clean:
	rm -rf $(SRC_DIR)/target $(SRC_DIR)/sysroot $(SYSROOT) $(TARGET_DIR)

# test if booting
test: all
	$(MAKE) install
	REDOXER_SYSROOT=$(DESTDIR) redoxer exec true

test-selftests: all
	$(MAKE) install
	$(MAKE) selftests
	@for bin in $(TEST_BINS); do \
		cp -v "$(TARGET_DIR)/$$bin" "$(DESTDIR)/usr/bin"; \
	done
	@for d in $(SELFTEST_DIRS); do \
		run="$(SRC_DIR)/selftests/$$d/scripts/redoxer-run.sh"; \
		if [ -x "$$run" ]; then \
			REDOXER_SYSROOT=$(DESTDIR) "$$run"; \
		else \
			env -u REDOXER_SYSROOT redoxer exec --folder "$(DESTDIR)/:/" $$d-selftest; \
		fi; \
	done

test-virtio-fs: all
	$(MAKE) install
	$(MAKE) selftests
	cp -v "$(TARGET_DIR)/virtio-fsd-selftest" "$(DESTDIR)/usr/bin"
	REDOXER_SYSROOT=$(DESTDIR) $(SRC_DIR)/selftests/virtio-fsd/scripts/redoxer-run.sh

# test with interactive gui
test-gui: all
	$(MAKE) install
	REDOXER_SYSROOT=$(DESTDIR) redoxer exec --gui ion

# test the ipcd examples
test-ipcd: all
	$(MAKE) install
	$(CARGO) build --target $(TARGET) -p ipcd --examples --target-dir $(BUILD_DIR)/ipcd
	REDOXER_SYSROOT=$(DESTDIR) redoxer exec --folder $(SRC_DIR)/ipcd:/root --folder $(BUILD_DIR)/ipcd/$(TARGET)/debug:/root/target -- sh -- ipcd/redoxer.sh event main unnamed shm_demo
	# FIXME: shm is currently broken

clippy:
	redoxer clippy
	cd bootstrap && redoxer clippy

# -----------------------------------------------------------------------------
# base
# -----------------------------------------------------------------------------
$(SYSROOT)/bin/redoxfs:
	REDOXER_SYSROOT=$(SYSROOT) redoxer pkg redoxfs

base:
	@mkdir -pv "$(BUILD_DIR)"
# Build daemons and drivers
	CARGO_PROFILE_RELEASE_OPT_LEVEL=s CARGO_PROFILE_RELEASE_PANIC=abort \
		$(CARGO) build $(BUILD_FLAGS) \
		--manifest-path "$(SRC_DIR)/Cargo.toml" \
		$(BASE_CARGO_ARGS) $(DRIVERS_CARGO_ARGS)
# Build initfs daemons and drivers
# FIXME fix whatever issue (feature unification?) causes most logs to be omitted
# if this is merged with the above build command.
	CARGO_PROFILE_RELEASE_OPT_LEVEL=s CARGO_PROFILE_RELEASE_PANIC=abort \
		$(CARGO) build $(BUILD_FLAGS) \
		--manifest-path "$(SRC_DIR)/Cargo.toml" \
		$(INITFS_CARGO_ARGS) $(INITFS_DRIVERS_CARGO_ARGS)
# Build bootstrap
	cd "$(SRC_DIR)/bootstrap" && RUSTFLAGS= $(CARGO) rustc $(BUILD_FLAGS) \
		-- -Ctarget-feature=+crt-static -Clinker="$(LINKER)"

# Not part of the image. CI runs these under redoxer. the virtio-fsd-selftest
# package is the opt-in build for a live system.
selftests:
	@mkdir -pv "$(BUILD_DIR)"
		$(CARGO) build $(BUILD_FLAGS) \
		--manifest-path "$(SRC_DIR)/Cargo.toml" \
		$(TEST_CARGO_ARGS)

install-base: base $(SYSROOT)/bin/redoxfs
	@mkdir -pv "$(DESTDIR)/usr/bin" "$(DESTDIR)/usr/lib/drivers"
# Distribute binaries
	@for bin in $(BASE_BINS); do \
		cp -v "$(TARGET_DIR)/$$bin" "$(DESTDIR)/usr/bin"; \
	done
	@for bin in $(DRIVERS_BINS); do \
		cp -v "$(TARGET_DIR)/$$bin" "$(DESTDIR)/usr/lib/drivers"; \
	done
# Copy configurations
	@mkdir -pv "$(DESTDIR)/usr/lib/init.d/" "$(DESTDIR)/usr/lib/pcid.d/" "$(DESTDIR)/usr/lib/xhcid.d/"
	@cp -v "$(SRC_DIR)/init.d"/* "$(DESTDIR)/usr/lib/init.d/"
	@case " $(BASE_BINS) " in *" tcowd "*) ;; *) rm -fv "$(DESTDIR)/usr/lib/init.d/90_tcowd.service";; esac
	@find "$(SRC_DIR)/drivers" -maxdepth 3 -type f -name 'config.toml' | while read -r conf; do \
		driver=$$(basename "$$(dirname "$$conf")"); \
		cp -v "$$conf" "$(DESTDIR)/usr/lib/pcid.d/$$driver.toml"; \
	done
	@cp -v "$(SRC_DIR)/drivers/usb/xhcid/drivers.toml" "$(DESTDIR)/usr/lib/xhcid.d/"
# hwd.d: devicetree compatible -> driver, for the drivers built for this target
	@mkdir -pv "$(DESTDIR)/usr/lib/hwd.d/"
	@find "$(SRC_DIR)/drivers" -maxdepth 3 -type f -name 'hwd.toml' | while read -r conf; do \
		driver=$$(basename "$$(dirname "$$conf")"); \
		case " $(DRIVERS_BINS) " in *" $$driver "*) cp -v "$$conf" "$(DESTDIR)/usr/lib/hwd.d/$$driver.toml";; esac; \
	done

	rm -rf "$(BUILD_DIR)/initfs"
# Distribute initfs binaries
	@mkdir -pv "$(BUILD_DIR)/initfs/bin" "$(BUILD_DIR)/initfs/lib/drivers"
	for bin in $(INITFS_BINS); do \
		cp -v "$(TARGET_DIR)/$$bin" "$(BUILD_DIR)/initfs/bin"; \
	done
	for bin in $(INITFS_DRIVERS_BINS); do \
		cp -v "$(TARGET_DIR)/$$bin" "$(BUILD_DIR)/initfs/lib/drivers"; \
	done
	cp "$(SYSROOT)/bin/redoxfs" "$(BUILD_DIR)/initfs/bin"
# Copy initfs config files
	@mkdir -p "$(BUILD_DIR)/initfs/lib/init.d" "$(BUILD_DIR)/initfs/lib/pcid.d"
	cp "$(SRC_DIR)/init.initfs.d"/* "$(BUILD_DIR)/initfs/lib/init.d/"
	cp "$(SRC_DIR)/drivers/initfs.toml" "$(BUILD_DIR)/initfs/lib/pcid.d/initfs.toml"
	@mkdir -p "$(BUILD_DIR)/initfs/lib/xhcid.d"
	cp "$(SRC_DIR)/drivers/usb/xhcid/initfs.toml" "$(BUILD_DIR)/initfs/lib/xhcid.d/initfs.toml"
	@mkdir -p "$(BUILD_DIR)/initfs/lib/hwd.d"
	@find "$(SRC_DIR)/drivers" -maxdepth 3 -type f -name 'hwd-initfs.toml' | while read -r conf; do \
		driver=$$(basename "$$(dirname "$$conf")"); \
		case " $(INITFS_DRIVERS_BINS) " in *" $$driver "*) cp -v "$$conf" "$(BUILD_DIR)/initfs/lib/hwd.d/$$driver.toml";; esac; \
	done
# Per-build ID of this initfs (OxAIde-OS/base#44): new on every initfs build, read by init for the boot summary
	@mkdir -p "$(BUILD_DIR)/initfs/etc"
	@id="$$(git -C "$(SRC_DIR)" rev-parse --short=8 HEAD 2>/dev/null || echo nogit)-$$(cat /proc/sys/kernel/random/uuid 2>/dev/null || uuidgen)" && \
	printf '%s\n' "$$id" > "$(BUILD_DIR)/initfs/etc/build-id" && \
	date -u +%Y-%m-%dT%H:%M:%SZ > "$(BUILD_DIR)/initfs/etc/build-date" && \
	echo "initfs build id $$id"
# Build initfs
	$(CARGO_HOST) run --manifest-path "$(SRC_DIR)/initfs/tools/Cargo.toml" --bin redox-initfs-ar -- \
		"$(BUILD_DIR)/initfs" "$(TARGET_DIR)/bootstrap" -o "$(BUILD_DIR)/initfs.img"
# Distribute initfs
	@mkdir -pv "$(DESTDIR)/usr/lib/boot"
	cp -v "$(BUILD_DIR)/initfs.img" "$(DESTDIR)/usr/lib/boot/initfs"

# Device file symlinks
	@mkdir -pv "$(DESTDIR)/dev"
	ln -sf /scheme/null $(DESTDIR)/dev/null
	ln -sf /scheme/pty/ptmx $(DESTDIR)/dev/ptmx
	ln -sf /scheme/rand $(DESTDIR)/dev/random
	ln -sf /scheme/rand $(DESTDIR)/dev/urandom
	ln -sf /scheme/zero $(DESTDIR)/dev/zero
	ln -sf /scheme/libc/tty $(DESTDIR)/dev/tty
	ln -sf /scheme/libc/stdin $(DESTDIR)/dev/stdin
	ln -sf /scheme/libc/stdout $(DESTDIR)/dev/stdout
	ln -sf /scheme/libc/stderr $(DESTDIR)/dev/stderr
