# Firmware build front end.
#
# Build flags (Cargo features, the LLVM optimisation pipeline, llc/ld arguments),
# tool resolution, exact IR module selection and the incremental link manifest
# all live in sdk/build_firmware.py. This Makefile stays a thin wrapper so there
# is exactly one source of truth for the build.

# Product inputs. The defaults are the shipping light product; every value is
# forwarded to sdk/build_firmware.py so the driver has no product literals of
# its own. Override on the command line, e.g.
#   make PACKAGE=fixture-product TARGET=fixture_switch \
#        VERSION_FILE=rust/crates/fixture-product/src/version.rs
# or use `make fixture`, which selects the non-shipping fixture product and its
# own gates without affecting the default/`check` surface.
TARGET        ?= lightblemesh
PACKAGE       ?= tlsr8266_mesh
VERSION_FILE  ?= rust/src/version.rs
LINKER_SCRIPT ?= sdk/boot.link

BUILD_DIR  = _build

# Cargo feature selection, e.g. `make FEATURES=rtt`. Forwarded verbatim to the
# driver, which normalises it and keeps one coherent IR module set per selection.
FEATURES ?=

# Normalise the Make-side feature list exactly like the build driver. This makes
# RTT a single exact feature selection, rather than a substring or mixed-feature match.
comma := ,
empty :=
space := $(empty) $(empty)
FEATURE_WORDS := $(sort $(subst $(comma), ,$(strip $(FEATURES))))
FEATURE_SLUG := $(if $(FEATURE_WORDS),$(subst $(space),-,$(FEATURE_WORDS)),default)

ifeq ($(strip $(FEATURES)),)
FEATURE_PROFILE = default
else
ifeq ($(FEATURE_WORDS),rtt)
FEATURE_PROFILE = rtt
else
ifeq ($(FEATURE_WORDS),default)
FEATURE_PROFILE = default
else
FEATURE_PROFILE = $(FEATURE_SLUG)
endif
endif
endif

# $(BUILD_DIR)/$(TARGET) is not a file make can reason about: always
# re-evaluate so a selection change can never leave a stale $(TARGET) in place.
.PHONY: all $(BUILD_DIR)/$(TARGET) $(BUILD_DIR)/$(TARGET).bin bump-version
all: $(BUILD_DIR)/$(TARGET).bin
$(BUILD_DIR)/$(TARGET):
	python3 sdk/build_firmware.py --package "$(PACKAGE)" --image-name "$(TARGET)" --version-file "$(VERSION_FILE)" --linker-script "$(LINKER_SCRIPT)" $(if $(FEATURES),--features "$(FEATURES)",) $(if $(LLC),--llc "$(LLC)",) $(if $(LLVM_LINK),--llvm-link "$(LLVM_LINK)",) $(if $(OPT),--opt "$(OPT)",) $(if $(filter-out default undefined,$(origin LD)),--ld "$(LD)",) $(if $(OBJCOPY),--objcopy "$(OBJCOPY)",)
$(BUILD_DIR)/$(TARGET).bin: $(BUILD_DIR)/$(TARGET)
	@:
bump-version:
	bash sdk/increment_version.sh "$(VERSION_FILE)"

# One stack baseline per image: the lamp (`TARGET=lightblemesh`) keeps
# `stack-baseline-<profile>.json`; any other TARGET gets
# `stack-baseline-<TARGET>-<profile>.json`, so `make check TARGET=<stem>` can
# never overwrite the lamp's baseline. STACK_BASELINE=<path> on the make command
# line still wins.
STACK_BASELINE = $(BUILD_DIR)/stack-baseline-$(if $(filter lightblemesh,$(TARGET)),,$(TARGET)-)$(FEATURE_PROFILE).json

# A feature build also refreshes the shared `_build/<TARGET>` copy, so a gate
# that read that path blindly would measure whichever selection happens to have
# been built last -- and would still pass. Resolve the artifact from the feature
# profile instead: the default selection keeps the documented
# `_build/lightblemesh` location, every other selection reads its own
# `_build/<profile>/` directory.
FEATURE_ELF = $(if $(filter default,$(FEATURE_PROFILE)),$(BUILD_DIR)/$(TARGET),$(BUILD_DIR)/$(FEATURE_PROFILE)/$(TARGET))
FEATURE_BIN = $(FEATURE_ELF).bin
BUILD_HINT = make$(if $(strip $(FEATURES)), FEATURES=$(FEATURES),)

.PHONY: stack-check
# Static stack/RAM gate: reads the linked ELF and fails on call cycles,
# unresolved or invalid direct call edges, IRQ soundness violations, a main
# stack that does not fit free SRAM, or an IRQ maximum above IRQ_STK_SIZE. It
# also retains a separate baseline JSON per feature selection. Does not rebuild.
stack-check:
	@if [ ! -f $(FEATURE_ELF) ]; then \
		echo "stack-check: $(FEATURE_ELF) not found for profile '$(FEATURE_PROFILE)'; run '$(BUILD_HINT)' first" >&2; \
		exit 2; \
	fi
	python3 sdk/stack_analysis.py --strict --elf $(FEATURE_ELF) --profile $(FEATURE_PROFILE) --baseline-json $(STACK_BASELINE)

.PHONY: stack-size-check
# Cross-image IRQ stack check: fails unless every gated baseline carries the same
# IRQ_STK_SIZE and that size equals round_up(worst irq_max, 0x100), so the stack
# neither overflows nor wastes SRAM. Needs the default, RTT and fixture
# baselines (named explicitly, so a missing one still fails) and also checks
# every other $(BUILD_DIR)/stack-baseline-*.json that exists, e.g. one written by
# `make check TARGET=<stem>`. A stale baseline is checked too; `make clean` (or
# deleting the file) removes it. CI runs it after the fixture build. Does not
# rebuild.
STACK_SIZE_BASELINES = $(sort $(BUILD_DIR)/stack-baseline-default.json $(BUILD_DIR)/stack-baseline-rtt.json $(BUILD_DIR)/stack-baseline-fixture.json $(wildcard $(BUILD_DIR)/stack-baseline-*.json))
stack-size-check:
	python3 sdk/stack_analysis.py --irq-size-check $(STACK_SIZE_BASELINES)

# Every feature selection retains the 128 KiB (131072 B) application-slot ceiling.
IMAGE_SIZE_LIMIT = 131072

.PHONY: image-size-check
# Fails if any build's application-slot image exceeds the flash limit. Does not rebuild.
image-size-check:
	@if [ ! -f $(FEATURE_BIN) ]; then \
		echo "image-size-check: $(FEATURE_BIN) not found for profile '$(FEATURE_PROFILE)'; run '$(BUILD_HINT)' first" >&2; \
		exit 2; \
	fi
	@size=$$(wc -c < $(FEATURE_BIN)); \
	echo "firmware image: $$size bytes (profile $(FEATURE_PROFILE), application-slot limit $(IMAGE_SIZE_LIMIT) B)"; \
	if [ $$size -gt $(IMAGE_SIZE_LIMIT) ]; then \
		echo "ERROR: firmware image $$size B exceeds $(IMAGE_SIZE_LIMIT) B application-slot ceiling" >&2; \
		exit 1; \
	fi

.PHONY: check
# All non-rebuilding static gates.
check: stack-check image-size-check

# Non-shipping fixture product (rust/crates/fixture-product). It exists to prove
# a second `Product` links through the same TC32 pipeline, so it is a gate, never
# a release artifact: no default goal, `all`, `check`, `stack-check` or
# `image-size-check` invocation reaches it, and CI never uploads its image.
FIXTURE_PACKAGE        = fixture-product
FIXTURE_TARGET         = fixture_switch
FIXTURE_VERSION_FILE   = rust/crates/fixture-product/src/version.rs
FIXTURE_STACK_BASELINE = $(BUILD_DIR)/stack-baseline-fixture.json

.PHONY: fixture
# Build $(BUILD_DIR)/$(FIXTURE_TARGET)[.bin] and gate it against its own stack
# baseline and the same 128 KiB application-slot ceiling. Recursing with the
# fixture selection reuses the one build recipe and the same two gate targets,
# so the product inputs and tool overrides stay a single source of truth.
fixture:
	$(MAKE) --no-print-directory \
		PACKAGE=$(FIXTURE_PACKAGE) \
		TARGET=$(FIXTURE_TARGET) \
		VERSION_FILE=$(FIXTURE_VERSION_FILE) \
		STACK_BASELINE=$(FIXTURE_STACK_BASELINE) \
		$(BUILD_DIR)/$(FIXTURE_TARGET).bin stack-check image-size-check

.PHONY: clean
clean:
	rm -rf $(BUILD_DIR)
	rm -rf rust/target/features

.PHONY: distclean
distclean: clean
	cd rust && cargo clean
	rm -rf rust/target/features
