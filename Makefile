PROJECT := f2c23t_hello
VERSION ?= v2026.12.9
BUILD_ROOT ?= build
BUILD ?= $(BUILD_ROOT)
DIST ?= dist
# Before enlarging either slot, check the per-device calibration backup notes
# in docs/memory-map.md. Both targets reserve the final 4 KiB.
APP_BASE ?= 0x08008000
APP_FLASH_SIZE ?= 0x00038000
FW_STAGE_BASE ?= 0x08040000
HW_TARGET ?= lt-hw4
HW_TARGET_HW40 ?= 0
DMM_UART_BAUD ?= 9600
FPGA_SPI_BR ?= 2
SCOPE_HW_CAPTURE ?= 1
LEGACY_RING_TRIGGER ?= 1
SCOPE_UI_SAFE_STUB ?= 0
SCOPE_ANALOG_CONFIG ?= 1
SCOPE_ATTENUATOR_CONFIG ?= 1

CLANG ?= clang
RUST_LLD := $(shell find $(HOME)/.rustup/toolchains -path '*/bin/rust-lld' | head -1)
LLD_DIR := $(BUILD)/lld

CFLAGS := \
	-target armv7em-none-eabi \
	-mcpu=cortex-m4 \
	-mfpu=fpv4-sp-d16 \
	-mfloat-abi=softfp \
	-mthumb \
	-ffreestanding \
	-fno-builtin \
	-fdata-sections \
	-ffunction-sections \
	-fno-unwind-tables \
	-fno-asynchronous-unwind-tables \
	-Os \
	-Wall \
	-Wextra \
	-Werror \
	-I src \
	-DAPP_BASE_ADDR=$(APP_BASE)u \
	-DAPP_FLASH_SIZE_BYTES=$(APP_FLASH_SIZE)u \
	-DFW_STAGE_BASE_ADDR=$(FW_STAGE_BASE)u \
	-DHW_TARGET_HW40=$(HW_TARGET_HW40) \
	-DDMM_UART_BAUD=$(DMM_UART_BAUD) \
	-DFPGA_SPI_BR=$(FPGA_SPI_BR) \
	-DSCOPE_HW_CAPTURE=$(SCOPE_HW_CAPTURE) \
	-DSCOPE_UI_SAFE_STUB=$(SCOPE_UI_SAFE_STUB) \
	-DSCOPE_ANALOG_CONFIG=$(SCOPE_ANALOG_CONFIG) \
	-DSCOPE_ATTENUATOR_CONFIG=$(SCOPE_ATTENUATOR_CONFIG) \
	-DFIRMWARE_VERSION_TEXT='"$(VERSION)"'

ifeq ($(HW4_CH2_RAW_USB),1)
CFLAGS += -DHW4_CH2_RAW_USB=1
endif
ifeq ($(HW4_TAIL_USB),1)
CFLAGS += -DHW4_TAIL_USB=1
endif
ifdef HW4_LCD_QUIET_MIN_US
CFLAGS += -DHW4_LCD_QUIET_MIN_US=$(HW4_LCD_QUIET_MIN_US)
endif
ifeq ($(HW4_PB3_STOCK_READ),1)
CFLAGS += -DHW4_PB3_STOCK_READ=1
endif
ifeq ($(SCOPE_RATE_PROBE),1)
CFLAGS += -DSCOPE_RATE_PROBE=1
endif
ifeq ($(BATTERY_REF_PROBE),1)
CFLAGS += -DBATTERY_REF_PROBE=1
endif
ifeq ($(LEGACY_RING_TRIGGER):$(HW_TARGET_HW40),1:0)
CFLAGS += -DLEGACY_RING_TRIGGER=1
endif

LDFLAGS := \
	-target armv7em-none-eabi \
	-mcpu=cortex-m4 \
	-mfpu=fpv4-sp-d16 \
	-mfloat-abi=softfp \
	-mthumb \
	-nostdlib \
	-fuse-ld=lld \
	-B$(LLD_DIR) \
	-Wl,-T,$(BUILD)/linker.ld \
	-Wl,--gc-sections \
	-Wl,-Map,$(BUILD)/$(PROJECT).map

SRCS := src/startup.c src/board.c src/display.c src/font.c src/dmm.c src/dmm_text.c src/dmm_stats.c src/battery_calc.c src/hold_confirm.c src/ui_text.c src/ui_status.c src/scope_overlay.c src/settings.c src/fpga.c src/scope.c src/siggen.c src/fw_update.c src/screenshot.c src/w25q.c src/usb_msc.c src/bootloader.c src/ui.c src/main.c src/fft.c src/arb_csv.c src/gfx.c src/ui_fonts.c
ifeq ($(HW_TARGET_HW40),1)
FPGA_IMAGE := src/fpga_bitstream_hw4.c
else
FPGA_IMAGE := src/fpga_bitstream.c
endif
SRCS += src/fpga_clock.c src/scope_timebase.c
OBJS := $(patsubst src/%.c,$(BUILD)/%.o,$(SRCS)) $(BUILD)/fpga_packed.o

HOST_TEST_FLAGS := -std=c11 -O2 -Wall -Wextra -Werror -ffunction-sections -fdata-sections -fsanitize=address,undefined
ifeq ($(shell uname -s),Darwin)
HOST_TEST_LINK := -Wl,-dead_strip
else
HOST_TEST_LINK := -Wl,--gc-sections -lm
endif
HOST_TEST_LINK += src/fpga_clock.c src/scope_timebase.c src/dmm_text.c src/dmm_stats.c src/battery_calc.c src/hold_confirm.c src/ui_text.c src/ui_status.c src/scope_overlay.c
HOST_TEST_BINS := $(BUILD_ROOT)/tests/bootloader-old $(BUILD_ROOT)/tests/bootloader-hw4 \
                  $(BUILD_ROOT)/tests/bootloader_export-old $(BUILD_ROOT)/tests/bootloader_export-hw4 \
                  $(BUILD_ROOT)/tests/dmm-old $(BUILD_ROOT)/tests/dmm-hw4 \
                  $(BUILD_ROOT)/tests/scope_window-old $(BUILD_ROOT)/tests/scope_window-hw4 \
                  $(BUILD_ROOT)/tests/scope_measurements-old $(BUILD_ROOT)/tests/scope_measurements-hw4 \
                  $(BUILD_ROOT)/tests/fft $(BUILD_ROOT)/tests/settings $(BUILD_ROOT)/tests/settings-hw4 \
                  $(BUILD_ROOT)/tests/generator-old $(BUILD_ROOT)/tests/generator-hw4 \
                  $(BUILD_ROOT)/tests/fpga_timing-old $(BUILD_ROOT)/tests/fpga_timing-hw4 \
                  $(BUILD_ROOT)/tests/fpga_timing-hw4-stockread \
                  $(BUILD_ROOT)/tests/ui_render-old $(BUILD_ROOT)/tests/ui_render-hw4 \
                  $(BUILD_ROOT)/tests/gfx $(BUILD_ROOT)/tests/lcd-roll $(BUILD_ROOT)/tests/lcd-quiet $(BUILD_ROOT)/tests/runtime-timing $(BUILD_ROOT)/tests/runtime-timing-hw4 \
                  $(BUILD_ROOT)/tests/keys-old $(BUILD_ROOT)/tests/keys-hw4 \
                  $(BUILD_ROOT)/tests/fw_update-old $(BUILD_ROOT)/tests/fw_update-hw4 \
                  $(BUILD_ROOT)/tests/w25q-old $(BUILD_ROOT)/tests/w25q-hw4 \
                  $(BUILD_ROOT)/tests/dmm_beep-hw4 $(BUILD_ROOT)/tests/dmm_beep_main-hw4 \
                  $(BUILD_ROOT)/tests/arb_csv \
                  $(BUILD_ROOT)/tests/dmm_stats \
                  $(BUILD_ROOT)/tests/battery_calc $(BUILD_ROOT)/tests/hold_confirm \
                  $(BUILD_ROOT)/tests/scope_overlay

$(HOST_TEST_BINS): src/fpga_clock.c src/fpga_clock.h src/scope.h src/scope_timebase.h src/scope_timebase.c
$(BUILD)/scope.o $(BUILD)/ui.o $(BUILD)/scope_timebase.o: src/scope_timebase.h
$(BUILD)/board.o: src/key_timing.h src/elapsed_clock.h src/clock_tree.h
$(BUILD)/display.o $(BUILD)/scope.o: src/irq_guard.h
$(BUILD)/fpga.o $(BUILD)/scope.o $(BUILD)/ui.o $(BUILD)/siggen.o $(BUILD)/fpga_clock.o: src/fpga_clock.h
$(BUILD)/fpga.o: src/clock_tree.h src/fpga_bitstream.h
$(BUILD)/scope.o $(BUILD)/ui.o: src/scope.h
$(BUILD)/scope.o: src/scope_timer.h
$(BUILD)/dmm.o $(BUILD)/scope.o: src/clock_tree.h
$(BUILD_ROOT)/tests/dmm-old $(BUILD_ROOT)/tests/dmm-hw4 $(BUILD_ROOT)/tests/fpga_timing-old $(BUILD_ROOT)/tests/fpga_timing-hw4 $(BUILD_ROOT)/tests/ui_render-old $(BUILD_ROOT)/tests/ui_render-hw4: src/clock_tree.h
.DEFAULT_GOAL := all
.PHONY: all clean clean-dist release release-lt-hw4 release-hw4 hw4-ch2raw test preview screenshots

all: $(BUILD)/$(PROJECT).bin

$(BUILD_ROOT)/tests/fpga-unpack: tests/fpga_unpack.c src/fpga_bitstream.h
	@mkdir -p $(@D)
	$(CLANG) $(HOST_TEST_FLAGS) $< -o $@

test: $(HOST_TEST_BINS) $(BUILD_ROOT)/tests/ring-trigger $(BUILD_ROOT)/tests/fpga-unpack
	python3 tests/flash_layout.py
	python3 tests/iap_flash_mac.py
	python3 tests/fpga_pack.py $(BUILD_ROOT)/tests/fpga-unpack
	python3 tests/ring_fabric.py
	$(BUILD_ROOT)/tests/ring-trigger
	$(BUILD_ROOT)/tests/bootloader-old
	$(BUILD_ROOT)/tests/bootloader-hw4
	$(BUILD_ROOT)/tests/bootloader_export-old
	$(BUILD_ROOT)/tests/bootloader_export-hw4
	$(BUILD_ROOT)/tests/dmm-old
	$(BUILD_ROOT)/tests/dmm-hw4
	$(BUILD_ROOT)/tests/scope_window-old
	$(BUILD_ROOT)/tests/scope_window-hw4
	$(BUILD_ROOT)/tests/scope_measurements-old
	$(BUILD_ROOT)/tests/scope_measurements-hw4
	$(BUILD_ROOT)/tests/fft
	$(BUILD_ROOT)/tests/settings
	$(BUILD_ROOT)/tests/settings-hw4
	$(BUILD_ROOT)/tests/generator-old
	$(BUILD_ROOT)/tests/generator-hw4
	$(BUILD_ROOT)/tests/fpga_timing-old
	$(BUILD_ROOT)/tests/fpga_timing-hw4
	$(BUILD_ROOT)/tests/fpga_timing-hw4-stockread
	$(BUILD_ROOT)/tests/fw_update-old
	$(BUILD_ROOT)/tests/fw_update-hw4
	$(BUILD_ROOT)/tests/ui_render-old
	$(BUILD_ROOT)/tests/ui_render-hw4
	$(BUILD_ROOT)/tests/gfx
	$(BUILD_ROOT)/tests/lcd-roll
	$(BUILD_ROOT)/tests/lcd-quiet
	$(BUILD_ROOT)/tests/runtime-timing
	$(BUILD_ROOT)/tests/runtime-timing-hw4
	$(BUILD_ROOT)/tests/keys-old
	$(BUILD_ROOT)/tests/keys-hw4
	$(BUILD_ROOT)/tests/dmm_beep-hw4
	$(BUILD_ROOT)/tests/dmm_beep_main-hw4
	$(BUILD_ROOT)/tests/w25q-old
	$(BUILD_ROOT)/tests/w25q-hw4
	$(BUILD_ROOT)/tests/arb_csv
	$(BUILD_ROOT)/tests/dmm_stats
	$(BUILD_ROOT)/tests/battery_calc
	$(BUILD_ROOT)/tests/hold_confirm
	$(BUILD_ROOT)/tests/scope_overlay

$(BUILD_ROOT)/tests/bootloader-old $(BUILD_ROOT)/tests/bootloader-hw4: tests/bootloader.c src/bootloader.c src/bootloader.h src/app_config.h src/crc32.h
	@mkdir -p $(dir $@)
	$(CLANG) $(HOST_TEST_FLAGS) -DHW_TARGET_HW40=$(if $(filter %-hw4,$@),1,0) -DAPP_BASE_ADDR=$(if $(filter %-hw4,$@),0x08007000u,0x08008000u) $< $(HOST_TEST_LINK) -o $@

$(BUILD_ROOT)/tests/bootloader_export-old $(BUILD_ROOT)/tests/bootloader_export-hw4: tests/bootloader_export.c src/usb_msc.c src/usb_msc.h src/bootloader.h src/w25q.h src/fw_update.h src/stock_logo.h
	@mkdir -p $(dir $@)
	$(CLANG) $(HOST_TEST_FLAGS) -DHW_TARGET_HW40=$(if $(filter %-hw4,$@),1,0) -DAPP_BASE_ADDR=$(if $(filter %-hw4,$@),0x08007000u,0x08008000u) $< $(HOST_TEST_LINK) -o $@

$(BUILD_ROOT)/tests/generator-old $(BUILD_ROOT)/tests/generator-hw4: tests/generator.c src/ui.c src/siggen.c src/siggen.h src/fft.c src/settings.h src/fpga.h src/gfx.c src/ui_fonts.c
	@mkdir -p $(dir $@)
	$(CLANG) $(HOST_TEST_FLAGS) -DHW_TARGET_HW40=$(if $(filter %-hw4,$@),1,0) $< src/siggen.c src/fft.c src/gfx.c src/ui_fonts.c $(HOST_TEST_LINK) -o $@

$(BUILD_ROOT)/tests/fpga_timing-old $(BUILD_ROOT)/tests/fpga_timing-hw4: tests/fpga_timing.c src/fpga.c src/fpga.h src/hw.h src/scope_timer.h
	@mkdir -p $(dir $@)
	$(CLANG) $(HOST_TEST_FLAGS) -DHW_TARGET_HW40=$(if $(filter %-hw4,$@),1,0) $< $(HOST_TEST_LINK) -o $@

$(BUILD_ROOT)/tests/fpga_timing-hw4-stockread: tests/fpga_timing.c src/fpga.c src/fpga.h src/hw.h src/scope_timer.h src/clock_tree.h
	@mkdir -p $(dir $@)
	$(CLANG) $(HOST_TEST_FLAGS) -DHW_TARGET_HW40=1 -DHW4_PB3_STOCK_READ=1 $< $(HOST_TEST_LINK) -o $@

$(BUILD_ROOT)/tests/fw_update-old $(BUILD_ROOT)/tests/fw_update-hw4: tests/fw_update.c src/fw_update.c src/fw_update.h src/app_config.h src/hw.h src/stock_logo.h src/internal_flash.h
	@mkdir -p $(dir $@)
	$(CLANG) $(HOST_TEST_FLAGS) $(if $(filter %-hw4,$@),-DAPP_BASE_ADDR=0x08007000u -DAPP_FLASH_SIZE_BYTES=0x00079000u -DFW_STAGE_BASE_ADDR=0x08080000u,) $< $(HOST_TEST_LINK) -o $@

$(BUILD_ROOT)/tests/dmm-old $(BUILD_ROOT)/tests/dmm-hw4: tests/dmm.c src/dmm.c src/dmm.h src/ui.c src/settings.h src/hw.h Makefile
	@mkdir -p $(dir $@)
	$(CLANG) $(HOST_TEST_FLAGS) -DHW_TARGET_HW40=$(if $(filter %-hw4,$@),1,0) -DEXPECTED_FW_VERSION='"$(VERSION)"' -DFIRMWARE_VERSION_TEXT='"$(VERSION)"' $< $(HOST_TEST_LINK) -o $@

$(BUILD_ROOT)/tests/%-old: tests/%.c src/ui.c src/settings.h src/fft.h src/gfx.c src/ui_fonts.c
	@mkdir -p $(dir $@)
	$(CLANG) $(HOST_TEST_FLAGS) -DHW_TARGET_HW40=0 $< src/gfx.c src/ui_fonts.c $(HOST_TEST_LINK) -o $@

$(BUILD_ROOT)/tests/%-hw4: tests/%.c src/ui.c src/settings.h src/fft.h src/gfx.c src/ui_fonts.c
	@mkdir -p $(dir $@)
	$(CLANG) $(HOST_TEST_FLAGS) -DHW_TARGET_HW40=1 $< src/gfx.c src/ui_fonts.c $(HOST_TEST_LINK) -o $@

$(BUILD_ROOT)/tests/fft: tests/fft.c src/fft.c src/fft.h
	@mkdir -p $(dir $@)
	$(CLANG) $(HOST_TEST_FLAGS) $< $(HOST_TEST_LINK) -o $@

$(BUILD_ROOT)/tests/arb_csv: tests/arb_csv.c src/arb_csv.c src/arb_csv.h src/usb_msc.h src/w25q.h
	@mkdir -p $(dir $@)
	$(CLANG) $(HOST_TEST_FLAGS) $< $(HOST_TEST_LINK) -o $@

$(BUILD_ROOT)/tests/hold_confirm: tests/hold_confirm.c src/hold_confirm.c src/hold_confirm.h
	@mkdir -p $(dir $@)
	$(CLANG) $(HOST_TEST_FLAGS) $< $(HOST_TEST_LINK) -o $@

$(BUILD_ROOT)/tests/scope_overlay: tests/scope_overlay.c src/scope_overlay.c src/scope_overlay.h
	@mkdir -p $(dir $@)
	$(CLANG) $(HOST_TEST_FLAGS) $< $(HOST_TEST_LINK) -o $@

$(BUILD_ROOT)/tests/battery_calc: tests/battery_calc.c src/battery_calc.c src/battery_calc.h
	@mkdir -p $(dir $@)
	$(CLANG) $(HOST_TEST_FLAGS) $< $(HOST_TEST_LINK) -o $@

$(BUILD_ROOT)/tests/dmm_stats: tests/dmm_stats.c src/dmm_stats.c src/dmm_stats.h
	@mkdir -p $(dir $@)
	$(CLANG) $(HOST_TEST_FLAGS) $< $(HOST_TEST_LINK) -o $@

$(BUILD_ROOT)/tests/settings $(BUILD_ROOT)/tests/settings-hw4: tests/settings.c src/settings.c src/settings.h src/hw.h src/internal_flash.h src/crc32.h
	@mkdir -p $(dir $@)
	$(CLANG) $(HOST_TEST_FLAGS) -DHW_TARGET_HW40=$(if $(filter %-hw4,$@),1,0) $< $(HOST_TEST_LINK) -o $@

$(BUILD_ROOT)/tests/ui_render-old $(BUILD_ROOT)/tests/ui_render-hw4: tests/ui_render.c tools/host_display.h src/ui.c src/ui_status.c src/dmm.c src/display.c src/font.c src/gfx.c src/ui_fonts.c src/fft.c
	@mkdir -p $(dir $@)
	$(CLANG) $(HOST_TEST_FLAGS) -DHW_TARGET_HW40=$(if $(filter %-hw4,$@),1,0) $< src/gfx.c src/ui_fonts.c $(HOST_TEST_LINK) -o $@

$(BUILD_ROOT)/tests/keys-old $(BUILD_ROOT)/tests/keys-hw4: tests/keys.c src/board.c src/board.h src/key_timing.h
	@mkdir -p $(@D)
	$(CLANG) $(HOST_TEST_FLAGS) -DHW_TARGET_HW40=$(if $(filter %-hw4,$@),1,0) $< $(HOST_TEST_LINK) -o $@

$(BUILD_ROOT)/tests/dmm_beep-hw4: tests/dmm_beep.c tests/sparse_regs.h src/board.c src/board.h src/key_timing.h
	@mkdir -p $(@D)
	$(CLANG) $(HOST_TEST_FLAGS) -DHW_TARGET_HW40=1 $< $(HOST_TEST_LINK) -o $@

$(BUILD_ROOT)/tests/dmm_beep_main-hw4: tests/dmm_beep_main.c tests/sparse_regs.h src/main.c src/board.c src/board.h src/key_timing.h
	@mkdir -p $(@D)
	$(CLANG) $(HOST_TEST_FLAGS) -DHW_TARGET_HW40=1 $< $(HOST_TEST_LINK) -o $@

$(BUILD_ROOT)/tests/runtime-timing $(BUILD_ROOT)/tests/runtime-timing-hw4: tests/runtime_timing.c src/scope.c src/key_timing.h src/elapsed_clock.h
	@mkdir -p $(@D)
	$(CLANG) $(HOST_TEST_FLAGS) -DHW_TARGET_HW40=$(if $(filter %-hw4,$@),1,0) -DSCOPE_HW_CAPTURE=1 $< $(HOST_TEST_LINK) -o $@

$(BUILD_ROOT)/tests/ring-trigger: tests/ring_trigger.c tests/scope_measurements.c src/ui.c src/scope.h
	@mkdir -p $(@D)
	$(CLANG) $(HOST_TEST_FLAGS) -DHW_TARGET_HW40=0 -DLEGACY_RING_TRIGGER=1 $< src/gfx.c src/ui_fonts.c $(HOST_TEST_LINK) -o $@

$(BUILD_ROOT)/tests/lcd-roll $(BUILD_ROOT)/tests/lcd-quiet: tests/lcd_capture_quiet.c src/display.c src/display.h src/irq_guard.h
	@mkdir -p $(@D)
	$(CLANG) $(HOST_TEST_FLAGS) -DHW_TARGET_HW40=$(if $(filter %-quiet,$@),1,0) $< $(HOST_TEST_LINK) -o $@

$(BUILD_ROOT)/tests/gfx: tests/gfx.c src/gfx.c src/gfx.h src/ui_fonts.c src/ui_fonts.h
	@mkdir -p $(dir $@)
	$(CLANG) $(HOST_TEST_FLAGS) $< src/ui_fonts.c $(HOST_TEST_LINK) -o $@

$(BUILD_ROOT)/tests/w25q-old $(BUILD_ROOT)/tests/w25q-hw4: tests/w25q.c src/w25q.c src/w25q.h src/board.h src/hw.h
	@mkdir -p $(dir $@)
	$(CLANG) $(HOST_TEST_FLAGS) -DHW_TARGET_HW40=$(if $(filter %-hw4,$@),1,0) $< $(HOST_TEST_LINK) -o $@

# Render every screen on the host with the firmware's own drawing code:
# build/preview/*.ppm are the exact 320x240 framebuffers.
preview: tools/screen_preview.c tools/host_display.h src/ui.c src/ui_status.c src/dmm.c src/display.c src/gfx.c src/ui_fonts.c
	@mkdir -p $(BUILD_ROOT)/preview
	$(CLANG) -std=c11 -O1 -Wall -Wextra -ffunction-sections -fdata-sections -DHW_TARGET_HW40=1 -DSCOPE_UI_SAFE_STUB=0 -DSCREEN_PREVIEW_DIR='"$(BUILD_ROOT)/preview"' $< $(HOST_TEST_LINK) -o $(BUILD_ROOT)/preview/run
	$(BUILD_ROOT)/preview/run

# README screenshots: the preview frames at 2x, pixel-exact (needs Pillow).
screenshots: preview tools/ppm_to_png.py
	rm -f docs/screenshots/*.png
	python3 tools/ppm_to_png.py $(BUILD_ROOT)/preview docs/screenshots

$(LLD_DIR)/ld.lld:
	@test -n "$(RUST_LLD)" || (echo "rust-lld not found; install an ARM linker or Rust toolchain with rust-lld" >&2; exit 1)
	@mkdir -p $(LLD_DIR)
	@ln -sf "$(RUST_LLD)" $(LLD_DIR)/ld.lld

$(BUILD)/linker.ld: linker.ld $(BUILD)/compile.flags
	@mkdir -p $(BUILD)
	sed \
		-e 's/ORIGIN = 0x08008000/ORIGIN = $(APP_BASE)/' \
		-e 's/LENGTH = 224K/LENGTH = $(APP_FLASH_SIZE)/' \
		$< > $@

$(BUILD)/%.o: src/%.c
	@mkdir -p $(BUILD)
	$(CLANG) $(CFLAGS) -MMD -MP -c $< -o $@

# Recompile on a version or profile change even when reusing a build directory.
.PHONY: FORCE
$(BUILD)/compile.flags: FORCE
	@python3 tools/check_layout.py --layout-only $(APP_BASE) $(APP_FLASH_SIZE) $(FW_STAGE_BASE)
	@mkdir -p $(@D)
	@printf '%s\n' "$(CLANG)" $(CFLAGS) > $@.tmp
	@cmp -s $@.tmp $@ && rm $@.tmp || mv $@.tmp $@

$(OBJS): $(BUILD)/compile.flags
-include $(OBJS:.o=.d)

ifeq ($(LEGACY_RING_TRIGGER):$(HW_TARGET_HW40),1:0)
FPGA_IMAGE := $(BUILD)/ring-bitstream.c
$(BUILD)/ring-bitstream.c: tools/fpga/legacy_trigger.py tools/fpga/legacy-pretrigger.xor tools/fpga/legacy-force.xor tools/fpga/legacy-ready.xor src/fpga_bitstream.c
	@mkdir -p $(@D)
	python3 $< $@
endif

$(BUILD)/fpga_packed.c: $(FPGA_IMAGE) tools/fpga/pack.py
	@mkdir -p $(@D)
	python3 tools/fpga/pack.py $< $@

$(BUILD)/fpga_packed.o: $(BUILD)/fpga_packed.c src/fpga_bitstream.h
	$(CLANG) $(CFLAGS) -c $< -o $@

$(BUILD)/$(PROJECT).elf: $(OBJS) $(BUILD)/linker.ld $(LLD_DIR)/ld.lld
	$(CLANG) $(LDFLAGS) $(OBJS) -o $@

$(BUILD)/$(PROJECT).bin: $(BUILD)/$(PROJECT).elf tools/elf2bin.py tools/check_layout.py
	python3 tools/elf2bin.py $< $@ $(APP_BASE)
	python3 tools/check_layout.py $@ $(APP_BASE) $(APP_FLASH_SIZE) $(FW_STAGE_BASE)

clean:
	rm -rf $(BUILD_ROOT)

clean-dist:
	rm -rf $(DIST)

release: clean-dist
	$(MAKE) release-lt-hw4
	$(MAKE) release-hw4

LEGACY_BUILD = $(BUILD_ROOT)/lt-hw4$(if $(filter 1,$(LEGACY_RING_TRIGGER)),-ring,)
release-lt-hw4:
	$(MAKE) BUILD=$(LEGACY_BUILD) APP_BASE=0x08008000 HW_TARGET=lt-hw4 HW_TARGET_HW40=0 all
	@mkdir -p $(DIST)
	cp $(LEGACY_BUILD)/$(PROJECT).bin $(DIST)/F2C23T-$(VERSION)-08008000.bin

.PHONY: legacy-ring-test
legacy-ring-test:
	$(MAKE) BUILD_ROOT=$(BUILD_ROOT)/legacy-ring-test VERSION=$(VERSION)-BENCH SCOPE_RATE_PROBE=1 release-lt-hw4

release-hw4:
	$(MAKE) BUILD=$(BUILD_ROOT)/hw4.0 APP_BASE=0x08007000 APP_FLASH_SIZE=0x00079000 FW_STAGE_BASE=0x08080000 HW_TARGET=hw4.0 HW_TARGET_HW40=1 all
	@mkdir -p $(DIST)
	cp $(BUILD_ROOT)/hw4.0/$(PROJECT).bin $(DIST)/F2C23T-$(VERSION)-HW4.0-08007000.bin

# Test build: settings show the battery measured against VINTRV next to the usual value.
.PHONY: hw4-battery-probe
hw4-battery-probe:
	$(MAKE) BUILD_ROOT=$(BUILD_ROOT)/hw4-battery VERSION=$(VERSION)-BAT BATTERY_REF_PROBE=1 release-hw4

hw4-ch2raw:
	$(MAKE) BUILD_ROOT=$(BUILD_ROOT)/hw4-ch2raw VERSION=$(VERSION)-T3R HW4_CH2_RAW_USB=1 HW4_LCD_QUIET_MIN_US=0 release-hw4

.PHONY: hw4-pb3-ab hw4-lcd-quiet hw4-lcd-compare test-hw4-lcd-quiet
test-hw4-lcd-quiet: $(BUILD_ROOT)/tests/lcd-quiet
	$(BUILD_ROOT)/tests/lcd-quiet
	$(CLANG) $(HOST_TEST_FLAGS) -DHW_TARGET_HW40=1 -DHW4_LCD_QUIET_MIN_US=100 tests/scope_measurements.c src/gfx.c src/ui_fonts.c $(HOST_TEST_LINK) -o $(BUILD_ROOT)/tests/scope-quiet-extended
	$(BUILD_ROOT)/tests/scope-quiet-extended
	$(CLANG) $(HOST_TEST_FLAGS) -DHW_TARGET_HW40=1 -DHW4_LCD_QUIET_MIN_US=0 tests/scope_measurements.c src/gfx.c src/ui_fonts.c $(HOST_TEST_LINK) -o $(BUILD_ROOT)/tests/scope-quiet-control
	$(BUILD_ROOT)/tests/scope-quiet-control

hw4-lcd-quiet:
	$(MAKE) BUILD_ROOT=$(BUILD_ROOT)/hw4-lcd-quiet VERSION=$(VERSION)-T5A HW4_CH2_RAW_USB=1 HW4_TAIL_USB=1 HW4_PB3_STOCK_READ=0 HW4_LCD_QUIET_MIN_US=100 release-hw4

hw4-lcd-compare:
	$(MAKE) BUILD_ROOT=$(BUILD_ROOT)/q500a VERSION=$(VERSION)-Q500A HW4_CH2_RAW_USB=1 HW4_TAIL_USB=1 HW4_PB3_STOCK_READ=0 HW4_LCD_QUIET_MIN_US=500 release-hw4
	$(MAKE) BUILD_ROOT=$(BUILD_ROOT)/q100b VERSION=$(VERSION)-Q100B HW4_CH2_RAW_USB=1 HW4_TAIL_USB=1 HW4_PB3_STOCK_READ=0 HW4_LCD_QUIET_MIN_US=100 release-hw4

hw4-pb3-ab:
	$(MAKE) BUILD_ROOT=$(BUILD_ROOT)/hw4-pb3-a VERSION=$(VERSION)-T4A HW4_CH2_RAW_USB=1 HW4_TAIL_USB=1 HW4_PB3_STOCK_READ=0 HW4_LCD_QUIET_MIN_US=0 release-hw4
	$(MAKE) BUILD_ROOT=$(BUILD_ROOT)/hw4-pb3-b VERSION=$(VERSION)-T4B HW4_CH2_RAW_USB=1 HW4_TAIL_USB=1 HW4_PB3_STOCK_READ=1 HW4_LCD_QUIET_MIN_US=0 release-hw4
