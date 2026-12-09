#include "../src/hw.h"
#include "../src/bootloader.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static uint32_t registers[1024];
static uint16_t registers16[1024];
static uint32_t *test_reg(uint32_t addr) {
    assert(addr < FLASH_R_BASE || addr >= FLASH_R_BASE + 0x100u);
    return &registers[(addr / 4u) % 1024u];
}
#undef REG32
#define REG32(addr) (*test_reg(addr))
#undef REG16
#define REG16(addr) (registers16[((addr) / 2u) % 1024u])
#include "../src/usb_msc.c"

static uint8_t disk[40u * 1024u * 1024u];
static uint8_t logo[STOCK_LOGO_MAX_BYTES];
static unsigned logo_source_reads;
const uint8_t *fw_update_stock_logo(void) { ++logo_source_reads; return logo; }
static uint8_t source_data[BOOTLOADER_SIZE];
static uint8_t readable;
static uint8_t valid_vectors;
static uint8_t update_busy;
static uint8_t injected_update_error;
static fw_update_status_t test_update_status;
static unsigned writes;
static unsigned reads;
static unsigned staged_chunks;
static unsigned fail_write;
static unsigned fail_read;
static uint32_t corrupt_addr;
static uint8_t corrupt_pending;
static uint8_t last_progress;
static uint8_t saw_completion;
static uint32_t remote_freq;
static unsigned remote_freq_calls;
static uint8_t remote_duty;
static uint8_t remote_main_mode;
static uint8_t remote_dmm_mode;
static unsigned remote_main_mode_calls;
static unsigned remote_dmm_mode_calls;
static uint32_t clock_ticks;
static uint32_t test_ms;
static const uint8_t *async_source;
static uint32_t async_address;
static unsigned async_steps;
static unsigned async_starts;

uint8_t bootloader_readable(void) { return readable; }
uint8_t bootloader_vectors_valid(const uint8_t *data) { assert(data == source_data); return valid_vectors; }
const uint8_t *bootloader_source(void) { return source_data; }
uint32_t bootloader_crc32(const uint8_t *data, uint32_t len) {
    assert(data == source_data && len == BOOTLOADER_SIZE); return 0x12345678u;
}
uint16_t bootloader_describe(char *out, uint16_t capacity, uint32_t crc, const char *version) {
    assert(capacity >= 64u && crc == 0x12345678u && !strcmp(version, "v2026.10.1"));
    strcpy(out, "bootloader metadata\r\nCRC32: 12345678\r\n");
    return (uint16_t)strlen(out);
}
void w25q_init(void) {}
uint32_t w25q_capacity_bytes(void) { return sizeof(disk); }
uint8_t w25q_read(uint32_t addr, uint8_t *dst, uint16_t len) {
    ++reads;
    if (reads == fail_read) return 0;
    assert(addr <= sizeof(disk) && len <= sizeof(disk) - addr);
    memcpy(dst, disk + addr, len);
    if (corrupt_pending && addr == corrupt_addr) { dst[0] ^= 1u; corrupt_pending = 0; }
    return 1;
}
uint8_t w25q_write_sector(uint32_t addr, const uint8_t *src) {
    assert(!(addr % MSC_SECTOR_SIZE) && addr <= sizeof(disk) - MSC_SECTOR_SIZE);
    if (++writes == fail_write) return 0;
    memcpy(disk + addr, src, MSC_SECTOR_SIZE);
    return 1;
}
uint8_t w25q_write_sector_start(uint32_t addr, const uint8_t *src) {
    if (async_steps) return 0;
    assert(!(addr % MSC_SECTOR_SIZE) && src);
    async_source = src;
    async_address = addr;
    async_steps = 4;
    ++async_starts;
    return 1;
}
w25q_write_status_t w25q_write_sector_poll(void) {
    assert(async_steps);
    if (--async_steps) return W25Q_WRITE_BUSY;
    return w25q_write_sector(async_address, async_source) ? W25Q_WRITE_DONE : W25Q_WRITE_ERROR;
}
uint8_t w25q_write_sector_busy(void) { return async_steps != 0; }
uint32_t board_wall_cycles(void) { return clock_ticks; }
uint32_t board_millis(void) { return test_ms; }
void delay_ms(uint32_t ms) { (void)ms; }
void fw_update_status(fw_update_status_t *status) {
    *status = test_update_status;
    if (update_busy) status->state = FW_UPDATE_STATE_STAGING;
}
void fw_update_clear(void) { memset(&test_update_status, 0, sizeof(test_update_status)); }
void fw_update_staging_failed(void) {
    if (test_update_status.state != FW_UPDATE_STATE_ERROR) {
        test_update_status.state = FW_UPDATE_STATE_ERROR;
        test_update_status.error = FW_UPDATE_ERR_ORDER;
    }
}
uint8_t fw_update_request_apply(void) { return 0; }
uint8_t fw_update_note_file(uint32_t base_lba, uint32_t size, fw_logo_backup_fn backup, const void *storage) {
    if (HW_TARGET_HW40 && size > 256u * 1024u && !backup(storage)) {
        test_update_status.state = FW_UPDATE_STATE_ERROR;
        test_update_status.error = FW_UPDATE_ERR_LOGO_BACKUP;
        return 0;
    }
    test_update_status.state = FW_UPDATE_STATE_STAGING;
    test_update_status.base_lba = base_lba;
    test_update_status.expected_size = size;
    return 1;
}
void fw_update_usb_data(uint32_t lba, uint16_t sector_offset, const uint8_t *data, uint16_t len) {
    ++staged_chunks;
    (void)lba; (void)sector_offset; (void)data; (void)len;
    if (injected_update_error) {
        test_update_status.state = FW_UPDATE_STATE_ERROR;
        test_update_status.error = injected_update_error;
    }
}
void ui_set_dmm_mode(uint8_t mode) { remote_dmm_mode = mode; ++remote_dmm_mode_calls; }
void ui_set_main_mode(uint8_t mode) { remote_main_mode = mode; ++remote_main_mode_calls; }
void ui_scope_frequency_text(char out[12], uint8_t idx) { strcpy(out, idx ? "--" : "0.4Hz"); }
void ui_scope_set_running(uint8_t run) { (void)run; }
void ui_scope_trigger_auto(void) {}
void ui_scope_step_timebase(int8_t dir) { (void)dir; }
void ui_scope_step_vdiv(uint8_t ch, int8_t dir) { (void)ch; (void)dir; }
static unsigned screenshot_requests;
static uint32_t injected_keys;
void ui_request_screenshot(void) { ++screenshot_requests; }
void ui_inject_keys(uint32_t events) { injected_keys |= events; }
void ui_gen_set_output(uint8_t run) { (void)run; }
void ui_gen_set_frequency(uint32_t hz) { remote_freq = hz; ++remote_freq_calls; }
void ui_gen_set_wave(uint8_t wave) { (void)wave; }
void ui_gen_set_amplitude(uint8_t tenths_v) { (void)tenths_v; }
void ui_gen_set_duty(uint8_t duty_percent) { remote_duty = duty_percent > 100u ? 100u : duty_percent; }
uint8_t ui_gen_is_running(void) { return 0; }
const char *ui_firmware_version(void) { return "v0.0.0-test"; }
uint32_t ui_gen_frequency(void) { return remote_freq; }
uint8_t ui_gen_wave(void) { return 0; }
uint8_t ui_gen_amplitude(void) { return 33; }
uint8_t ui_gen_duty(void) { return remote_duty; }
uint8_t screenshot_render_current(uint32_t offset, uint8_t *dst, uint16_t len) {
    for (uint16_t i = 0; i < len; ++i) dst[i] = (uint8_t)(offset + i);
    return 1;
}
static void progress(uint8_t percent) {
    assert(percent >= last_progress && percent <= 100);
    last_progress = percent;
    saw_completion |= percent == 100;
}

static raw_fat_volume_t setup(uint16_t sector_bytes, uint8_t type, uint8_t spc) {
    raw_fat_volume_t fat;
    memset(disk, 0, sizeof(disk));
    memset(registers, 0, sizeof(registers));
    memset(registers16, 0, sizeof(registers16));
    usb_ready = usb_configured = 0;
    msc_state = MSC_IDLE;
    msc_out_pending = raw_flush_pending = 0;
    usb_suspended = 0;
    async_steps = async_starts = 0;
    clock_ticks = 0;
    test_ms = msc_update_quiet_since_ms = 0;
    logo_source_reads = 0;
    raw_write_loaded = raw_write_dirty = raw_write_failed = 0;
    raw_update_scan_pending = raw_update_streaming = msc_update_candidate = 0;
    logo_update_write_protect = 0;
    readable = valid_vectors = 1;
    update_busy = corrupt_pending = saw_completion = last_progress = 0;
    injected_update_error = FW_UPDATE_ERR_NONE;
    fw_update_clear();
    writes = fail_write = fail_read = 0;
    staged_chunks = 0;
    for (unsigned i = 0; i < sizeof(source_data); ++i) source_data[i] = (uint8_t)(i * 31u);
    uint32_t clusters = type == FAT_TYPE_12 ? 600u : (type == FAT_TYPE_16 ? 4200u : 66000u);
    // FAT32 uses a small synthetic BPB but enough clusters to select the type.
    uint32_t fat_sectors = type == FAT_TYPE_32 ? 520u : 24u;
    uint32_t root_sectors = type == FAT_TYPE_32 ? 0 : 2;
    uint32_t total = 1u + 2u * fat_sectors + root_sectors + clusters * spc;
    disk[0] = 0xEB;
    put_le16(disk + 11, sector_bytes);
    disk[13] = spc;
    put_le16(disk + 14, 1);
    disk[16] = 2;
    put_le16(disk + 17, (uint16_t)(root_sectors * sector_bytes / 32u));
    put_le32(disk + 32, total);
    if (type == FAT_TYPE_32) {
        put_le32(disk + 36, fat_sectors);
        put_le32(disk + 44, 2);
    } else {
        put_le16(disk + 22, (uint16_t)fat_sectors);
    }
    disk[510] = 0x55; disk[511] = 0xAA;
    assert(raw_fat_mount(&fat) && fat.type == type);
    if (type == FAT_TYPE_32) {
        for (uint8_t copy = 0; copy < fat.fat_count; ++copy)
            assert(raw_fat_write_entry_copy(&fat, copy, 2, 0x0FFFFFFFu));
    }
    uint8_t *root = disk + fat.root_lba * sector_bytes;
    memcpy(root, "KEEP    CSV", 11);
    root[11] = 0x20;
    // Garbage after the end marker must not become visible after export.
    memset(root + 96, 0xAB, 32);
    writes = 0;
    return fat;
}

static void check_file(const raw_fat_volume_t *fat, const uint8_t *entry,
                       const uint8_t *expected, uint32_t size) {
    assert(le32_at(entry + 28) == size && entry[12] == 0x18);
    uint32_t cluster = (uint32_t)entry[26] | ((uint32_t)entry[27] << 8) |
        ((uint32_t)entry[20] << 16) | ((uint32_t)entry[21] << 24);
    uint32_t offset = 0;
    while (offset < size) {
        uint32_t bytes = (uint32_t)fat->bytes_per_sector * fat->sectors_per_cluster;
        if (bytes > size - offset) bytes = size - offset;
        assert(!memcmp(disk + raw_fat_cluster_lba(fat, cluster) * fat->bytes_per_sector,
                       expected + offset, bytes));
        offset += bytes;
        assert(raw_fat_next_cluster(fat, cluster, &cluster));
    }
    assert(raw_fat_cluster_is_eoc(fat, cluster));
}

static void test_export(uint16_t sector_bytes, uint8_t type, uint8_t spc) {
    raw_fat_volume_t fat = setup(sector_bytes, type, spc);
    usb_ready = usb_configured = 1;
    assert(usb_msc_export_bootloader("v2026.10.1", progress) == BOOT_EXPORT_OK);
    assert(usb_ready && !usb_configured && saw_completion);
    uint8_t *root = disk + fat.root_lba * sector_bytes;
    assert(!memcmp(root, "KEEP    CSV", 11));
    assert(!memcmp(root + 32, BOOTLOADER_FAT_NAME, 11));
    assert(!memcmp(root + 64, BOOTLOADER_FAT_INFO_NAME, 11));
    assert(root[96] == 0);
    assert(!root_entry_name_has_f2c23t(root + 32));
    raw_fat_file_t update;
    assert(!raw_fat_find_update_file(&fat, &update));
    check_file(&fat, root + 32, source_data, BOOTLOADER_SIZE);
    const char *info = "bootloader metadata\r\nCRC32: 12345678\r\n";
    check_file(&fat, root + 64, (const uint8_t *)info, (uint32_t)strlen(info));
    for (uint32_t off = 0; off < fat.sectors_per_fat * sector_bytes; ++off)
        assert(disk[fat.fat_lba * sector_bytes + off] ==
               disk[(fat.fat_lba + fat.sectors_per_fat) * sector_bytes + off]);
    source_data[9] ^= 0x5Au;
    last_progress = saw_completion = 0;
    assert(usb_msc_export_bootloader("v2026.10.1", progress) == BOOT_EXPORT_OK);
    check_file(&fat, root + 32, source_data, BOOTLOADER_SIZE);
    assert(saw_completion && !memcmp(root, "KEEP    CSV", 11));
    assert(root[96] == 0);
    uint32_t allocated = 0;
    for (uint32_t cluster = 2; cluster <= raw_fat_cluster_count(&fat) + 1u; ++cluster) {
        uint32_t value;
        assert(raw_fat_next_cluster(&fat, cluster, &value));
        allocated += value != 0;
    }
    uint32_t cluster_bytes = (uint32_t)fat.bytes_per_sector * fat.sectors_per_cluster;
    assert(allocated == (BOOTLOADER_SIZE + cluster_bytes - 1u) / cluster_bytes + 1u +
           (fat.type == FAT_TYPE_32));
}

// The bootloader image is far below 64 KiB, so export sizes that are multiples
// of 64 KiB are exercised through the data writer directly. The remaining size
// must not be truncated to 16 bits (it would read as zero and stall the loop).
static void test_export_data_64k_multiple(uint16_t sector_bytes, uint8_t spc, uint32_t size) {
    static uint8_t data[128u * 1024u];
    raw_fat_volume_t fat = setup(sector_bytes, FAT_TYPE_12, spc);
    uint32_t cluster_bytes = (uint32_t)sector_bytes * spc;
    uint16_t clusters = (uint16_t)((size + cluster_bytes - 1u) / cluster_bytes);

    assert(size <= sizeof(data) && !(size % 65536u) && clusters <= SCREENSHOT_CLUSTER_COUNT);
    for (uint32_t i = 0; i < size; ++i) data[i] = (uint8_t)(i * 13u + (i >> 9));
    assert(raw_fat_find_free_clusters(&fat, clusters));
    // A stalled loop would write forever: fail the write well past what is needed.
    fail_write = size / sector_bytes + 8u;
    assert(raw_fat_export_data(&fat, 0, data, size, progress) == BOOT_EXPORT_OK);
    assert(last_progress == 90 && writes <= size / sector_bytes + 1u);
    for (uint32_t offset = 0; offset < size; offset += cluster_bytes) {
        uint32_t bytes = size - offset < cluster_bytes ? size - offset : cluster_bytes;
        assert(!memcmp(disk + raw_fat_cluster_lba(&fat, raw_screenshot_clusters[offset / cluster_bytes]) *
                       sector_bytes, data + offset, bytes));
    }
}

static void test_failures(void) {
    raw_fat_volume_t fat = setup(512, FAT_TYPE_12, 1);
    readable = 0;
    assert(usb_msc_export_bootloader("v2026.10.1", 0) == BOOT_EXPORT_PROTECTED && !writes);
    readable = 1; valid_vectors = 0;
    assert(usb_msc_export_bootloader("v2026.10.1", 0) == BOOT_EXPORT_INVALID && !writes);
    valid_vectors = 1; update_busy = 1;
    assert(usb_msc_export_bootloader("v2026.10.1", 0) == BOOT_EXPORT_BUSY && !writes);
    update_busy = 0; msc_state = MSC_SEND_CSW;
    assert(usb_msc_export_bootloader("v2026.10.1", 0) == BOOT_EXPORT_BUSY && !writes);
    msc_state = MSC_IDLE; disk[510] = 0;
    assert(usb_msc_export_bootloader("v2026.10.1", 0) == BOOT_EXPORT_STORAGE_ERROR && !writes);
    fat = setup(512, FAT_TYPE_12, 1);
    fail_write = 2;
    assert(usb_msc_export_bootloader("v2026.10.1", 0) == BOOT_EXPORT_STORAGE_ERROR);
    uint8_t *root = disk + fat.root_lba * fat.bytes_per_sector;
    assert(root[32] == 0);
    fat = setup(512, FAT_TYPE_12, 1);
    corrupt_addr = raw_fat_cluster_lba(&fat, 2) * fat.bytes_per_sector;
    corrupt_pending = 1;
    assert(usb_msc_export_bootloader("v2026.10.1", 0) == BOOT_EXPORT_VERIFY_ERROR);
    assert(disk[fat.root_lba * fat.bytes_per_sector + 32] == 0);
    fat = setup(512, FAT_TYPE_12, 1);
    for (uint32_t cluster = 2; cluster <= raw_fat_cluster_count(&fat) + 1u; ++cluster)
        assert(raw_fat_write_entry_copy(&fat, 0, cluster, 0x0FFFu));
    assert(usb_msc_export_bootloader("v2026.10.1", 0) == BOOT_EXPORT_NO_SPACE);
    // Fail once during FAT publication; rollback must free all new clusters.
    fat = setup(512, FAT_TYPE_12, 1);
    fail_write = BOOTLOADER_SIZE / 512u + 3u;
    assert(usb_msc_export_bootloader("v2026.10.1", 0) == BOOT_EXPORT_STORAGE_ERROR);
    assert(disk[fat.root_lba * fat.bytes_per_sector + 32] == 0);
    for (uint32_t cluster = 2; cluster <= raw_fat_cluster_count(&fat) + 1u; ++cluster) {
        uint32_t value;
        assert(raw_fat_next_cluster(&fat, cluster, &value) && !value);
    }
}

static void test_screenshot(void) {
    raw_fat_volume_t fat = setup(512, FAT_TYPE_12, 1);
    assert(usb_msc_store_screenshot());
    uint8_t *entry = disk + fat.root_lba * fat.bytes_per_sector + 32;
    assert(!memcmp(entry, "IMG_01  BMP", 11));
    uint8_t *expected = malloc(SCREENSHOT_FILE_SIZE);
    assert(expected);
    for (uint32_t i = 0; i < SCREENSHOT_FILE_SIZE; ++i) expected[i] = (uint8_t)i;
    check_file(&fat, entry, expected, SCREENSHOT_FILE_SIZE);
    free(expected);

    // Numbering continues after the highest index, then fills gaps once IMG_99 exists.
    fat = setup(512, FAT_TYPE_12, 2);
    uint8_t *root = disk + fat.root_lba * fat.bytes_per_sector;
    static const char *const names[] = {"IMG_99  BMP", "IMG_01  BMP", "IMG_03  BMP"};
    for (unsigned i = 0; i < 3; ++i) {
        memcpy(root + 32u * (i + 1u), names[i], 11);
        root[32u * (i + 1u) + 11] = 0x20;
    }
    assert(usb_msc_store_screenshot());
    assert(!memcmp(root + 128, "IMG_02  BMP", 11));
    assert(usb_msc_store_screenshot());
    assert(!memcmp(root + 160, "IMG_04  BMP", 11));
    uint8_t used[13];
    memset(used, 0xFF, sizeof(used));
    assert(!raw_screenshot_next_index(used));
    used[50 / 8] &= (uint8_t)~(1u << (50 % 8));
    assert(raw_screenshot_next_index(used) == 50);
    memset(used, 0, sizeof(used));
    used[0] = 1;
    assert(raw_screenshot_next_index(used) == 1);
}

// A capture that cannot be written used to come back as a bare failure, so
// "the drive is full" -- the only one the user can act on -- looked exactly
// like a write error. Each cause now has to name itself.
static void test_screenshot_failure_reasons(void) {
    raw_fat_volume_t fat = setup(512, FAT_TYPE_12, 1);
    uint32_t free_kb = 0;
    uint32_t total_kb = 0;
    uint32_t cluster_bytes;

    reads = 0;
    assert(usb_msc_storage_free_kb(&free_kb, &total_kb));
    assert(reads < 8u);
    cluster_bytes = (uint32_t)fat.bytes_per_sector * fat.sectors_per_cluster;
    assert(total_kb == raw_fat_cluster_count(&fat) * cluster_bytes / 1024u);
    assert(total_kb > 0u);
    assert(free_kb == total_kb);   // nothing is allocated on a fresh volume

    // One capture takes its clusters out of the free count, and no more.
    assert(usb_msc_save_screenshot() == SCREENSHOT_SAVE_OK);
    assert(usb_msc_storage_free_kb(&free_kb, 0));
    assert(free_kb == (raw_fat_cluster_count(&fat) - SCREENSHOT_CLUSTER_COUNT) * cluster_bytes / 1024u);

    // Every cluster taken: full, and nothing written.
    fat = setup(512, FAT_TYPE_12, 1);
    for (uint32_t cluster = 2; cluster <= raw_fat_cluster_count(&fat) + 1u; ++cluster) {
        assert(raw_fat_write_entry_copy(&fat, 0, cluster, 0x0FFFu));
    }
    writes = 0;
    assert(usb_msc_save_screenshot() == SCREENSHOT_SAVE_FULL);
    assert(disk[fat.root_lba * fat.bytes_per_sector + 32] == 0);
    assert(usb_msc_storage_free_kb(&free_kb, 0) && free_kb == 0);

    // Every root slot taken, but space to spare: a different complaint.
    fat = setup(512, FAT_TYPE_12, 1);
    uint8_t *root = disk + fat.root_lba * fat.bytes_per_sector;
    uint32_t root_slots = (fat.root_dir_sectors * fat.bytes_per_sector) / 32u;
    for (uint32_t i = 0; i < root_slots; ++i) {
        memcpy(root + 32u * i, "OTHER      ", 11);
        root[32u * i + 11] = 0x20;
    }
    assert(usb_msc_save_screenshot() == SCREENSHOT_SAVE_NO_SLOT);

    (void)setup(512, FAT_TYPE_12, 1);
    put_le32(disk + 32, (uint32_t)(sizeof(disk) / 512u) + 1u);
    assert(!usb_msc_storage_free_kb(&free_kb, &total_kb));
}

static void test_storage_busy(void) {
    raw_fat_volume_t fat = setup(512, FAT_TYPE_12, 1);
    usb_ready = 1;
    // A screenshot between packets of a host WRITE must not reuse its pending sector.
    msc_state = MSC_DISCARD_OUT_DATA;
    raw_write_lba = 7;
    raw_write_loaded = raw_write_dirty = 1;
    memset(raw_write_sector, 0x5A, sizeof(raw_write_sector));
    assert(usb_msc_save_screenshot() == SCREENSHOT_SAVE_BUSY && !writes);
    assert(raw_write_loaded && raw_write_dirty && raw_write_lba == 7);
    for (uint16_t i = 0; i < sizeof(raw_write_sector); ++i) assert(raw_write_sector[i] == 0x5A);
    assert(disk[fat.root_lba * fat.bytes_per_sector + 32] == 0);
    assert(REG32(0xE000E180u) == 1u << 20 && REG32(NVIC_ISER0) == 1u << 20);
    raw_update_scan_pending = 1;
    test_ms = MSC_UPDATE_IDLE_APPLY_MS;
    usb_msc_poll();
    assert(raw_update_scan_pending);
    msc_state = MSC_IDLE;
    raw_write_loaded = raw_write_dirty = 0;
    usb_msc_poll();
    assert(!raw_update_scan_pending && !msc_update_candidate);
    REG32(0xE000E180u) = REG32(NVIC_ISER0) = 0;
    assert(usb_msc_store_screenshot() && writes);
    assert(REG32(0xE000E180u) == 1u << 20 && REG32(NVIC_ISER0) == 1u << 20);
    assert(!memcmp(disk + fat.root_lba * fat.bytes_per_sector + 32, "IMG_01  BMP", 11));
    usb_ready = 0;
}

static void test_cdc_command_dispatch(void) {
    static const uint8_t command[] = "GEN:FREQ:2000\r\n";
    (void)setup(512, FAT_TYPE_12, 1);
    usb_ready = usb_configured = 1;
    remote_freq = remote_freq_calls = 0;
    cdc_rx_pending = 0;
    REG32(NVIC_ISER0) = USB_IRQ_MASK;
    pma_write(USB_EP3_RX, command, sizeof(command) - 1u);
    USB_PMA16(3u * 8u + 6u) = sizeof(command) - 1u;
    cdc_receive_command();
    assert(cdc_rx_pending && !remote_freq_calls);
    usb_msc_poll();
    assert(!cdc_rx_pending && remote_freq_calls == 1 && remote_freq == 2000u);
    usb_msc_poll();
    assert(remote_freq_calls == 1);
    assert(handle_cdc_gen_command("GEN:FREQ:4294967295"));
    assert(remote_freq == UINT32_MAX && remote_freq_calls == 2);
    assert(handle_cdc_gen_command("GEN:FREQ:4294967296"));
    assert(handle_cdc_gen_command("GEN:FREQ:10junk"));
    assert(remote_freq_calls == 2);

    cdc_tx_tail = 0;
    cdc_tx_head = CDC_TX_BUF_SIZE - 5u;
    cdc_tx_busy = 1;
    usb_cdc_send_bytes(command, sizeof(command) - 1u);
    assert(cdc_tx_head == CDC_TX_BUF_SIZE - 5u && cdc_tx_tail == 0);
    usb_configured = 0;
    usb_cdc_send_bytes(command, 1);
    assert(cdc_tx_head == CDC_TX_BUF_SIZE - 5u);
    // SHOT and KEY: are the two commands that act on the interface rather
    // than on the generator, so they are the ones that must reach the UI.
    screenshot_requests = 0;
    injected_keys = 0;
    handle_cdc_rx_command("SHOT");
    assert(screenshot_requests == 1u);
    handle_cdc_rx_command("SHOTGUN");
    assert(screenshot_requests == 1u);
    handle_cdc_rx_command("KEY:MENU");
    handle_cdc_rx_command("KEY:AUTO_LONG");
    assert(injected_keys != 0u);
    // An unknown key name must do nothing at all rather than guess.
    uint32_t before = injected_keys;
    handle_cdc_rx_command("KEY:NOSUCHKEY");
    handle_cdc_rx_command("KEY:OK\runexpected");
    assert(injected_keys == before);

    puts("USB CDC deferred dispatch, numeric bounds and whole-line overflow checks passed");
}

static void test_cdc_stream_ready(void) {
    static const uint8_t probe[] = "$SCOPE,1mS,1V,1V,0,0,0,0,0,1,1\r\n";
    usb_configured = 1;
    usb_suspended = 0;
    cdc_reset_tx();
    assert(usb_cdc_stream_state() == USB_CDC_STREAM_PROBE);
    usb_cdc_send_bytes(probe, sizeof(probe) - 1u);
    assert(cdc_tx_head == cdc_tx_tail && usb_cdc_stream_state() == USB_CDC_STREAM_BLOCKED);
    cdc_tx_complete();
    assert(usb_cdc_stream_state() == USB_CDC_STREAM_READY);
    usb_suspended = 1;
    assert(usb_cdc_stream_state() == USB_CDC_STREAM_BLOCKED);
    usb_suspended = 0;
    cdc_reset_tx();
    assert(usb_cdc_stream_state() == USB_CDC_STREAM_PROBE);
    usb_configured = 0;
}

static void msc_test_setup(void) {
    (void)setup(512, FAT_TYPE_12, 1);
    usb_ready = usb_configured = 1;
    usb_suspended = 0;
    usb_last_frame = 0;
    usb_last_frame_ticks = 0;
    msc_unit_attention = 0;
    msc_disk_sectors = sizeof(disk) / MSC_SECTOR_SIZE;
    msc_abort_transfer();
    REG32(NVIC_ISER0) = USB_IRQ_MASK;
}

static void test_cdc_mode_and_duty(void) {
    remote_main_mode_calls = remote_dmm_mode_calls = 0;
    handle_cdc_rx_command("MODE:SCOPE\r\n");
    assert(remote_main_mode == 1u && remote_main_mode_calls == 1u);
    handle_cdc_rx_command("MODE:DCMV");
    handle_cdc_rx_command("MODE:DCMAxyz");
    handle_cdc_rx_command("MODE:TEMPFjunk");
    handle_cdc_rx_command("MODE:DMMx");
    handle_cdc_rx_command("MODE:MAx");
    handle_cdc_rx_command("MODE:");
    assert(remote_main_mode == 1u && remote_main_mode_calls == 1u && !remote_dmm_mode_calls);

    handle_cdc_rx_command("MODE:DCMA");
    assert(remote_main_mode == 0u && remote_dmm_mode == DMM_MODE_DC_LO_CURR);
    handle_cdc_rx_command("MODE:MA");
    assert(remote_dmm_mode == DMM_MODE_DC_LO_CURR);
    handle_cdc_rx_command("MODE:ACMA");
    assert(remote_dmm_mode == DMM_MODE_AC_LO_CURR);
    handle_cdc_rx_command("MODE:CONT");
    assert(remote_dmm_mode == DMM_MODE_CONT);
    handle_cdc_rx_command("MODE:TEMPF");
    assert(remote_dmm_mode == DMM_MODE_TEMP_F);
    handle_cdc_rx_command("MODE:TEMP");
    assert(remote_dmm_mode == DMM_MODE_TEMP);
    handle_cdc_rx_command("MODE:LIVE");
    assert(remote_dmm_mode == DMM_MODE_LIVE && remote_dmm_mode_calls == 7u);
    handle_cdc_rx_command("MODE:DCA");
    assert(remote_dmm_mode == DMM_MODE_DC_HI_CURR);
    handle_cdc_rx_command("MODE:ACA");
    assert(remote_dmm_mode == DMM_MODE_AC_HI_CURR);

    msc_test_setup();
    remote_freq = 2000;
    cdc_tx_head = cdc_tx_tail = 0;
    cdc_tx_busy = 1;
    handle_cdc_rx_command("GEN:DUTY:150");
    static const char expected[] = "$GEN,0,2000,0,33\r\n$DUTY,100\r\n";
    assert(remote_duty == 100u && cdc_tx_head == sizeof(expected) - 1u);
    assert(!memcmp(cdc_tx_buf, expected, sizeof(expected) - 1u));
    handle_cdc_rx_command("GEN:DUTY:10junk");
    assert(remote_duty == 100u && cdc_tx_head == sizeof(expected) - 1u);
    cdc_tx_head = cdc_tx_tail = 0;
    handle_cdc_rx_command("GEN:DUTY:?\r\n");
    static const char duty_reply[] = "$DUTY,100\r\n";
    assert(cdc_tx_head == sizeof(duty_reply) - 1u);
    assert(!memcmp(cdc_tx_buf, duty_reply, sizeof(duty_reply) - 1u));
    cdc_tx_head = cdc_tx_tail = cdc_tx_busy = 0;
}

static void msc_test_packet(const uint8_t *data, uint16_t len) {
    unsigned before_reads = reads;
    unsigned before_writes = writes;
    unsigned before_starts = async_starts;
    assert(!msc_out_pending);
    pma_write(USB_EP1_RX, data, len);
    USB_PMA16(1u * 8u + 6u) = len;
    ep1_out();
    assert(msc_out_pending);
    assert(reads == before_reads && writes == before_writes && async_starts == before_starts);
}

static void msc_test_cbw(uint8_t op, uint32_t lba, uint16_t blocks, uint32_t tag) {
    uint8_t cbw[31] = {0};
    put_le32(cbw, 0x43425355u);
    put_le32(cbw + 4, tag);
    put_le32(cbw + 8, op == 0x12 ? 36u : op == 0x03 ? 18u : (uint32_t)blocks * MSC_SECTOR_SIZE);
    cbw[12] = op == 0x2A ? 0 : 0x80;
    cbw[14] = 10;
    cbw[15] = op;
    put_be32(cbw + 17, lba);
    cbw[22] = (uint8_t)(blocks >> 8);
    cbw[23] = (uint8_t)blocks;
    msc_test_packet(cbw, sizeof(cbw));
}

static void msc_test_write_data(uint8_t value) {
    uint8_t packet[64];
    memset(packet, value, sizeof(packet));
    for (unsigned i = 0; i < MSC_SECTOR_SIZE / sizeof(packet); ++i) {
        msc_test_packet(packet, sizeof(packet));
        usb_msc_poll();
        assert(!msc_out_pending);
    }
}

static void test_deferred_msc_write(void) {
    msc_test_setup();
    msc_test_cbw(0x2A, 20, 1, 0x12345678u);
    assert(msc_state == MSC_IDLE);
    usb_msc_poll();
    assert(msc_state == MSC_DISCARD_OUT_DATA);
    msc_test_write_data(0x5A);
    assert(raw_flush_pending && async_starts == 1 && !writes);
    assert(USB_PMA16(1u * 8u + 2u) == 0); // No successful CSW while flash is busy.
    assert(usb_msc_save_screenshot() == SCREENSHOT_SAVE_BUSY);
    for (unsigned i = 0; i < 3; ++i) {
        usb_msc_poll(); // Each returns after one mock flash step.
        assert(raw_flush_pending && !writes && !disk[20u * MSC_SECTOR_SIZE]);
    }
    usb_msc_poll();
    assert(!raw_flush_pending && writes == 1 && msc_state == MSC_IDLE);
    uint8_t csw[13];
    pma_read(USB_EP1_TX, csw, sizeof(csw));
    assert(le32(csw) == 0x53425355u && le32(csw + 4) == 0x12345678u && csw[12] == MSC_CSW_OK);
    for (unsigned i = 0; i < MSC_SECTOR_SIZE; ++i) assert(disk[20u * MSC_SECTOR_SIZE + i] == 0x5A);

    unsigned previous_writes = writes;
    unsigned previous_starts = async_starts;
    raw_update_scan_pending = 0;
    msc_test_cbw(0x2A, 20, 1, 2);
    usb_msc_poll();
    msc_test_write_data(0x5A);
    assert(!raw_flush_pending && writes == previous_writes && async_starts == previous_starts);
    assert(!raw_update_scan_pending); // Identical host metadata needs neither erase nor rescan.
}

static void test_msc_write_failure(void) {
    msc_test_setup();
    fail_write = 1;
    msc_test_cbw(0x2A, 20, 1, 3);
    usb_msc_poll();
    msc_test_write_data(0x3C);
    while (raw_flush_pending) usb_msc_poll();
    assert(msc_discard_status == MSC_CSW_FAIL && msc_sense_key == 3 && msc_sense_asc == 0x0C);
    assert(!raw_update_scan_pending && disk[20u * MSC_SECTOR_SIZE] == 0);
}

static void test_msc_reset_during_write(void) {
    msc_test_setup();
    msc_test_cbw(0x2A, 20, 1, 4);
    usb_msc_poll();
    msc_test_write_data(0x77);
    assert(raw_flush_pending);
    msc_abort_transfer();
    msc_test_cbw(0x12, 0, 0, 5);
    for (unsigned i = 0; i < 3; ++i) {
        usb_msc_poll();
        assert(msc_out_pending && raw_flush_pending && msc_tag == 4);
        assert(raw_write_sector[0] == 0x77 && !writes);
    }
    usb_msc_poll();
    assert(!raw_flush_pending && !msc_out_pending && msc_tag == 5);
    assert(writes == 1 && disk[20u * MSC_SECTOR_SIZE] == 0x77);
    assert(USB_PMA16(1u * 8u + 2u) == 36); // New INQUIRY data, not the aborted write's CSW.
}

static void test_msc_short_packets(void) {
    msc_test_setup();
    msc_test_cbw(0x2A, 20, 2, 6);
    usb_msc_poll();
    uint8_t packet[63];
    memset(packet, 0x55, sizeof(packet));
    uint32_t remaining = 2u * MSC_SECTOR_SIZE;
    while (remaining) {
        uint16_t n = remaining < sizeof(packet) ? (uint16_t)remaining : sizeof(packet);
        msc_test_packet(packet, n);
        usb_msc_poll();
        while (raw_flush_pending || msc_out_pending) usb_msc_poll();
        remaining -= n;
    }
    assert(writes == 2 && msc_state == MSC_IDLE);
    for (unsigned i = 0; i < 2u * MSC_SECTOR_SIZE; ++i) assert(disk[20u * MSC_SECTOR_SIZE + i] == 0x55);
}

static void test_msc_rx_handoff(void) {
    msc_test_setup();
    msc_test_cbw(0x2A, 20, 1, 6);
    usb_msc_poll();
    // The peripheral has ACKed this OUT, set CTR_RX and switched to NAK.
    // Main can poll before the USB ISR gets to copy the packet from PMA.
    uint16_t unread = USB_EP_CTR_RX | (USB_STAT_NAK << 12) | 1u;
    USB_EPR(1) = unread;
    msc_storage_poll();
    assert(USB_EPR(1) == unread);
    assert(!msc_out_pending && !msc_write_pos);

    // EPR completion bits are cleared by writing zero. A STAT update must
    // preserve even a completion that arrives *after* the register read.
    uint16_t keep = USB_EP_CTR_RX | USB_EP_CTR_TX;
    USB_EPR(1) = 1u;
    ep_set_rx_stat(1, USB_STAT_VALID);
    assert((USB_EPR(1) & keep) == keep);
    USB_EPR(1) = 1u;
    ep_set_tx_stat(1, USB_STAT_VALID);
    assert((USB_EPR(1) & keep) == keep);
}

static uint16_t ep_after_write(uint16_t before, uint16_t write) {
    const uint16_t toggled = USB_EP_STAT_TX | USB_EP_STAT_RX | USB_EP_DTOG_RX | USB_EP_DTOG_TX;
    return (uint16_t)((write & (USB_EP_TYPE | USB_EP_KIND | USB_EP_ADDR)) |
        ((before ^ write) & toggled) | (before & write & (USB_EP_CTR_RX | USB_EP_CTR_TX)));
}

static void test_bulk_reset_recovery(void) {
    uint8_t reset[] = {0x21, 0xFF, 0, 0, 0, 0, 0, 0};
    uint8_t clear[] = {0x02, 1, 0, 0, 0x81, 0, 0, 0};
    uint16_t toggles = USB_EP_DTOG_RX | USB_EP_DTOG_TX;
    uint16_t completions = USB_EP_CTR_RX | USB_EP_CTR_TX;
    uint16_t old = 1u | toggles | completions | (USB_STAT_STALL << 4) | (USB_STAT_NAK << 12);
    msc_test_setup();
    msc_state = MSC_DISCARD_OUT_DATA;
    msc_out_pending = 1;
    USB_EPR(1) = old;
    usb_handle_setup(reset);
    assert(!msc_out_pending && msc_state == MSC_IDLE);
    uint16_t next = ep_after_write(old, USB_EPR(1));
    assert(next == (1u | toggles | (USB_STAT_STALL << 4) | (USB_STAT_VALID << 12)));
    USB_EPR(1) = next;
    usb_handle_setup(clear);
    next = ep_after_write(next, USB_EPR(1));
    assert(next == (1u | USB_EP_DTOG_RX | (USB_STAT_NAK << 4) | (USB_STAT_VALID << 12)));
    clear[4] = 1;
    USB_EPR(1) = next;
    usb_handle_setup(clear);
    next = ep_after_write(next, USB_EPR(1));
    assert(next == (1u | (USB_STAT_NAK << 4) | (USB_STAT_VALID << 12)));
}

static void test_msc_read_error(void) {
    msc_test_setup();
    fail_read = reads + 1u;
    msc_test_cbw(0x28, 20, 1, 7);
    usb_msc_poll();
    assert(msc_state == MSC_SEND_CSW && msc_sense_key == 3 && msc_sense_asc == 0x11);
    assert(USB_PMA16(1u * 8u + 2u) == 0); // ZLP terminates the failed data phase.
    ep1_in();
    uint8_t csw[13];
    pma_read(USB_EP1_TX, csw, sizeof(csw));
    assert(csw[12] == MSC_CSW_FAIL && le32(csw + 8) == MSC_SECTOR_SIZE);
}

static void msc_expect_status(uint32_t tag, uint8_t status, uint32_t residue) {
    uint8_t csw[13];
    assert(USB_PMA16(1u * 8u + 2u) == sizeof(csw));
    pma_read(USB_EP1_TX, csw, sizeof(csw));
    assert(le32(csw) == 0x53425355u && le32(csw + 4) == tag);
    assert(csw[12] == status && le32(csw + 8) == residue);
}

static void msc_expect_sense(uint8_t key, uint8_t asc) {
    uint8_t sense[18];
    msc_test_cbw(0x03, 0, 0, 8);
    usb_msc_poll();
    assert(USB_PMA16(1u * 8u + 2u) == sizeof(sense));
    pma_read(USB_EP1_TX, sense, sizeof(sense));
    assert(sense[2] == key && sense[12] == asc);
    ep1_in();
    msc_expect_status(8, MSC_CSW_OK, 0);
}

static void test_screenshot_media_refresh(void) {
    msc_test_setup();
    raw_update_scan_pending = 1;
    assert(usb_msc_save_screenshot() == SCREENSHOT_SAVE_BUSY && !msc_unit_attention);
    raw_update_scan_pending = 0;
    assert(usb_msc_save_screenshot() == SCREENSHOT_SAVE_OK);
    assert(msc_unit_attention == MSC_MEDIA_REFRESH);
    unsigned before_writes = writes;

    // A rejected WRITE still has an OUT phase; none of it may reach W25Q.
    msc_test_cbw(0x2A, 20, 1, 21);
    usb_msc_poll();
    assert(msc_state == MSC_DISCARD_OUT_DATA && msc_discard_remaining == MSC_SECTOR_SIZE);
    msc_test_write_data(0x5a);
    msc_expect_status(21, MSC_CSW_FAIL, MSC_SECTOR_SIZE);
    assert(writes == before_writes && !async_starts);
    msc_expect_sense(0x02, 0x3a);

    // Do not deliver the CSW as READ data; send it after CLEAR_FEATURE.
    msc_test_cbw(0x28, 20, 1, 22);
    usb_msc_poll();
    assert(msc_state == MSC_WAIT_IN_CLEAR);
    ep1_in(); // A queued completion must not bypass HALT.
    assert(msc_state == MSC_WAIT_IN_CLEAR);
    uint8_t clear[] = {0x02, 1, 0, 0, 0x81, 0, 0, 0};
    USB_EPR(1) = 1u | (USB_STAT_STALL << 4);
    usb_handle_setup(clear);
    msc_expect_status(22, MSC_CSW_FAIL, MSC_SECTOR_SIZE);
    msc_expect_sense(0x02, 0x3a);

    msc_test_cbw(0x00, 0, 0, 23);
    usb_msc_poll();
    msc_expect_status(23, MSC_CSW_FAIL, 0);
    msc_expect_sense(0x06, 0x28);
    msc_test_cbw(0x00, 0, 0, 24);
    usb_msc_poll();
    msc_expect_status(24, MSC_CSW_OK, 0);
    assert(!msc_unit_attention && usb_cdc_is_configured());
}

static void test_usb_link_activity(void) {
    msc_test_setup();
    assert(usb_cdc_is_configured());
    USB_FNR = 1;
    clock_ticks = 100;
    usb_link_poll();
    clock_ticks += USB_LINK_QUIET_CYCLES;
    usb_link_poll();
    assert(usb_configured && !usb_cdc_is_configured());
    USB_FNR = 2;
    usb_link_poll();
    assert(usb_cdc_is_configured()); // Resume without losing SET_CONFIGURATION.
    usb_suspended = 1;
    assert(!usb_cdc_is_configured());
    USB_FNR = 3;
    usb_link_poll();
    assert(usb_cdc_is_configured());
    usb_last_frame_ticks = UINT32_MAX - 100u;
    clock_ticks = USB_LINK_QUIET_CYCLES;
    usb_link_poll();
    assert(!usb_cdc_is_configured()); // Cycle-counter wrap is harmless.
}

static void test_failed_update_status_survives_cleanup(void) {
    for (unsigned inject = 0; inject < 2u; ++inject) {
        raw_fat_volume_t fat = setup(512, FAT_TYPE_12, 1);
        uint32_t entry_addr = fat.root_lba * fat.bytes_per_sector + 32u;
        assert(raw_fat_write_entry_copy(&fat, 0, 2, 0x0FFFu));
        assert(raw_fat_export_entry(entry_addr, "F2C23T  BIN", 2, 8192u));
        injected_update_error = inject ? FW_UPDATE_ERR_FLASH : FW_UPDATE_ERR_NONE;
        // A read-back error, or an incomplete FAT chain if no error was injected.
        raw_fat_scan_and_stage_update();
        assert(disk[entry_addr] == 0xE5u && !msc_update_candidate && !raw_update_streaming);
        usb_ready = usb_configured = 1;
        cdc_tx_busy = 1;
        cdc_tx_head = cdc_tx_tail = 0;
        handle_cdc_rx_command("UPD?");
        const char *response = inject ? "$UPD,3,3,0,8192\r\n" : "$UPD,3,4,0,8192\r\n";
        assert(cdc_tx_head == strlen(response));
        assert(!memcmp(cdc_tx_buf, response, cdc_tx_head));

        // A remembered failure is not an active operation on the flash.
        usb_ready = usb_configured = 0;
        assert(usb_msc_export_bootloader("v2026.10.1", 0) == BOOT_EXPORT_OK);
    }
}

static uint32_t test_fat_entry(const raw_fat_volume_t *fat, uint8_t copy, uint32_t cluster) {
    uint32_t addr = (fat->fat_lba + (uint32_t)copy * fat->sectors_per_fat) * fat->bytes_per_sector +
        raw_fat_entry_offset(fat, cluster);
    return raw_fat_decode_entry(fat->type, cluster, disk + addr);
}

static void test_link_chain(const raw_fat_volume_t *fat, uint32_t first, uint32_t count) {
    uint32_t eoc = fat->type == FAT_TYPE_16 ? 0xFFFFu : 0x0FFFu;
    for (uint8_t copy = 0; copy < fat->fat_count; ++copy) {
        for (uint32_t i = 0; i < count; ++i)
            assert(raw_fat_write_entry_copy(fat, copy, first + i, i + 1u < count ? first + i + 1u : eoc));
    }
}

// Writes the LFN entries for long_name into consecutive slots, highest ordinal first.
static void test_put_lfn(uint8_t *slot, const char *long_name, const uint8_t *short_name) {
    static const uint8_t offsets[13] = {1, 3, 5, 7, 9, 14, 16, 18, 20, 22, 24, 28, 30};
    unsigned len = (unsigned)strlen(long_name);
    unsigned count = (len + 12u) / 13u;
    uint8_t sum = 0;
    for (unsigned i = 0; i < 11u; ++i) sum = (uint8_t)(((sum & 1u) << 7) + (sum >> 1) + short_name[i]);
    for (unsigned n = count; n >= 1u; --n, slot += 32) {
        memset(slot, 0, 32);
        slot[0] = (uint8_t)(n | (n == count ? 0x40u : 0u));
        slot[11] = 0x0F;
        slot[13] = sum;
        for (unsigned k = 0; k < 13u; ++k) {
            unsigned pos = (n - 1u) * 13u + k;
            put_le16(slot + offsets[k], pos < len ? (uint8_t)long_name[pos] : (pos == len ? 0 : 0xFFFFu));
        }
    }
}

// Deleting the update file after an update used to blank only its short entry:
// the cluster chain stayed allocated and the LFN entries stayed behind, so each
// update took the image's size off the drive for good.
static void test_update_delete_frees_space(uint16_t sector_bytes, uint8_t type,
                                           uint32_t clusters, uint32_t lfn_slot) {
    static const char long_name[] = "F2C23T-v2026.12.1-HW4.0-08007000.bin"; // three LFN entries
    raw_fat_volume_t fat = setup(sector_bytes, type, 1);
    uint8_t *root = disk + fat.root_lba * sector_bytes;
    uint8_t *entry = root + (lfn_slot + 3u) * 32u;
    uint32_t free_before = 0;
    uint32_t free_after = 0;

    test_link_chain(&fat, 2, 2); // KEEP.CSV owns clusters 2 and 3 and must survive.
    put_le16(root + 26, 2);
    assert(usb_msc_storage_free_kb(&free_before, 0));
    for (uint32_t slot = 1; slot + 1u < lfn_slot; ++slot) root[slot * 32u] = 0xE5u;
    memcpy(root + (lfn_slot - 1u) * 32u, "OTHER   TXT", 11);
    root[(lfn_slot - 1u) * 32u + 11] = 0x20;
    memcpy(entry, "F2C23T~1BIN", 11);
    entry[11] = 0x20;
    test_put_lfn(root + lfn_slot * 32u, long_name, entry);
    put_le16(entry + 26, 4);
    put_le32(entry + 28, clusters * sector_bytes);
    test_link_chain(&fat, 4, clusters);

    injected_update_error = FW_UPDATE_ERR_FLASH;
    raw_fat_scan_and_stage_update();
    assert(!msc_update_candidate);

    for (uint8_t copy = 0; copy < fat.fat_count; ++copy) {
        for (uint32_t cluster = 4; cluster < 4u + clusters; ++cluster) assert(!test_fat_entry(&fat, copy, cluster));
        assert(test_fat_entry(&fat, copy, 2) == 3 && raw_fat_cluster_is_eoc(&fat, test_fat_entry(&fat, copy, 3)));
    }
    for (uint32_t slot = lfn_slot; slot <= lfn_slot + 3u; ++slot) assert(root[slot * 32u] == 0xE5u);
    assert(!memcmp(root + (lfn_slot - 1u) * 32u, "OTHER   TXT", 11) && !memcmp(root, "KEEP    CSV", 11));
    assert(usb_msc_storage_free_kb(&free_after, 0) && free_after == free_before);
}

static void test_update_slot_reused(void) {
    raw_fat_volume_t fat = setup(4096, FAT_TYPE_12, 1);
    uint8_t *entry = disk + fat.root_lba * 4096u + 32u;
    memcpy(entry, "F2C23T~1BIN", 11);
    entry[11] = 0x20;
    put_le16(entry + 26, 4);
    put_le32(entry + 28, 8192);
    test_link_chain(&fat, 4, 2);
    raw_fat_file_t orig;
    assert(raw_fat_find_update_file(&fat, &orig));
    memcpy(entry, "BOOT_OLDBIN", 11);
    raw_fat_delete_update_file(&orig);
    assert(!memcmp(entry, "BOOT_OLDBIN", 11));
    memcpy(entry, orig.short_name, 11);
    put_le16(entry + 26, 6);
    raw_fat_delete_update_file(&orig);
    assert(entry[0] == 'F');
    put_le16(entry + 26, 4);
    put_le32(entry + 28, 12000);
    raw_fat_delete_update_file(&orig);
    assert(entry[0] == 'F' && test_fat_entry(&fat, 0, 4) == 5);
    put_le32(entry + 28, 8192);
    test_link_chain(&fat, 4, 3); // malformed: cluster 6 is outside the recorded size.
    raw_fat_delete_update_file(&orig);
    assert(entry[0] == 0xE5 && test_fat_entry(&fat, 0, 5) == 6);
}

static void test_logo(uint16_t bps, uint8_t type) {
    raw_fat_volume_t fat = setup(bps, type, 1);
    uint8_t *root = disk + fat.root_lba * bps;
    memset(logo, 0, sizeof(logo));
    memcpy(logo, "BM", 2);
    put_le32(logo + 2, sizeof(logo)); put_le32(logo + 10, 72);
    put_le32(logo + 14, 40); put_le32(logo + 18, 320); put_le32(logo + 22, (uint32_t)-240);
    put_le16(logo + 26, 1); put_le16(logo + 28, 16); put_le32(logo + 30, 3);
    put_le32(logo + 54, 0xf800); put_le32(logo + 58, 0x07e0); put_le32(logo + 62, 0x001f);
    for (unsigned i = 72; i < sizeof(logo); ++i) logo[i] = (uint8_t)(i + (i >> 8));
    put_le32(logo + 10, UINT32_MAX);
    assert(!raw_fat_backup_stock_logo(&fat) && !writes);
    put_le32(logo + 10, 72);
    fail_write = 1;
    assert(!raw_fat_backup_stock_logo(&fat) && !root[32] && !logo_update_write_protect);
    fail_write = 0;
    for (uint8_t copy = 0; copy < fat.fat_count; ++copy)
        assert(raw_fat_write_entry_copy(&fat, copy, 5, 0x0fffffffu)); // fragment the free space
    assert(raw_fat_backup_stock_logo(&fat) && logo_update_write_protect);
    assert(!memcmp(root + 32, stock_logo_sfn, 11) && !root[64]);
    check_file(&fat, root + 32, logo, sizeof(logo));
    logo_update_write_protect = 0;
    unsigned before = writes;
    uint32_t first = raw_fat_entry_cluster(&fat, root + 32);
    corrupt_addr = raw_fat_cluster_lba(&fat, first) * bps; corrupt_pending = 1;
    logo_source_reads = 0;
    assert(raw_fat_backup_stock_logo(&fat) && corrupt_pending && writes == before && !logo_source_reads);
    corrupt_pending = 0;
    fail_read = reads + 1;
    assert(!raw_fat_backup_stock_logo(&fat) && writes == before);
}

static void test_logo_retry(void) {
    raw_fat_volume_t fat = setup(4096, FAT_TYPE_12, 1);
    uint8_t *root = disk + fat.root_lba * 4096u;
    assert(stock_logo_bmp_size(logo) == sizeof(logo));
    corrupt_addr = raw_fat_cluster_lba(&fat, 2) * 4096u;
    corrupt_pending = 1;
    assert(!raw_fat_backup_stock_logo(&fat) && !logo_update_write_protect && !root[32]);
    assert(raw_fat_backup_stock_logo(&fat));
    unsigned before = writes;

    // A retry may happen now that staging overwrote the internal logo.
    logo_update_write_protect = 0;
    logo_source_reads = 0;
    logo[0] ^= 1u;
    assert(raw_fat_backup_stock_logo(&fat) && writes == before && !logo_source_reads);
    logo_update_write_protect = 0;
    memcpy(root + 64, root + 32, 32);
    memcpy(root + 64, "LOGO2C~1BMP", 11);
    test_put_lfn(root + 32, "logo2c23.bmp", root + 64);
    root[96] = 0;
    assert(raw_fat_backup_stock_logo(&fat) && writes == before && !logo_source_reads);
    root[32] = 0; // No backup: the now invalid internal source must stop staging.
    assert(!raw_fat_backup_stock_logo(&fat) && writes == before);
    assert(logo_source_reads == 1);
    logo[0] ^= 1u;
}

static void test_update_quiet_clock(void) {
    (void)setup(4096, FAT_TYPE_12, 1);
    usb_ready = usb_configured = 1;
    msc_discard_status = MSC_CSW_OK;
    msc_write_changed = 1;
    test_ms = UINT32_MAX - 400u;
    msc_finish_write();
    msc_state = MSC_IDLE;
    for (unsigned poll = 0; poll < 1100; ++poll) usb_msc_poll();
    test_ms += 999;
    usb_msc_poll();
    assert(raw_update_scan_pending);
    ++test_ms;
    usb_msc_poll();
    assert(!raw_update_scan_pending);
}

static void test_logo_no_space(void) {
    raw_fat_volume_t fat = setup(512, FAT_TYPE_12, 1);
    uint32_t addr = fat.root_lba * 512u + 32u;
    // Keep the BIN and consume all other clusters. setup() leaves the source logo intact.
    assert(stock_logo_bmp_size(logo) == sizeof(logo));
    memset(disk + fat.fat_lba * 512u, 0xff, fat.sectors_per_fat * fat.fat_count * 512u);
    assert(raw_fat_export_entry(addr, "F2C23T  BIN", 2, 262145));
    test_link_chain(&fat, 2, 513);
    unsigned before = writes;
    assert(!raw_fat_backup_stock_logo(&fat) && writes == before && !logo_update_write_protect);
    if (HW_TARGET_HW40) {
        raw_fat_scan_and_stage_update();
        assert(test_update_status.error == FW_UPDATE_ERR_LOGO_BACKUP && !staged_chunks);
        assert(!msc_update_candidate && !memcmp(disk + addr, "F2C23T  BIN", 11) && writes == before);
    }
}

int main(void) {
    test_logo(4096, FAT_TYPE_12);
    test_logo(512, FAT_TYPE_12);
    test_logo(512, FAT_TYPE_16);
    test_logo(512, FAT_TYPE_32);
    test_logo_no_space();
    test_logo_retry();
    test_update_quiet_clock();
    test_update_slot_reused();
    // 4096-byte sectors as on the device; the LFN entries straddle a flash sector.
    test_update_delete_frees_space(4096, FAT_TYPE_12, 60, 126);
    // Longer than the shared cluster list, so the chain is freed in batches.
    test_update_delete_frees_space(512, FAT_TYPE_12, 400, 14);
    test_update_delete_frees_space(512, FAT_TYPE_16, 450, 5);
    test_export(512, FAT_TYPE_12, 1);
    test_export(4096, FAT_TYPE_12, 2);
    test_export(512, FAT_TYPE_16, 1);
    test_export(512, FAT_TYPE_32, 1);
    test_export_data_64k_multiple(512, 1, 65536u);
    test_export_data_64k_multiple(512, 1, 131072u);
    test_export_data_64k_multiple(4096, 1, 65536u);
    test_export_data_64k_multiple(4096, 1, 131072u);
    test_failures();
    test_screenshot();
    test_screenshot_failure_reasons();
    test_storage_busy();
    test_cdc_command_dispatch();
    test_cdc_stream_ready();
    test_cdc_mode_and_duty();
    test_deferred_msc_write();
    test_msc_write_failure();
    test_msc_reset_during_write();
    test_msc_short_packets();
    test_msc_rx_handoff();
    test_bulk_reset_recovery();
    test_msc_read_error();
    test_screenshot_media_refresh();
    test_usb_link_activity();
    test_failed_update_status_survives_cleanup();
    puts("USB MSC: cooperative durable writes, reset ownership, short packets, read errors and link expiry passed");
    puts("bootloader FAT export checks passed (" HW_TARGET_NAME ")");
}
