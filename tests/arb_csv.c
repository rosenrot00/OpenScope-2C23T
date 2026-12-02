#include "../src/arb_csv.c"

#include <assert.h>
#include <stdio.h>
#include <string.h>

// Host model of the USB drive: a FAT volume in a RAM copy of the W25Q flash.
#define DISK_BYTES (8u * 1024u * 1024u)
// A sane load needs a few dozen reads; far more means a chain never ends.
#define READ_BUDGET 100000u
#define RESERVED_SECTORS 1u
#define FAT_COPIES 2u
#define ROOT_ENTRIES 512u
#define DIR_ENTRY_BYTES 32u
#define ATTR_ARCHIVE 0x20u
#define CSV_VALUES 2048u
#define CSV_LINE_BYTES 4u
#define CSV_BYTES (CSV_VALUES * CSV_LINE_BYTES)

struct volume {
    uint16_t bytes_per_sector;  // one sector per cluster in every test volume
    uint8_t fat_bits;
    uint32_t total_sectors;
    uint32_t sectors_per_fat;
};

// What a host formats on the device: 4 MiB, 4096-byte sectors, 1017 clusters.
static const struct volume fat12_volume = {4096u, 12u, 1024u, 1u};
// Same size with 512-byte sectors: 8095 clusters, enough for FAT16.
static const struct volume fat16_volume = {512u, 16u, 8192u, 32u};

static uint8_t disk[DISK_BYTES];
static unsigned reads;
static uint8_t budget_exceeded;
static unsigned next_dir_slot;

uint8_t w25q_read(uint32_t addr, uint8_t *dst, uint16_t len) {
    if (++reads > READ_BUDGET) {
        budget_exceeded = 1;
        return 0;
    }
    if (addr > DISK_BYTES || len > DISK_BYTES - addr) {
        return 0;
    }
    memcpy(dst, &disk[addr], len);
    return 1;
}

uint8_t usb_msc_storage_begin(void) { return 1; }
void usb_msc_storage_end(void) {}

static void put_le16(uint8_t *p, uint32_t value) {
    p[0] = (uint8_t)value;
    p[1] = (uint8_t)(value >> 8);
}

static void put_le32(uint8_t *p, uint32_t value) {
    put_le16(p, value);
    put_le16(&p[2], value >> 16);
}

static uint32_t fat_eoc(const struct volume *v) {
    return v->fat_bits == 12u ? 0x0FFFu : 0xFFFFu;
}

static uint32_t root_addr(const struct volume *v) {
    return (RESERVED_SECTORS + FAT_COPIES * v->sectors_per_fat) * v->bytes_per_sector;
}

static uint32_t cluster_addr(const struct volume *v, uint32_t cluster) {
    return root_addr(v) + ROOT_ENTRIES * DIR_ENTRY_BYTES + (cluster - 2u) * v->bytes_per_sector;
}

static void set_fat(const struct volume *v, uint32_t cluster, uint32_t value) {
    uint8_t *fat = &disk[RESERVED_SECTORS * v->bytes_per_sector];
    if (v->fat_bits == 16u) {
        put_le16(&fat[cluster * 2u], value);
        return;
    }
    // FAT12 packs two 12-bit entries into three bytes.
    uint8_t *p = &fat[cluster + cluster / 2u];
    if (cluster & 1u) {
        p[0] = (uint8_t)((p[0] & 0x0Fu) | (value << 4));
        p[1] = (uint8_t)(value >> 4);
    } else {
        p[0] = (uint8_t)value;
        p[1] = (uint8_t)((p[1] & 0xF0u) | ((value >> 8) & 0x0Fu));
    }
}

static void format_volume(const struct volume *v) {
    memset(disk, 0, sizeof(disk));
    disk[0] = 0xEBu;
    disk[1] = 0x3Cu;
    disk[2] = 0x90u;
    put_le16(&disk[11], v->bytes_per_sector);
    disk[13] = 1u;
    put_le16(&disk[14], RESERVED_SECTORS);
    disk[16] = FAT_COPIES;
    put_le16(&disk[17], ROOT_ENTRIES);
    put_le16(&disk[19], v->total_sectors);
    disk[21] = 0xF8u;
    put_le16(&disk[22], v->sectors_per_fat);
    disk[510] = 0x55u;
    disk[511] = 0xAAu;
    set_fat(v, 0u, fat_eoc(v) & ~7u);
    set_fat(v, 1u, fat_eoc(v));
    reads = 0;
    budget_exceeded = 0;
    next_dir_slot = 0;
}

static void add_entry(const struct volume *v, const char *name83, uint8_t attr,
                      uint32_t cluster, uint32_t size) {
    uint8_t *entry = &disk[root_addr(v) + next_dir_slot++ * DIR_ENTRY_BYTES];
    memcpy(entry, name83, 11);
    entry[11] = attr;
    put_le16(&entry[26], cluster);
    put_le32(&entry[28], size);
}

// Stores data in consecutive clusters from first on and links them into one chain.
static void store_file(const struct volume *v, uint32_t first, const void *data, uint32_t size) {
    uint32_t clusters = (size + v->bytes_per_sector - 1u) / v->bytes_per_sector;
    memcpy(&disk[cluster_addr(v, first)], data, size);
    for (uint32_t i = 0; i + 1u < clusters; ++i) {
        set_fat(v, first + i, first + i + 1u);
    }
    set_fat(v, first + clusters - 1u, fat_eoc(v));
}

static uint8_t expected_sample(uint32_t index) {
    return (uint8_t)((index * 37u) % 256u);
}

static void test_multi_cluster_csv(const struct volume *v) {
    static char csv[CSV_BYTES + 1u];
    static uint8_t samples[CSV_VALUES];

    for (uint32_t i = 0; i < CSV_VALUES; ++i) {
        snprintf(&csv[i * CSV_LINE_BYTES], CSV_LINE_BYTES + 1u, "%03u\n", (unsigned)expected_sample(i));
    }
    format_volume(v);
    store_file(v, 2u, csv, CSV_BYTES);
    add_entry(v, "SINE    CSV", ATTR_ARCHIVE, 2u, CSV_BYTES);

    assert(arb_scan_files());
    assert(arb_file_count() == 1u);
    assert(!strcmp(arb_file_name(0), "SINE"));
    assert(arb_file_sample_count(0) == CSV_VALUES);
    memset(samples, 0, sizeof(samples));
    assert(arb_load_file(0, samples, CSV_VALUES));
    for (uint32_t i = 0; i < CSV_VALUES; ++i) {
        assert(samples[i] == expected_sample(i));
    }
}

// macOS writes "._sine.csv" next to "sine.csv"; its short name is "_SINE~1.CSV".
static void test_hidden_companions_skipped(void) {
    static const uint8_t apple_double[16] = {0x00, 0x05, 0x16, 0x07, 0x00, 0x02};
    static const char csv[] = "0\n128\n255\n";
    const struct volume *v = &fat12_volume;

    format_volume(v);
    store_file(v, 2u, apple_double, sizeof(apple_double));
    store_file(v, 3u, csv, sizeof(csv) - 1u);
    add_entry(v, "_SINE~1 CSV", ATTR_ARCHIVE, 2u, sizeof(apple_double));
    add_entry(v, "HIDDEN  CSV", 0x02u, 2u, sizeof(apple_double));
    add_entry(v, "SYSTEM  CSV", 0x04u, 2u, sizeof(apple_double));
    add_entry(v, "FOLDER  CSV", 0x10u, 2u, 0u);
    add_entry(v, "SINE    CSV", ATTR_ARCHIVE, 3u, sizeof(csv) - 1u);
    add_entry(v, "_CAL    CSV", ATTR_ARCHIVE, 3u, sizeof(csv) - 1u);
    next_dir_slot = v->bytes_per_sector / DIR_ENTRY_BYTES;
    add_entry(v, "STALE   CSV", ATTR_ARCHIVE, 3u, sizeof(csv) - 1u);

    assert(arb_scan_files());
    assert(arb_file_count() == 2u);
    assert(!strcmp(arb_file_name(0), "SINE"));
    assert(!strcmp(arb_file_name(1), "_CAL"));
    assert(arb_file_sample_count(1) == 3u);
    assert(arb_file_sample_count(0) == 3u);
}

// A damaged FAT whose chain points back at itself must not hang the generator.
static void test_cyclic_chain_terminates(const struct volume *v) {
    static uint8_t blank[4096];
    static uint8_t samples[CSV_VALUES];

    memset(blank, '\n', sizeof(blank));
    format_volume(v);
    store_file(v, 5u, blank, v->bytes_per_sector);
    set_fat(v, 5u, 5u);
    add_entry(v, "LOOP    CSV", ATTR_ARCHIVE, 5u, 0xFFFFFFFFu);

    assert(arb_scan_files());
    assert(arb_file_count() == 1u);
    assert(arb_file_sample_count(0) == 0u);
    assert(!arb_load_file(0, samples, CSV_VALUES));
    assert(!budget_exceeded);
}

int main(void) {
    test_multi_cluster_csv(&fat12_volume);
    test_multi_cluster_csv(&fat16_volume);
    test_hidden_companions_skipped();
    test_cyclic_chain_terminates(&fat12_volume);
    test_cyclic_chain_terminates(&fat16_volume);
    puts("Arbitrary CSV loader tests passed");
    return 0;
}
