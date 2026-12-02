#include "arb_csv.h"
#include "usb_msc.h"
#include "w25q.h"

#include <stdint.h>

#define SECTOR_SIZE 4096u
// The FAT type follows from the data cluster count alone (as in usb_msc.c):
// a host formats the small drive with 4096-byte sectors as FAT12.
#define FAT12_MAX_CLUSTERS 4085u  // fewer clusters than this: FAT12
#define FAT16_MAX_CLUSTERS 65525u // fewer clusters than this: FAT16
#define FAT12_ENTRY_MASK 0x0FFFu
#define FAT32_ENTRY_MASK 0x0FFFFFFFu
#define FAT_CHAIN_END 0xFFFFFFFFu
#define FIRST_DATA_CLUSTER 2u
#define DIR_ENTRY_SIZE 32u
#define DIR_ATTR_OFFSET 11u
#define DIR_END_MARKER 0x00u
#define DIR_DELETED_MARKER 0xE5u
#define ATTR_HIDDEN 0x02u
#define ATTR_SYSTEM 0x04u
#define ATTR_VOLUME_ID 0x08u // also set in every long-name entry
#define ATTR_DIRECTORY 0x10u
#define ATTR_NOT_WAVEFORM (ATTR_HIDDEN | ATTR_SYSTEM | ATTR_VOLUME_ID | ATTR_DIRECTORY)

enum fat_type {
    FAT_TYPE_12 = 12,
    FAT_TYPE_16 = 16,
    FAT_TYPE_32 = 32,
};

struct arb_file {
    char name[ARB_FILENAME_LEN];
    uint32_t start_cluster;
    uint32_t file_size;
    uint16_t sample_count;
};

static uint8_t sector_buf[SECTOR_SIZE];
static struct arb_file files[ARB_MAX_FILES];
static uint8_t file_count;
static uint8_t scanned;

static uint32_t partition_addr;
static uint16_t bytes_per_sec;
static uint8_t  sec_per_cluster;
static uint16_t reserved_sec;
static uint8_t  fat_count;
static uint32_t fat_size;
static uint32_t root_cluster;
static uint16_t root_entries;
static uint8_t  fat_type;
static uint32_t cluster_count;
static uint32_t cluster_bytes;

static uint8_t read_sector(uint32_t addr) {
    return w25q_read(addr, sector_buf, SECTOR_SIZE);
}

static uint16_t get_le16(const uint8_t *p) {
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8u));
}

static uint32_t get_le32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8u) |
           ((uint32_t)p[2] << 16u) | ((uint32_t)p[3] << 24u);
}

static uint8_t detect_fat_type(uint32_t total_sec) {
    uint32_t root_sec = ((uint32_t)root_entries * DIR_ENTRY_SIZE + bytes_per_sec - 1u) /
                        bytes_per_sec;
    uint32_t meta_sec = reserved_sec + (uint32_t)fat_count * fat_size + root_sec;

    if (meta_sec >= total_sec) {
        return 0;
    }
    cluster_count = (total_sec - meta_sec) / sec_per_cluster;
    if (cluster_count < FIRST_DATA_CLUSTER) {
        return 0;
    }
    fat_type = cluster_count < FAT12_MAX_CLUSTERS ? FAT_TYPE_12 :
               (cluster_count < FAT16_MAX_CLUSTERS ? FAT_TYPE_16 : FAT_TYPE_32);
    cluster_bytes = (uint32_t)sec_per_cluster * bytes_per_sec;
    return 1;
}

static uint8_t parse_bpb(void) {
    if (sector_buf[510] != 0x55 || sector_buf[511] != 0xAA) {
        return 0;
    }
    bytes_per_sec = get_le16(&sector_buf[11]);
    if (bytes_per_sec < 512 || bytes_per_sec > SECTOR_SIZE || (bytes_per_sec & (bytes_per_sec - 1u))) {
        return 0;
    }
    sec_per_cluster = sector_buf[13];
    if (sec_per_cluster == 0) {
        return 0;
    }
    reserved_sec = get_le16(&sector_buf[14]);
    if (reserved_sec == 0) {
        return 0;
    }
    fat_count = sector_buf[16];
    if (fat_count == 0) {
        return 0;
    }
    root_entries = get_le16(&sector_buf[17]);

    uint32_t total_sec = get_le16(&sector_buf[19]);
    if (total_sec == 0) {
        total_sec = get_le32(&sector_buf[32]);
    }
    fat_size = get_le16(&sector_buf[22]);
    if (fat_size == 0) {
        fat_size = get_le32(&sector_buf[36]);
    }
    if (total_sec == 0 || fat_size == 0 || !detect_fat_type(total_sec)) {
        return 0;
    }

    root_cluster = 0;
    if (fat_type == FAT_TYPE_32) {
        root_cluster = get_le32(&sector_buf[44]);
        if (root_cluster == 0) {
            return 0;
        }
    }
    return 1;
}

static uint8_t mount(void) {
    if (!read_sector(0)) {
        return 0;
    }

    partition_addr = 0;
    if (sector_buf[510] == 0x55 && sector_buf[511] == 0xAA) {
        uint8_t type = sector_buf[450];
        if (type == 0x01 || type == 0x04 || type == 0x06 ||
            type == 0x0B || type == 0x0C || type == 0x0E) {
            partition_addr = get_le32(&sector_buf[454]) * 512u;
        }
    }

    if (!read_sector(partition_addr)) {
        return 0;
    }
    return parse_bpb();
}

static uint32_t first_data_sector(void) {
    if (fat_type == FAT_TYPE_32) {
        return reserved_sec + (uint32_t)fat_count * fat_size;
    }
    return reserved_sec + (uint32_t)fat_count * fat_size +
           ((uint32_t)root_entries * 32u + bytes_per_sec - 1u) / bytes_per_sec;
}

static uint32_t cluster_to_addr(uint32_t cluster) {
    if (cluster < FIRST_DATA_CLUSTER || cluster >= cluster_count + FIRST_DATA_CLUSTER) {
        return 0;
    }
    uint32_t fds = first_data_sector();
    uint32_t sec = fds + (cluster - 2u) * (uint32_t)sec_per_cluster;
    return partition_addr + sec * (uint32_t)bytes_per_sec;
}

static uint32_t fat_entry_offset(uint32_t cluster) {
    if (fat_type == FAT_TYPE_32) {
        return cluster * 4u;
    }
    if (fat_type == FAT_TYPE_16) {
        return cluster * 2u;
    }
    return cluster + cluster / 2u; // FAT12: 1.5 bytes per entry
}

// Reads the entry bytes directly: a FAT12 entry can straddle a sector boundary.
static uint32_t read_fat_entry(uint32_t cluster) {
    uint32_t addr = partition_addr + (uint32_t)reserved_sec * bytes_per_sec +
                    fat_entry_offset(cluster);
    uint8_t raw[4];
    uint32_t entry;

    if (!w25q_read(addr, raw, fat_type == FAT_TYPE_32 ? 4u : 2u)) {
        return FAT_CHAIN_END;
    }
    if (fat_type == FAT_TYPE_32) {
        entry = get_le32(raw) & FAT32_ENTRY_MASK;
    } else if (fat_type == FAT_TYPE_16) {
        entry = get_le16(raw);
    } else {
        entry = (cluster & 1u) ? (uint32_t)(get_le16(raw) >> 4u) : get_le16(raw) & FAT12_ENTRY_MASK;
    }
    // End-of-chain and bad-cluster marks lie above the last cluster of every
    // FAT type, so one range check ends the chain for them and for garbage.
    if (entry < FIRST_DATA_CLUSTER || entry >= cluster_count + FIRST_DATA_CLUSTER) {
        return FAT_CHAIN_END;
    }
    return entry;
}

static char to_upper(char c) {
    if (c >= 'a' && c <= 'z') {
        return (char)(c - 32);
    }
    return c;
}

static uint8_t is_csv_ext(const uint8_t *entry) {
    char ext[4];
    ext[0] = (char)to_upper((char)entry[8]);
    ext[1] = (char)to_upper((char)entry[9]);
    ext[2] = (char)to_upper((char)entry[10]);
    ext[3] = 0;
    return ext[0] == 'C' && ext[1] == 'S' && ext[2] == 'V';
}

static void dir_name_short(const uint8_t *entry, char *out, uint8_t max_len) {
    uint8_t o = 0;
    uint8_t i;

    for (i = 0; i < 8 && entry[i] != ' '; ++i) {
        if (o + 1u < max_len) {
            out[o++] = (char)entry[i];
        }
    }
    if (o + 1u < max_len) {
        out[o] = 0;
    } else {
        out[max_len - 1u] = 0;
    }
}

static uint8_t is_waveform_entry(const uint8_t *entry) {
    if (entry[0] == DIR_DELETED_MARKER || (entry[DIR_ATTR_OFFSET] & ATTR_NOT_WAVEFORM) ||
        !is_csv_ext(entry)) {
        return 0;
    }
    // Some hosts give AppleDouble files ordinary attributes and an _NAME~1 alias.
    // An underscore alone is legal in user waveform names.
    if ((entry[0] == '_' || entry[0] == '.') && get_le32(entry + 28) >= 4u) {
        uint32_t cluster = get_le16(entry + 26);
        if (fat_type == FAT_TYPE_32) cluster |= (uint32_t)get_le16(entry + 20) << 16;
        uint32_t addr = cluster_to_addr(cluster);
        uint8_t header[4];
        if (addr && w25q_read(addr, header, sizeof(header)) &&
            get_le32(header) == 0x07160500u) return 0;
    }
    return 1;
}

// Adds the waveform entries of the directory sector in sector_buf to files[]
// and returns the new file count.
static uint8_t collect_csv_entries(uint8_t found, uint8_t *done) {
    for (uint16_t i = 0; i < bytes_per_sec && found < ARB_MAX_FILES; i += DIR_ENTRY_SIZE) {
        const uint8_t *entry = &sector_buf[i];
        if (entry[0] == DIR_END_MARKER) { *done = 1; break; }
        if (!is_waveform_entry(entry)) continue;

        dir_name_short(entry, files[found].name, ARB_FILENAME_LEN);
        files[found].start_cluster = get_le16(&entry[26]);
        if (fat_type == FAT_TYPE_32) {
            files[found].start_cluster |= (uint32_t)get_le16(&entry[20]) << 16u;
        }
        files[found].file_size = get_le32(&entry[28]);
        files[found].sample_count = 0;
        ++found;
    }
    return found;
}

static uint8_t scan_root(void) {
    uint8_t found = 0;
    uint8_t done = 0;

    if (fat_type == FAT_TYPE_32) {
        uint32_t cluster = root_cluster;
        uint32_t hops = 0;

        // A chain longer than the volume has clusters is a cycle in a damaged FAT.
        while (cluster != FAT_CHAIN_END && found < ARB_MAX_FILES && hops++ < cluster_count) {
            uint32_t dir_addr = cluster_to_addr(cluster);
            if (!dir_addr) break;
            for (uint32_t s = 0; s < sec_per_cluster && found < ARB_MAX_FILES; ++s) {
                if (!w25q_read(dir_addr + s * bytes_per_sec, sector_buf, bytes_per_sec)) {
                    done = 1;
                    break;
                }
                found = collect_csv_entries(found, &done);
                if (done) break;
            }
            if (done) break;
            cluster = read_fat_entry(cluster);
        }
        file_count = found;
        return found > 0 ? 1u : 0u;
    }

    uint32_t root_sec = reserved_sec + (uint32_t)fat_count * fat_size;
    uint32_t root_addr = partition_addr + root_sec * (uint32_t)bytes_per_sec;
    uint32_t root_sectors = ((uint32_t)root_entries * 32u + bytes_per_sec - 1u) / bytes_per_sec;

    for (uint16_t sec = 0; sec < root_sectors && found < ARB_MAX_FILES; ++sec) {
        if (!w25q_read(root_addr + (uint32_t)sec * bytes_per_sec, sector_buf, bytes_per_sec)) break;
        found = collect_csv_entries(found, &done);
        if (done) break;
    }
    file_count = found;
    return found > 0 ? 1u : 0u;
}

static uint16_t stream_csv_values(uint32_t start_cluster, uint32_t file_size,
                                   uint8_t *buffer, uint16_t max) {
    uint32_t cluster = start_cluster;
    uint32_t bytes_left = file_size;
    uint16_t parsed = 0;
    uint16_t partial = 0;
    uint8_t in_val = 0;
    uint32_t hops = 0; // guards against a cyclic chain, see scan_root()

    while (cluster != FAT_CHAIN_END && bytes_left > 0 && parsed < max && hops++ < cluster_count) {
        uint32_t addr = cluster_to_addr(cluster);
        if (addr == 0) break;

        uint32_t off = 0;

        while (off < cluster_bytes && bytes_left > 0 && parsed < max) {
            uint16_t sector_bytes = bytes_per_sec;
            if ((uint32_t)sector_bytes > bytes_left) {
                sector_bytes = (uint16_t)bytes_left;
            }
            if (!read_sector((uint32_t)(addr + off))) {
                goto done;
            }
            for (uint16_t i = 0; i < sector_bytes && bytes_left > 0 && parsed < max; ++i) {
                char c = (char)sector_buf[i];
                --bytes_left;
                if (c >= '0' && c <= '9') {
                    partial = (uint16_t)(partial * 10u + (uint16_t)(c - '0'));
                    if (partial > 255u) {
                        partial = 255u;
                    }
                    in_val = 1;
                } else if (in_val) {
                    if (buffer) {
                        buffer[parsed] = (uint8_t)partial;
                    }
                    ++parsed;
                    partial = 0;
                    in_val = 0;
                }
            }
            off += bytes_per_sec;
        }
        cluster = read_fat_entry(cluster);
    }

    if (in_val && parsed < max) {
        if (buffer) {
            buffer[parsed] = (uint8_t)partial;
        }
        ++parsed;
    }

done:
    return parsed;
}

uint8_t arb_scan_files(void) {
    uint8_t i;
    uint8_t ok;

    for (i = 0; i < ARB_MAX_FILES; ++i) {
        files[i].name[0] = 0;
        files[i].start_cluster = 0;
        files[i].file_size = 0;
        files[i].sample_count = 0;
    }
    file_count = 0;
    scanned = 0;

    // Retry on the next call while the USB host is writing.
    if (!usb_msc_storage_begin()) {
        return 0;
    }
    ok = mount() && scan_root();
    usb_msc_storage_end();
    if (!ok) {
        return 0;
    }
    scanned = 1;
    return file_count > 0 ? 1u : 0u;
}

uint8_t arb_file_count(void) {
    if (!scanned) {
        arb_scan_files();
    }
    return file_count;
}

const char *arb_file_name(uint8_t index) {
    if (index >= file_count) {
        return "";
    }
    return files[index].name;
}

uint16_t arb_file_sample_count(uint8_t index) {
    if (index >= file_count) {
        return 0;
    }
    if (files[index].sample_count == 0 && files[index].start_cluster != 0 &&
        usb_msc_storage_begin()) {
        files[index].sample_count = stream_csv_values(files[index].start_cluster,
                                                       files[index].file_size, 0, 2048);
        usb_msc_storage_end();
    }
    return files[index].sample_count;
}

uint8_t arb_load_file(uint8_t index, uint8_t *buffer, uint16_t max) {
    uint16_t parsed;

    if (index >= file_count) {
        return 0;
    }
    if (files[index].start_cluster == 0 || !usb_msc_storage_begin()) {
        return 0;
    }

    parsed = stream_csv_values(files[index].start_cluster, files[index].file_size,
                                buffer, max);
    usb_msc_storage_end();
    files[index].sample_count = parsed;
    return parsed > 0 ? 1u : 0u;
}
