#include "usb_msc.h"

#include "app_config.h"
#include "board.h"
#include "bootloader.h"
#include "fw_update.h"
#include "hw.h"
#include "screenshot.h"
#include "stock_logo.h"
#include "ui.h"
#include "w25q.h"

#include <stddef.h>
#include <stdint.h>

enum {
    USB_EP0_SIZE = 64,
    USB_EP1_SIZE = 64,
    USB_EP2_SIZE = 16,
    USB_EP3_SIZE = 64,
    USB_EP0_TX = 0x0040,
    USB_EP0_RX = 0x0080,
    USB_EP1_TX = 0x00C0,
    USB_EP1_RX = 0x0100,
    USB_EP2_TX = 0x0140,
    USB_EP3_TX = 0x0160,
    USB_EP3_RX = 0x01A0,

    USB_ISTR_CTR = 0x8000,
    USB_ISTR_RESET = 0x0400,
    USB_ISTR_SUSP = 0x0800,
    USB_ISTR_WKUP = 0x1000,

    USB_CNTR_FRES = 0x0001,
    USB_CNTR_PDWN = 0x0002,
    USB_CNTR_CTRM = 0x8000,
    USB_CNTR_RESETM = 0x0400,
    USB_CNTR_SUSPM = 0x0800,
    USB_CNTR_WKUPM = 0x1000,

    USB_DADDR_EF = 0x80,

    USB_EP_CTR_RX = 0x8000,
    USB_EP_DTOG_RX = 0x4000,
    USB_EP_STAT_RX = 0x3000,
    USB_EP_SETUP = 0x0800,
    USB_EP_TYPE = 0x0600,
    USB_EP_KIND = 0x0100,
    USB_EP_CTR_TX = 0x0080,
    USB_EP_DTOG_TX = 0x0040,
    USB_EP_STAT_TX = 0x0030,
    USB_EP_ADDR = 0x000F,
    USB_EPREG_MASK = USB_EP_CTR_RX | USB_EP_SETUP | USB_EP_TYPE |
                     USB_EP_KIND | USB_EP_CTR_TX | USB_EP_ADDR,

    USB_EP_TYPE_BULK = 0x0000,
    USB_EP_TYPE_CONTROL = 0x0200,
    USB_EP_TYPE_ISO = 0x0400,
    USB_EP_TYPE_INTERRUPT = 0x0600,
    USB_STAT_DISABLED = 0,
    USB_STAT_STALL = 1,
    USB_STAT_NAK = 2,
    USB_STAT_VALID = 3,

    MSC_SECTOR_SIZE = 4096,
    FAT_TYPE_12 = 12,
    FAT_TYPE_16 = 16,
    FAT_TYPE_32 = 32,
    RAW_UPDATE_STAGE_BASE_LBA = 1,

    MSC_CSW_OK = 0,
    MSC_CSW_FAIL = 1,
    MSC_MEDIA_CHANGED = 1,
    MSC_MEDIA_REFRESH = 3, // Two medium-absent responses, then one medium-changed response.
    MSC_UPDATE_IDLE_APPLY_MS = 1000,
    USB_LINK_QUIET_CYCLES = 28800000u,
};

enum UsbEp0State {
    EP0_IDLE,
    EP0_TX_DATA,
    EP0_TX_STATUS,
    EP0_WAIT_OUT_STATUS,
    EP0_RX_DATA,
};

enum MscState {
    MSC_IDLE,
    MSC_SEND_SMALL_DATA,
    MSC_SEND_READ_DATA,
    MSC_SEND_CSW,
    MSC_WAIT_IN_CLEAR,
    MSC_DISCARD_OUT_DATA,
};

static const uint8_t usb_device_desc[] = {
    18, 1, 0x00, 0x02, 0xEF, 0x02, 0x01, USB_EP0_SIZE,
    0x3C, 0x2E, 0x20, 0x57, 0x00, 0x02, 1, 2, 3, 1,
};

static const uint8_t usb_config_desc[] = {
    9, 2, 98, 0, 3, 1, 0, 0x80, 50,
    9, 4, 0, 0, 2, 0x08, 0x06, 0x50, 0,
    7, 5, 0x81, 0x02, USB_EP1_SIZE, 0, 0,
    7, 5, 0x01, 0x02, USB_EP1_SIZE, 0, 0,
    8, 0x0B, 1, 2, 0x02, 0x02, 0x01, 0,
    9, 4, 1, 0, 1, 0x02, 0x02, 0x01, 0,
    5, 0x24, 0x00, 0x10, 0x01,
    5, 0x24, 0x01, 0x00, 2,
    4, 0x24, 0x02, 0x02,
    5, 0x24, 0x06, 1, 2,
    7, 5, 0x82, 0x03, USB_EP2_SIZE, 0, 16,
    9, 4, 2, 0, 2, 0x0A, 0x00, 0x00, 0,
    7, 5, 0x83, 0x02, USB_EP3_SIZE, 0, 0,
    7, 5, 0x03, 0x02, USB_EP3_SIZE, 0, 0,
};

static const uint8_t usb_lang_desc[] = {4, 3, 0x09, 0x04};
static const char usb_manufacturer[] = "F2C23T";
static const char usb_product[] = "Runtime Storage";
static const char usb_serial[] = "0001";

static volatile enum UsbEp0State ep0_state;
static const uint8_t *ep0_ptr;
static uint16_t ep0_left;
static uint8_t ep0_pending_address;
static uint8_t ep0_address_pending;
static volatile uint8_t usb_configured;
static volatile uint8_t usb_suspended;
static uint16_t usb_last_frame;
static uint32_t usb_last_frame_ticks;
#if SCOPE_RATE_PROBE
static volatile uint32_t diag_susp, diag_quiet, diag_rst, diag_charge;
#endif
static uint8_t usb_ready;

static volatile enum MscState msc_state;
static uint8_t msc_out_packet[USB_EP1_SIZE];
static volatile uint8_t msc_out_pending;
static uint16_t msc_out_len;
static uint16_t msc_out_pos;
static volatile uint32_t msc_io_epoch;
static uint32_t raw_flush_epoch;
static uint8_t raw_flush_pending;
static uint8_t msc_write_changed;
static uint8_t msc_small[64];
static uint8_t msc_sense_key;
static uint8_t msc_sense_asc;
static uint8_t msc_csw_status;
static uint32_t msc_tag;
static uint32_t msc_residue;
static uint32_t msc_data_len;
static uint32_t msc_data_pos;
static uint32_t msc_read_lba;
static uint32_t msc_read_remaining;
static uint16_t msc_sector_pos;
static uint32_t msc_write_lba;
static uint32_t msc_write_pos;
static uint32_t msc_discard_remaining;
static uint8_t msc_discard_status;
static uint8_t msc_root_shadow[MSC_SECTOR_SIZE];
static uint8_t msc_update_candidate;
static uint8_t msc_unit_attention;
static volatile uint8_t logo_update_write_protect;
static uint32_t msc_update_quiet_since_ms;
static uint32_t msc_disk_sectors;
static uint8_t raw_write_sector[MSC_SECTOR_SIZE];
static uint32_t raw_write_lba;
static uint8_t raw_write_loaded;
static uint8_t raw_write_dirty;
static uint8_t raw_write_failed;
static uint8_t raw_update_scan_pending;
static uint8_t raw_update_streaming;
static uint32_t raw_screenshot_clusters[SCREENSHOT_CLUSTER_COUNT];

static uint32_t cdc_pause_usb_irq(void);
static void cdc_restore_usb_irq(uint32_t enabled);

static void msc_abort_transfer(void) {
    ++msc_io_epoch;
    msc_out_pending = 0;
    msc_out_len = msc_out_pos = 0;
    msc_state = MSC_IDLE;
    raw_write_loaded = raw_write_dirty = raw_write_failed = 0;
    // An in-flight flash operation retains its buffer until polling completes.
    // Its old epoch prevents it from acknowledging a reset/aborted command.
}

typedef struct {
    uint8_t valid;
    uint8_t type;
    uint8_t sectors_per_cluster;
    uint8_t fat_count;
    uint16_t bytes_per_sector;
    uint32_t part_lba;
    uint32_t fat_lba;
    uint32_t sectors_per_fat;
    uint32_t root_lba;
    uint32_t root_dir_sectors;
    uint32_t root_cluster;
    uint32_t data_lba;
    uint32_t total_sectors;
} raw_fat_volume_t;

typedef struct {
    uint32_t first_cluster;
    uint32_t size;
    uint32_t dir_byte_addr;
    uint8_t short_name[11];
} raw_fat_file_t;

static raw_fat_file_t staged_file;

static void buf_zero(uint8_t *dst, uint16_t len) {
    while (len--) {
        *dst++ = 0;
    }
}

static void buf_copy(uint8_t *dst, const uint8_t *src, uint16_t len) {
    while (len--) {
        *dst++ = *src++;
    }
}

static uint16_t min_u16(uint16_t a, uint16_t b) {
    return a < b ? a : b;
}

static uint32_t be32(const uint8_t *p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
           ((uint32_t)p[2] << 8) | (uint32_t)p[3];
}

static uint16_t be16(const uint8_t *p) {
    return (uint16_t)(((uint16_t)p[0] << 8) | p[1]);
}

static void put_le16(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}

static uint32_t le32(const uint8_t *p) {
    return ((uint32_t)p[0]) | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void put_be32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v >> 24);
    p[1] = (uint8_t)(v >> 16);
    p[2] = (uint8_t)(v >> 8);
    p[3] = (uint8_t)v;
}

static void put_le32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
    p[2] = (uint8_t)(v >> 16);
    p[3] = (uint8_t)(v >> 24);
}

static uint16_t pma_rx_count(uint16_t size) {
    if (size > 62u) {
        uint16_t blocks = (uint16_t)((size + 31u) / 32u);
        return (uint16_t)(0x8000u | ((blocks - 1u) << 10));
    }
    return (uint16_t)(((size + 1u) / 2u) << 10);
}

static void pma_write(uint16_t addr, const uint8_t *src, uint16_t len) {
    uint16_t i = 0;
    while (i < len) {
        uint16_t v = src[i++];
        if (i < len) {
            v |= (uint16_t)src[i++] << 8;
        }
        USB_PMA16(addr) = v;
        addr = (uint16_t)(addr + 2u);
    }
}

static void pma_read(uint16_t addr, uint8_t *dst, uint16_t len) {
    uint16_t i = 0;
    while (i < len) {
        uint16_t v = USB_PMA16(addr);
        dst[i++] = (uint8_t)v;
        if (i < len) {
            dst[i++] = (uint8_t)(v >> 8);
        }
        addr = (uint16_t)(addr + 2u);
    }
}

static void pma_set_tx(uint8_t ep, uint16_t addr, uint16_t len) {
    uint16_t base = (uint16_t)(ep * 8u);
    USB_PMA16(base + 0u) = addr;
    USB_PMA16(base + 2u) = len;
}

static void pma_set_rx(uint8_t ep, uint16_t addr, uint16_t len) {
    uint16_t base = (uint16_t)(ep * 8u);
    USB_PMA16(base + 4u) = addr;
    USB_PMA16(base + 6u) = pma_rx_count(len);
}

static uint16_t pma_get_rx_count(uint8_t ep) {
    return (uint16_t)(USB_PMA16((uint16_t)(ep * 8u + 6u)) & 0x03FFu);
}

static void ep_set_type(uint8_t ep, uint16_t type) {
    USB_EPR(ep) = (uint16_t)(USB_EP_CTR_RX | USB_EP_CTR_TX | type | ep);
}

static void ep_set_tx_stat(uint8_t ep, uint8_t stat) {
    uint16_t reg = USB_EPR(ep);
    uint16_t desired = (uint16_t)((uint16_t)stat << 4);
    // CTR flags are rc_w0: preserve both, including transfers racing the read.
    USB_EPR(ep) = (uint16_t)((reg & USB_EPREG_MASK) | USB_EP_CTR_RX | USB_EP_CTR_TX |
                             ((reg ^ desired) & USB_EP_STAT_TX));
}

static void ep_set_rx_stat(uint8_t ep, uint8_t stat) {
    uint16_t reg = USB_EPR(ep);
    uint16_t desired = (uint16_t)((uint16_t)stat << 12);
    USB_EPR(ep) = (uint16_t)((reg & USB_EPREG_MASK) | USB_EP_CTR_RX | USB_EP_CTR_TX |
                             ((reg ^ desired) & USB_EP_STAT_RX));
}

static void ep_clear_tx_ctr(uint8_t ep) {
    uint16_t reg = USB_EPR(ep);
    USB_EPR(ep) = (uint16_t)((reg & USB_EPREG_MASK & ~USB_EP_CTR_TX) |
                             USB_EP_CTR_RX);
}

static void ep_clear_rx_ctr(uint8_t ep) {
    uint16_t reg = USB_EPR(ep);
    USB_EPR(ep) = (uint16_t)((reg & USB_EPREG_MASK & ~USB_EP_CTR_RX) |
                             USB_EP_CTR_TX);
}

static void msc_bulk_reset(void) {
    msc_abort_transfer();
    uint16_t reg = USB_EPR(1);
    uint16_t tx = (reg & USB_EP_STAT_TX) == (USB_STAT_STALL << 4) ?
        USB_STAT_STALL : USB_STAT_NAK;
    uint16_t rx = (reg & USB_EP_STAT_RX) == (USB_STAT_STALL << 12) ?
        USB_STAT_STALL : USB_STAT_VALID;
    // Drop stale completions/IN data, but BOT reset must preserve HALT and
    // the DATA toggles. CLEAR_FEATURE from the host resets each toggle later.
    USB_EPR(1) = (uint16_t)((reg & (USB_EP_TYPE | USB_EP_KIND | USB_EP_ADDR)) |
        ((reg ^ (tx << 4)) & USB_EP_STAT_TX) | ((reg ^ (rx << 12)) & USB_EP_STAT_RX));
}

static void msc_clear_bulk_halt(uint16_t addr) {
    uint16_t reg = USB_EPR(1);
    uint16_t mask = addr == 0x81u ? USB_EP_STAT_TX : USB_EP_STAT_RX;
    uint16_t shift = addr == 0x81u ? 4u : 12u;
    uint16_t desired = reg & mask;
    uint16_t toggle = addr == 0x81u ? USB_EP_DTOG_TX : USB_EP_DTOG_RX;
    if (desired == (uint16_t)(USB_STAT_STALL << shift)) {
        uint8_t rx_free = !msc_out_pending && (!raw_flush_pending || raw_flush_epoch != msc_io_epoch);
        desired = (uint16_t)((addr == 0x01u && rx_free ? USB_STAT_VALID : USB_STAT_NAK) << shift);
    }
    USB_EPR(1) = (uint16_t)((reg & USB_EPREG_MASK) | USB_EP_CTR_RX | USB_EP_CTR_TX |
        ((reg ^ desired) & mask) | (reg & toggle));
}

static void ep0_send_next(void) {
    uint16_t n = min_u16(ep0_left, USB_EP0_SIZE);
    if (n) {
        pma_write(USB_EP0_TX, ep0_ptr, n);
        ep0_ptr += n;
        ep0_left = (uint16_t)(ep0_left - n);
        ep0_state = EP0_TX_DATA;
    } else {
        ep0_state = EP0_TX_STATUS;
    }
    pma_set_tx(0, USB_EP0_TX, n);
    ep_set_tx_stat(0, USB_STAT_VALID);
}

static void ep0_send(const uint8_t *data, uint16_t len, uint16_t requested) {
    ep0_ptr = data;
    ep0_left = min_u16(len, requested);
    ep_set_rx_stat(0, USB_STAT_VALID);
    ep0_send_next();
}

static void ep0_send_zlp(void) {
    ep0_ptr = 0;
    ep0_left = 0;
    ep0_state = EP0_TX_STATUS;
    pma_set_tx(0, USB_EP0_TX, 0);
    ep_set_tx_stat(0, USB_STAT_VALID);
}

static void ep0_stall(void) {
    ep0_state = EP0_IDLE;
    ep_set_tx_stat(0, USB_STAT_STALL);
    ep_set_rx_stat(0, USB_STAT_STALL);
}

static uint16_t make_string_desc(uint8_t index) {
    const char *s;
    uint16_t i = 0;
    if (index == 0) {
        buf_copy(msc_small, usb_lang_desc, sizeof(usb_lang_desc));
        return sizeof(usb_lang_desc);
    }
    if (index == 1) {
        s = usb_manufacturer;
    } else if (index == 2) {
        s = usb_product;
    } else if (index == 3) {
        s = usb_serial;
    } else {
        return 0;
    }
    msc_small[1] = 3;
    while (s[i] && i < 31u) {
        msc_small[2u + i * 2u] = (uint8_t)s[i];
        msc_small[3u + i * 2u] = 0;
        ++i;
    }
    msc_small[0] = (uint8_t)(2u + i * 2u);
    return msc_small[0];
}

static void msc_set_sense(uint8_t key, uint8_t asc) {
    msc_sense_key = key;
    msc_sense_asc = asc;
}

static void msc_prepare_csw(uint8_t status, uint32_t residue) {
    put_le32(&msc_small[0], 0x53425355u);
    put_le32(&msc_small[4], msc_tag);
    put_le32(&msc_small[8], residue);
    msc_small[12] = status;
    msc_data_pos = 0;
    msc_data_len = 13;
    msc_state = MSC_SEND_CSW;
}

static void ep1_send_raw(const uint8_t *data, uint16_t len) {
    pma_write(USB_EP1_TX, data, len);
    pma_set_tx(1, USB_EP1_TX, len);
    ep_set_tx_stat(1, USB_STAT_VALID);
}

static void msc_send_next_in(void);

static void msc_start_small_in(uint16_t len, uint8_t status, uint32_t residue) {
    msc_data_pos = 0;
    msc_data_len = len;
    msc_csw_status = status;
    msc_residue = residue;
    msc_state = len ? MSC_SEND_SMALL_DATA : MSC_SEND_CSW;
    if (!len) {
        msc_prepare_csw(status, residue);
    }
    msc_send_next_in();
}

static uint8_t ascii_upper(uint8_t c) {
    if (c >= 'a' && c <= 'z') {
        return (uint8_t)(c - ('a' - 'A'));
    }
    return c;
}

static uint16_t le16_at(const uint8_t *p) {
    return (uint16_t)(p[0] | (uint16_t)p[1] << 8);
}

static uint32_t le32_at(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static uint8_t root_entry_ext_is_bin(const uint8_t *entry) {
    return ascii_upper(entry[8]) == 'B' &&
           ascii_upper(entry[9]) == 'I' &&
           ascii_upper(entry[10]) == 'N';
}

static uint8_t root_entry_name_has_f2c23t(const uint8_t *entry) {
    static const uint8_t needle[] = {'F', '2', 'C', '2', '3', 'T'};
    uint8_t matched = 0;
    for (uint8_t i = 0; i < 8u; ++i) {
        uint8_t c = ascii_upper(entry[i]);
        if (c == ' ') {
            break;
        }
        if (c == needle[matched]) {
            ++matched;
            if (matched == sizeof(needle)) {
                return 1;
            }
        } else {
            matched = c == needle[0] ? 1u : 0u;
        }
    }
    return 0;
}

static uint8_t lfn_char_match(uint8_t c, uint8_t *matched) {
    static const uint8_t needle[] = {'F', '2', 'C', '2', '3', 'T'};
    c = ascii_upper(c);
    if (c == needle[*matched]) {
        ++*matched;
        if (*matched == sizeof(needle)) {
            return 1;
        }
    } else {
        *matched = c == needle[0] ? 1u : 0u;
    }
    return 0;
}

static uint8_t lfn_entry_has_f2c23t(const uint8_t *entry, uint8_t *matched) {
    static const uint8_t offsets[13] = {1, 3, 5, 7, 9, 14, 16, 18, 20, 22, 24, 28, 30};
    for (uint8_t i = 0; i < sizeof(offsets); ++i) {
        uint8_t off = offsets[i];
        uint16_t ch = (uint16_t)entry[off] | ((uint16_t)entry[off + 1u] << 8);
        if (ch == 0x0000u || ch == 0xFFFFu) {
            continue;
        }
        if (ch > 0x7Fu) {
            *matched = 0;
            continue;
        }
        if (lfn_char_match((uint8_t)ch, matched)) {
            return 1;
        }
    }
    return 0;
}

static uint8_t raw_write_flush(void) {
    uint8_t ok = 1;
    if (raw_write_loaded && raw_write_dirty) {
        ok = w25q_write_sector(raw_write_lba * (uint32_t)MSC_SECTOR_SIZE, raw_write_sector);
        raw_write_dirty = 0;
    }
    return ok;
}

static uint8_t is_power_of_two_u32(uint32_t value) {
    return value && ((value & (value - 1u)) == 0);
}

static uint8_t raw_fat_read_sector(const raw_fat_volume_t *fat, uint32_t lba, uint8_t *dst) {
    if (!fat || !fat->valid || !dst || fat->bytes_per_sector > MSC_SECTOR_SIZE) {
        return 0;
    }
    buf_zero(dst, MSC_SECTOR_SIZE);
    return w25q_read(lba * (uint32_t)fat->bytes_per_sector, dst, fat->bytes_per_sector);
}

static uint8_t raw_fat_read_bytes(const raw_fat_volume_t *fat,
                                  uint32_t byte_addr,
                                  uint8_t *dst,
                                  uint16_t len) {
    if (!fat || !fat->valid || !dst || !len) {
        return 0;
    }
    return w25q_read(byte_addr, dst, len);
}

static uint8_t raw_fat_parse_bpb(raw_fat_volume_t *fat, uint32_t part_lba, const uint8_t *bpb) {
    uint16_t bytes_per_sector = (uint16_t)bpb[11] | ((uint16_t)bpb[12] << 8);
    uint8_t sectors_per_cluster = bpb[13];
    uint16_t reserved = (uint16_t)bpb[14] | ((uint16_t)bpb[15] << 8);
    uint8_t fat_count = bpb[16];
    uint16_t root_entries = (uint16_t)bpb[17] | ((uint16_t)bpb[18] << 8);
    uint16_t total16 = (uint16_t)bpb[19] | ((uint16_t)bpb[20] << 8);
    uint16_t fat16 = (uint16_t)bpb[22] | ((uint16_t)bpb[23] << 8);
    uint32_t total32 = le32_at(&bpb[32]);
    uint32_t fat32 = le32_at(&bpb[36]);
    uint32_t total_sectors = total16 ? total16 : total32;
    uint32_t sectors_per_fat = fat16 ? fat16 : fat32;
    uint32_t root_dir_sectors;
    uint32_t metadata_sectors;
    uint32_t data_sectors;
    uint32_t clusters;

    if (bpb[510] != 0x55u || bpb[511] != 0xAAu) {
        return 0;
    }
    if ((bpb[0] != 0xEBu && bpb[0] != 0xE9u && bpb[0] != 0xE8u) ||
        (bytes_per_sector != 512u && bytes_per_sector != 1024u &&
         bytes_per_sector != 2048u && bytes_per_sector != 4096u) ||
        !is_power_of_two_u32(sectors_per_cluster) ||
        !reserved || !fat_count || fat_count > 2u || !total_sectors || !sectors_per_fat) {
        return 0;
    }

    root_dir_sectors = (((uint32_t)root_entries * 32u) + bytes_per_sector - 1u) / bytes_per_sector;
    metadata_sectors = (uint32_t)reserved + (uint32_t)fat_count * sectors_per_fat + root_dir_sectors;
    if (metadata_sectors >= total_sectors) {
        return 0;
    }
    data_sectors = total_sectors - metadata_sectors;
    clusters = data_sectors / sectors_per_cluster;
    if (clusters < 2u) {
        return 0;
    }

    fat->valid = 1;
    fat->type = clusters < 4085u ? FAT_TYPE_12 : (clusters < 65525u ? FAT_TYPE_16 : FAT_TYPE_32);
    fat->bytes_per_sector = bytes_per_sector;
    fat->sectors_per_cluster = sectors_per_cluster;
    fat->fat_count = fat_count;
    fat->part_lba = part_lba;
    fat->fat_lba = part_lba + reserved;
    fat->sectors_per_fat = sectors_per_fat;
    fat->root_dir_sectors = root_dir_sectors;
    fat->total_sectors = total_sectors;
    fat->data_lba = part_lba + metadata_sectors;
    if (fat->type == FAT_TYPE_32) {
        fat->root_cluster = le32_at(&bpb[44]);
        if (fat->root_cluster < 2u) {
            fat->root_cluster = 2;
        }
        fat->root_lba = fat->data_lba + (fat->root_cluster - 2u) * sectors_per_cluster;
    } else {
        fat->root_cluster = 0;
        fat->root_lba = part_lba + reserved + (uint32_t)fat_count * sectors_per_fat;
    }
    return 1;
}

static uint8_t raw_fat_mount(raw_fat_volume_t *fat) {
    uint8_t *sector = msc_root_shadow;

    buf_zero((uint8_t *)fat, sizeof(*fat));
    if (!w25q_read(0, sector, MSC_SECTOR_SIZE)) {
        return 0;
    }
    if (raw_fat_parse_bpb(fat, 0, sector)) {
        return 1;
    }

    for (uint8_t i = 0; i < 4u; ++i) {
        const uint8_t *entry = &sector[446u + (uint16_t)i * 16u];
        uint32_t start_lba = le32_at(&entry[8]);
        if (!entry[4] || !start_lba || start_lba >= msc_disk_sectors) {
            continue;
        }
        if (!w25q_read(start_lba * 512u, sector, MSC_SECTOR_SIZE)) {
            continue;
        }
        if (raw_fat_parse_bpb(fat, start_lba, sector)) {
            return 1;
        }
    }
    return 0;
}

static uint32_t raw_fat_cluster_lba(const raw_fat_volume_t *fat, uint32_t cluster) {
    return fat->data_lba + (cluster - 2u) * fat->sectors_per_cluster;
}

static uint32_t raw_fat_decode_entry(uint8_t type, uint32_t cluster, const uint8_t *entry) {
    if (type == FAT_TYPE_32) {
        return le32_at(entry) & 0x0FFFFFFFu;
    }
    uint16_t pair = (uint16_t)entry[0] | ((uint16_t)entry[1] << 8);
    if (type == FAT_TYPE_16) {
        return pair;
    }
    return (cluster & 1u) ? (uint32_t)(pair >> 4) : (uint32_t)(pair & 0x0FFFu);
}

static uint8_t raw_fat_next_cluster(const raw_fat_volume_t *fat, uint32_t cluster, uint32_t *next) {
    uint32_t fat_offset;
    uint32_t byte_addr;
    uint8_t entry[4];

    if (!fat || !fat->valid || !next || cluster < 2u) {
        return 0;
    }
    if (fat->type == FAT_TYPE_12) {
        fat_offset = cluster + (cluster / 2u);
    } else {
        fat_offset = fat->type == FAT_TYPE_32 ? cluster * 4u : cluster * 2u;
    }
    byte_addr = (fat->fat_lba * (uint32_t)fat->bytes_per_sector) + fat_offset;
    if (!raw_fat_read_bytes(fat, byte_addr, entry, fat->type == FAT_TYPE_32 ? 4u : 2u)) {
        return 0;
    }
    *next = raw_fat_decode_entry(fat->type, cluster, entry);
    return 1;
}

static uint8_t raw_fat_cluster_is_eoc(const raw_fat_volume_t *fat, uint32_t cluster) {
    if (fat->type == FAT_TYPE_32) {
        return cluster >= 0x0FFFFFF8u;
    }
    if (fat->type == FAT_TYPE_16) {
        return cluster >= 0xFFF8u;
    }
    return cluster >= 0x0FF8u;
}

static uint8_t raw_fat_entry_has_f2c23t_lfn(const uint8_t *entry) {
    uint8_t matched = 0;
    return lfn_entry_has_f2c23t(entry, &matched);
}

static uint32_t raw_fat_entry_cluster(const raw_fat_volume_t *fat, const uint8_t *entry) {
    uint32_t high = fat->type == FAT_TYPE_32 ? le16_at(entry + 20) & 0x0FFFu : 0u;
    return (high << 16) | le16_at(entry + 26);
}

static uint8_t raw_fat_scan_dir_sector(const raw_fat_volume_t *fat,
                                       uint32_t dir_lba,
                                       raw_fat_file_t *file,
                                       uint8_t *lfn_has_name) {
    uint8_t *sector = msc_root_shadow;

    if (!raw_fat_read_sector(fat, dir_lba, sector)) {
        return 0;
    }

    for (uint16_t off = 0; off + 32u <= fat->bytes_per_sector; off = (uint16_t)(off + 32u)) {
        uint8_t *entry = &sector[off];
        uint8_t attr = entry[11];
        uint32_t size;
        uint32_t cluster;

        if (entry[0] == 0x00u) {
            return 2;
        }
        if (entry[0] == 0xE5u) {
            *lfn_has_name = 0;
            continue;
        }
        if (attr == 0x0Fu) {
            if (raw_fat_entry_has_f2c23t_lfn(entry)) {
                *lfn_has_name = 1;
            }
            continue;
        }
        if ((attr & 0x18u) || !root_entry_ext_is_bin(entry)) {
            *lfn_has_name = 0;
            continue;
        }
        if (!root_entry_name_has_f2c23t(entry) && !*lfn_has_name) {
            *lfn_has_name = 0;
            continue;
        }
        size = le32_at(&entry[28]);
        if (size < 8192u) {
            *lfn_has_name = 0;
            continue;
        }
        cluster = raw_fat_entry_cluster(fat, entry);
        if (cluster < 2u) {
            *lfn_has_name = 0;
            continue;
        }
        file->first_cluster = cluster;
        file->size = size;
        buf_copy(file->short_name, entry, sizeof(file->short_name));
        file->dir_byte_addr = dir_lba * (uint32_t)fat->bytes_per_sector + off;
        return 1;
    }
    return 0;
}

static uint8_t raw_fat_find_update_file(const raw_fat_volume_t *fat, raw_fat_file_t *file) {
    uint8_t lfn_has_name = 0;

    if (fat->type == FAT_TYPE_32) {
        uint32_t cluster = fat->root_cluster;
        uint16_t guard = 0;

        while (cluster >= 2u && !raw_fat_cluster_is_eoc(fat, cluster) && guard++ < 4096u) {
            uint32_t lba = raw_fat_cluster_lba(fat, cluster);
            for (uint8_t i = 0; i < fat->sectors_per_cluster; ++i) {
                uint8_t res = raw_fat_scan_dir_sector(fat, lba + i, file, &lfn_has_name);
                if (res == 1u) {
                    return 1;
                }
                if (res == 2u) {
                    return 0;
                }
            }
            if (!raw_fat_next_cluster(fat, cluster, &cluster)) {
                return 0;
            }
        }
        return 0;
    }

    for (uint32_t i = 0; i < fat->root_dir_sectors; ++i) {
        uint8_t res = raw_fat_scan_dir_sector(fat, fat->root_lba + i, file, &lfn_has_name);
        if (res == 1u) {
            return 1;
        }
        if (res == 2u) {
            return 0;
        }
    }
    return 0;
}

static uint8_t raw_fat_backup_stock_logo(const void *storage);

static uint8_t raw_fat_stage_update_file(const raw_fat_volume_t *fat, const raw_fat_file_t *file) {
    uint8_t *sector = msc_root_shadow;
    uint32_t cluster = file->first_cluster;
    uint32_t remaining = file->size;
    uint32_t offset = 0;
    uint16_t guard = 0;
    fw_update_status_t status;

    fw_update_clear();
    if (!fw_update_note_file(RAW_UPDATE_STAGE_BASE_LBA, file->size, raw_fat_backup_stock_logo, fat)) return 0;
    while (remaining && cluster >= 2u && !raw_fat_cluster_is_eoc(fat, cluster) && guard++ < 4096u) {
        uint32_t lba = raw_fat_cluster_lba(fat, cluster);
        for (uint8_t i = 0; i < fat->sectors_per_cluster && remaining; ++i) {
            uint16_t chunk = remaining > fat->bytes_per_sector ? fat->bytes_per_sector : (uint16_t)remaining;
            if (!raw_fat_read_sector(fat, lba + i, sector)) {
                return 0;
            }
            fw_update_usb_data(RAW_UPDATE_STAGE_BASE_LBA + offset / 512u,
                               (uint16_t)(offset & 511u),
                               sector,
                               chunk);
            fw_update_status(&status);
            if (status.state == FW_UPDATE_STATE_ERROR) {
                return 0;
            }
            offset += chunk;
            remaining -= chunk;
        }
        if (remaining && !raw_fat_next_cluster(fat, cluster, &cluster)) {
            return 0;
        }
    }

    fw_update_status(&status);
    return status.state == FW_UPDATE_STATE_READY && !remaining;
}

static uint8_t raw_storage_write_bytes(uint32_t byte_addr, const uint8_t *src, uint16_t len) {
    while (len) {
        uint32_t sector_addr = byte_addr & ~(uint32_t)(MSC_SECTOR_SIZE - 1u);
        uint16_t off = (uint16_t)(byte_addr - sector_addr);
        uint16_t chunk = min_u16(len, (uint16_t)(MSC_SECTOR_SIZE - off));

        if (!raw_write_flush()) {
            return 0;
        }
        if (!off && chunk == MSC_SECTOR_SIZE) {
            if (!w25q_write_sector(sector_addr, src)) {
                return 0;
            }
        } else {
            if (!w25q_read(sector_addr, raw_write_sector, MSC_SECTOR_SIZE)) {
                return 0;
            }
            buf_copy(&raw_write_sector[off], src, chunk);
            if (!w25q_write_sector(sector_addr, raw_write_sector)) {
                return 0;
            }
            raw_write_loaded = 0;
            raw_write_dirty = 0;
        }
        byte_addr += chunk;
        src += chunk;
        len = (uint16_t)(len - chunk);
    }
    return 1;
}

static uint32_t raw_fat_cluster_count(const raw_fat_volume_t *fat) {
    uint32_t data_relative_lba;

    if (!fat || !fat->valid || fat->data_lba < fat->part_lba ||
        !fat->sectors_per_cluster) {
        return 0;
    }
    data_relative_lba = fat->data_lba - fat->part_lba;
    if (data_relative_lba >= fat->total_sectors) {
        return 0;
    }
    return (fat->total_sectors - data_relative_lba) / fat->sectors_per_cluster;
}

static uint8_t raw_fat_write_entry_copy(const raw_fat_volume_t *fat,
                                        uint8_t copy,
                                        uint32_t cluster,
                                        uint32_t value) {
    uint32_t fat_offset;
    uint32_t byte_addr;
    uint8_t entry[4];

    if (!fat || !fat->valid || copy >= fat->fat_count || cluster < 2u) {
        return 0;
    }

    if (fat->type == FAT_TYPE_12) {
        fat_offset = cluster + (cluster / 2u);
    } else {
        fat_offset = fat->type == FAT_TYPE_32 ? cluster * 4u : cluster * 2u;
    }
    byte_addr = ((fat->fat_lba + (uint32_t)copy * fat->sectors_per_fat) *
                 (uint32_t)fat->bytes_per_sector) + fat_offset;

    if (fat->type == FAT_TYPE_32) {
        if (!raw_fat_read_bytes(fat, byte_addr, entry, 4)) {
            return 0;
        }
        value = (le32_at(entry) & 0xF0000000u) | (value & 0x0FFFFFFFu);
        put_le32(entry, value);
        return raw_storage_write_bytes(byte_addr, entry, 4);
    }
    if (fat->type == FAT_TYPE_12) {
        uint16_t pair;

        if (!raw_fat_read_bytes(fat, byte_addr, entry, 2)) {
            return 0;
        }
        pair = (uint16_t)entry[0] | ((uint16_t)entry[1] << 8);
        if (cluster & 1u) {
            pair = (uint16_t)((pair & 0x000Fu) | ((value & 0x0FFFu) << 4));
        } else {
            pair = (uint16_t)((pair & 0xF000u) | (value & 0x0FFFu));
        }
        put_le16(entry, pair);
        return raw_storage_write_bytes(byte_addr, entry, 2);
    }

    put_le16(entry, (uint16_t)value);
    return raw_storage_write_bytes(byte_addr, entry, 2);
}

static uint8_t raw_fat_find_free_clusters(const raw_fat_volume_t *fat, uint16_t needed) {
    uint32_t last_cluster = raw_fat_cluster_count(fat) + 1u;
    uint16_t found = 0;

    if (!needed || needed > SCREENSHOT_CLUSTER_COUNT) {
        return 0;
    }
    for (uint32_t cluster = 2; cluster <= last_cluster && found < needed; ++cluster) {
        uint32_t value;
        if (!raw_fat_next_cluster(fat, cluster, &value)) {
            return 0;
        }
        if (!value) {
            raw_screenshot_clusters[found++] = cluster;
        }
    }
    return found == needed;
}

static uint32_t raw_fat_entry_offset(const raw_fat_volume_t *fat, uint32_t cluster) {
    return fat->type == FAT_TYPE_12 ? cluster + (cluster / 2u) :
        (fat->type == FAT_TYPE_32 ? cluster * 4u : cluster * 2u);
}

static uint8_t raw_fat_patch_entry_in_sector(const raw_fat_volume_t *fat,
                                             uint16_t off,
                                             uint32_t cluster,
                                             uint32_t value) {
    if (fat->type == FAT_TYPE_32) {
        uint32_t old_value = le32_at(&raw_write_sector[off]);
        put_le32(&raw_write_sector[off],
                 (old_value & 0xF0000000u) | (value & 0x0FFFFFFFu));
        return 1;
    }
    if (fat->type == FAT_TYPE_12) {
        uint16_t pair = (uint16_t)raw_write_sector[off] |
            ((uint16_t)raw_write_sector[off + 1u] << 8);
        if (cluster & 1u) {
            pair = (uint16_t)((pair & 0x000Fu) | ((value & 0x0FFFu) << 4));
        } else {
            pair = (uint16_t)((pair & 0xF000u) | (value & 0x0FFFu));
        }
        put_le16(&raw_write_sector[off], pair);
        return 1;
    }
    put_le16(&raw_write_sector[off], (uint16_t)value);
    return 1;
}

static uint8_t raw_fat_write_cluster_range(const raw_fat_volume_t *fat,
                                           uint16_t start, uint16_t count, uint8_t release) {
    uint32_t eoc = fat->type == FAT_TYPE_32 ? 0x0FFFFFFFu :
        (fat->type == FAT_TYPE_16 ? 0xFFFFu : 0x0FFFu);
    uint16_t entry_width = fat->type == FAT_TYPE_32 ? 4u : 2u;

    if (!raw_write_flush()) {
        return 0;
    }

    for (uint8_t copy = 0; copy < fat->fat_count; ++copy) {
        uint32_t loaded_sector = 0xFFFFFFFFu;
        uint8_t loaded = 0;
        uint8_t dirty = 0;

        for (uint16_t i = 0; i < count; ++i) {
            uint32_t cluster = raw_screenshot_clusters[start + i];
            uint32_t next = release ? 0 :
                ((i + 1u) < count ? raw_screenshot_clusters[start + i + 1u] : eoc);
            uint32_t byte_addr =
                ((fat->fat_lba + (uint32_t)copy * fat->sectors_per_fat) *
                 (uint32_t)fat->bytes_per_sector) + raw_fat_entry_offset(fat, cluster);
            uint32_t sector_addr = byte_addr & ~(uint32_t)(MSC_SECTOR_SIZE - 1u);
            uint16_t off = (uint16_t)(byte_addr - sector_addr);

            if (off + entry_width > MSC_SECTOR_SIZE) {
                if (dirty && !w25q_write_sector(loaded_sector, raw_write_sector)) {
                    return 0;
                }
                loaded = 0;
                dirty = 0;
                if (!raw_fat_write_entry_copy(fat, copy, cluster, next)) {
                    return 0;
                }
                continue;
            }

            if (!loaded || loaded_sector != sector_addr) {
                if (dirty && !w25q_write_sector(loaded_sector, raw_write_sector)) {
                    return 0;
                }
                if (!w25q_read(sector_addr, raw_write_sector, MSC_SECTOR_SIZE)) {
                    return 0;
                }
                loaded_sector = sector_addr;
                loaded = 1;
                dirty = 0;
            }

            if (!raw_fat_patch_entry_in_sector(fat, off, cluster, next)) {
                return 0;
            }
            dirty = 1;
        }

        if (dirty && !w25q_write_sector(loaded_sector, raw_write_sector)) {
            return 0;
        }
    }

    raw_write_loaded = 0;
    raw_write_dirty = 0;

    return 1;
}

static uint8_t raw_fat_link_clusters(const raw_fat_volume_t *fat, uint16_t count) {
    return raw_fat_write_cluster_range(fat, 0, count, 0);
}

static void raw_screenshot_name(uint8_t *name, uint16_t index) {
    name[0] = 'I';
    name[1] = 'M';
    name[2] = 'G';
    name[3] = '_';
    name[4] = (uint8_t)('0' + (index / 10u) % 10u);
    name[5] = (uint8_t)('0' + index % 10u);
    name[6] = ' ';
    name[7] = ' ';
    name[8] = 'B';
    name[9] = 'M';
    name[10] = 'P';
}

static uint8_t raw_screenshot_entry_index(const uint8_t *entry, uint16_t *index) {
    if (entry[0] == 0x00u || entry[0] == 0xE5u || entry[11] == 0x0Fu ||
        (entry[11] & 0x18u) ||
        entry[0] != 'I' || entry[1] != 'M' || entry[2] != 'G' || entry[3] != '_' ||
        entry[4] < '0' || entry[4] > '9' || entry[5] < '0' || entry[5] > '9' ||
        entry[6] != ' ' || entry[7] != ' ' ||
        entry[8] != 'B' || entry[9] != 'M' || entry[10] != 'P') {
        return 0;
    }
    *index = (uint16_t)((uint16_t)(entry[4] - '0') * 10u +
                        (uint16_t)(entry[5] - '0'));
    return 1;
}

static uint8_t raw_fat_scan_screenshot_dir_sector(const raw_fat_volume_t *fat,
                                                  uint32_t dir_lba,
                                                  uint32_t *free_byte_addr,
                                                  uint8_t *have_free,
                                                  uint8_t *used) {
    uint8_t *sector = msc_root_shadow;

    if (!raw_fat_read_sector(fat, dir_lba, sector)) {
        return 0;
    }
    for (uint16_t off = 0; off + 32u <= fat->bytes_per_sector; off = (uint16_t)(off + 32u)) {
        uint8_t *entry = &sector[off];
        uint16_t index;

        if (entry[0] == 0x00u || entry[0] == 0xE5u) {
            if (!*have_free) {
                *have_free = 1;
                *free_byte_addr = dir_lba * (uint32_t)fat->bytes_per_sector + off;
            }
            if (entry[0] == 0x00u) {
                return 2;
            }
            continue;
        }
        if (raw_screenshot_entry_index(entry, &index)) {
            used[index / 8u] |= (uint8_t)(1u << (index % 8u));
        }
    }
    return 1;
}

static uint16_t raw_screenshot_next_index(const uint8_t *used) {
    uint16_t index = 99u;

    while (index && !(used[index / 8u] & (1u << (index % 8u)))) {
        --index;
    }
    if (index < 99u) {
        return (uint16_t)(index + 1u);
    }
    // IMG_99 exists: reuse the lowest free number instead of duplicating one.
    for (index = 1u; index < 99u; ++index) {
        if (!(used[index / 8u] & (1u << (index % 8u)))) {
            return index;
        }
    }
    return 0;
}

static uint8_t raw_fat_find_screenshot_dir_entry(const raw_fat_volume_t *fat,
                                                 uint32_t *dir_byte_addr,
                                                 uint16_t *next_index) {
    uint8_t have_free = 0;
    uint8_t used[13];

    buf_zero(used, sizeof(used));
    if (fat->type == FAT_TYPE_32) {
        uint32_t cluster = fat->root_cluster;
        uint16_t guard = 0;

        while (cluster >= 2u && !raw_fat_cluster_is_eoc(fat, cluster) && guard++ < 4096u) {
            uint32_t lba = raw_fat_cluster_lba(fat, cluster);
            for (uint8_t i = 0; i < fat->sectors_per_cluster; ++i) {
                uint8_t res = raw_fat_scan_screenshot_dir_sector(
                    fat, lba + i, dir_byte_addr, &have_free, used);
                if (!res) {
                    return 0;
                }
                if (res == 2u) {
                    *next_index = raw_screenshot_next_index(used);
                    return have_free && *next_index;
                }
            }
            if (!raw_fat_next_cluster(fat, cluster, &cluster)) {
                return 0;
            }
        }
    } else {
        for (uint32_t i = 0; i < fat->root_dir_sectors; ++i) {
            uint8_t res = raw_fat_scan_screenshot_dir_sector(
                fat, fat->root_lba + i, dir_byte_addr, &have_free, used);
            if (!res) {
                return 0;
            }
            if (res == 2u) {
                break;
            }
        }
    }

    *next_index = raw_screenshot_next_index(used);
    return have_free && *next_index;
}

static uint8_t raw_fat_write_screenshot_chain(const raw_fat_volume_t *fat,
                                              uint32_t first_cluster) {
    uint8_t *sector = msc_root_shadow;
    uint32_t remaining = SCREENSHOT_FILE_SIZE;
    uint32_t file_offset = 0;
    uint32_t cluster = first_cluster;
    uint16_t guard = 0;

    while (remaining && cluster >= 2u && !raw_fat_cluster_is_eoc(fat, cluster) && guard++ < 4096u) {
        uint32_t lba = raw_fat_cluster_lba(fat, cluster);
        for (uint8_t s = 0; s < fat->sectors_per_cluster; ++s) {
            uint16_t chunk = remaining > fat->bytes_per_sector ?
                fat->bytes_per_sector : (uint16_t)remaining;

            buf_zero(sector, fat->bytes_per_sector);
            if (chunk) {
                if (!screenshot_render_current(file_offset, sector, chunk)) {
                    return 0;
                }
                file_offset += chunk;
                remaining -= chunk;
            }
            if (!raw_storage_write_bytes((lba + s) * (uint32_t)fat->bytes_per_sector,
                                         sector,
                                         fat->bytes_per_sector)) {
                return 0;
            }
            if (!remaining) {
                break;
            }
        }
        if (remaining && !raw_fat_next_cluster(fat, cluster, &cluster)) {
            return 0;
        }
    }
    return !remaining;
}

static uint8_t raw_fat_write_screenshot_entry(const raw_fat_volume_t *fat,
                                              uint32_t dir_byte_addr,
                                              uint16_t index) {
    uint8_t entry[32];
    uint32_t first_cluster = raw_screenshot_clusters[0];

    (void)fat;
    buf_zero(entry, sizeof(entry));
    raw_screenshot_name(entry, index);
    entry[11] = 0x20;
    entry[12] = 0x18;
    put_le16(&entry[20], (uint16_t)(first_cluster >> 16));
    put_le16(&entry[26], (uint16_t)first_cluster);
    put_le32(&entry[28], SCREENSHOT_FILE_SIZE);
    return raw_storage_write_bytes(dir_byte_addr, entry, sizeof(entry));
}

static screenshot_save_t raw_fat_save_latest_screenshot(void) {
    raw_fat_volume_t fat;
    uint32_t dir_byte_addr = 0;
    uint32_t cluster_bytes;
    uint16_t cluster_count;
    uint16_t file_index = 0;

    if (!raw_fat_mount(&fat) || fat.bytes_per_sector > MSC_SECTOR_SIZE) {
        return SCREENSHOT_SAVE_NO_VOLUME;
    }

    cluster_bytes = (uint32_t)fat.bytes_per_sector * fat.sectors_per_cluster;
    if (!cluster_bytes) {
        return SCREENSHOT_SAVE_NO_VOLUME;
    }
    cluster_count = (uint16_t)((SCREENSHOT_FILE_SIZE + cluster_bytes - 1u) / cluster_bytes);
    if (!cluster_count || cluster_count > SCREENSHOT_CLUSTER_COUNT) {
        return SCREENSHOT_SAVE_NO_VOLUME;
    }
    // Tell the two kinds of "full" apart. A drive with no free cluster left
    // and a root directory with no free slot both stop the save dead, and
    // both used to reach the screen as the same bare error.
    if (!raw_fat_find_screenshot_dir_entry(&fat, &dir_byte_addr, &file_index)) {
        return SCREENSHOT_SAVE_NO_SLOT;
    }
    if (!raw_fat_find_free_clusters(&fat, cluster_count)) {
        return SCREENSHOT_SAVE_FULL;
    }

    if (!raw_fat_link_clusters(&fat, cluster_count) ||
        !raw_fat_write_screenshot_chain(&fat, raw_screenshot_clusters[0]) ||
        !raw_fat_write_screenshot_entry(&fat, dir_byte_addr, file_index)) {
        return SCREENSHOT_SAVE_ERROR;
    }
    // Briefly report "medium not present" (0x02/0x3A) then "medium changed"
    // (0x06/0x28) so Windows fastfat.sys flushes its cached root directory
    // and shows the new screenshot without unplugging USB or dropping CDC.
    if (usb_configured) msc_unit_attention = MSC_MEDIA_REFRESH;
    return SCREENSHOT_SAVE_OK;
}

uint8_t usb_msc_storage_begin(void) {
    if (raw_flush_pending || w25q_write_sector_busy() || msc_out_pending) {
        return 0;
    }
    if (!usb_ready) {
        return 1;
    }
    // Keep the USB IRQ off the flash and the shared sector buffer.
    REG32(0xE000E180u) = 1u << 20;
    // Retry later instead of splitting a SCSI transfer.
    if (msc_state != MSC_IDLE) {
        REG32(NVIC_ISER0) = 1u << 20;
        return 0;
    }
    return 1;
}

void usb_msc_storage_end(void) {
    if (usb_ready) {
        REG32(NVIC_ISER0) = 1u << 20;
    }
}

screenshot_save_t usb_msc_save_screenshot(void) {
    screenshot_save_t result;

    if (raw_update_scan_pending || msc_update_candidate || !usb_msc_storage_begin()) {
        return SCREENSHOT_SAVE_BUSY;
    }
    result = raw_fat_save_latest_screenshot();
    usb_msc_storage_end();
    return result;
}

uint8_t usb_msc_store_screenshot(void) {
    return usb_msc_save_screenshot() == SCREENSHOT_SAVE_OK ? 1u : 0u;
}

// Read each FAT sector once instead of issuing an SPI read per cluster.
static uint8_t raw_fat_geometry_valid(const raw_fat_volume_t *fat) {
    uint32_t sectors = w25q_capacity_bytes() / fat->bytes_per_sector;
    if (fat->part_lba >= sectors || fat->total_sectors > sectors - fat->part_lba ||
        fat->fat_lba < fat->part_lba || fat->fat_lba >= fat->data_lba ||
        fat->data_lba > fat->part_lba + fat->total_sectors ||
        fat->sectors_per_fat > (fat->data_lba - fat->fat_lba) / fat->fat_count) return 0;
    uint32_t count = raw_fat_cluster_count(fat);
    uint32_t end = raw_fat_entry_offset(fat, count + 1u) + (fat->type == FAT_TYPE_32 ? 4u : 2u);
    return count && end <= fat->sectors_per_fat * fat->bytes_per_sector;
}

uint8_t usb_msc_storage_free_kb(uint32_t *free_kb, uint32_t *total_kb) {
    raw_fat_volume_t fat;
    uint32_t last_cluster;
    uint32_t cluster_bytes;
    uint32_t free_clusters = 0;
    uint32_t total_clusters;
    uint32_t loaded_sector = UINT32_MAX;

    if (!usb_msc_storage_begin()) {
        return 0;
    }
    if (!raw_fat_mount(&fat) || fat.bytes_per_sector > MSC_SECTOR_SIZE) {
        usb_msc_storage_end();
        return 0;
    }
    if (!raw_fat_geometry_valid(&fat)) {
        usb_msc_storage_end();
        return 0;
    }
    total_clusters = raw_fat_cluster_count(&fat);
    cluster_bytes = (uint32_t)fat.bytes_per_sector * fat.sectors_per_cluster;
    last_cluster = total_clusters + 1u;
    uint16_t entry_width = fat.type == FAT_TYPE_32 ? 4u : 2u;
    for (uint32_t cluster = 2; cluster <= last_cluster; ++cluster) {
        uint32_t offset = raw_fat_entry_offset(&fat, cluster);
        uint32_t sector = fat.fat_lba + offset / fat.bytes_per_sector;
        uint16_t off = (uint16_t)(offset % fat.bytes_per_sector);
        uint32_t value;
        if (off + entry_width > fat.bytes_per_sector) {
            if (!raw_fat_next_cluster(&fat, cluster, &value)) {
                usb_msc_storage_end();
                return 0;
            }
        } else {
            if (sector != loaded_sector) {
                if (!raw_fat_read_sector(&fat, sector, msc_root_shadow)) {
                    usb_msc_storage_end();
                    return 0;
                }
                loaded_sector = sector;
            }
            value = raw_fat_decode_entry(fat.type, cluster, msc_root_shadow + off);
        }
        if (!value) {
            ++free_clusters;
        }
    }
    usb_msc_storage_end();
    if (free_kb) {
        *free_kb = (free_clusters * cluster_bytes) / 1024u;
    }
    if (total_kb) {
        *total_kb = (total_clusters * cluster_bytes) / 1024u;
    }
    return 1;
}

static uint8_t buf_equal(const uint8_t *a, const uint8_t *b, uint16_t len) {
    while (len--) {
        if (*a++ != *b++) {
            return 0;
        }
    }
    return 1;
}

static uint8_t raw_fat_replace_backup(const raw_fat_volume_t *fat, uint32_t addr,
                                     const uint8_t *entry) {
    uint32_t cluster = (uint32_t)entry[26] | ((uint32_t)entry[27] << 8);
    uint32_t last = raw_fat_cluster_count(fat) + 1u;
    uint16_t count = 0;
    const uint8_t deleted = 0xE5u;
    if (entry[11] & 0x18u) {
        return 0;
    }
    if (fat->type == FAT_TYPE_32) {
        cluster |= (uint32_t)entry[20] << 16 | (uint32_t)entry[21] << 24;
    }
    while (cluster && !raw_fat_cluster_is_eoc(fat, cluster)) {
        if (cluster < 2u || cluster > last || count == SCREENSHOT_CLUSTER_COUNT) {
            return 0;
        }
        raw_screenshot_clusters[count++] = cluster;
        if (!raw_fat_next_cluster(fat, cluster, &cluster) || !cluster) {
            return 0;
        }
    }
    return raw_storage_write_bytes(addr, &deleted, 1) &&
        (!count || raw_fat_write_cluster_range(fat, 0, count, 1));
}

static boot_export_result_t raw_fat_export_dir_sector(const raw_fat_volume_t *fat,
                                                      uint32_t lba, uint32_t slots[2],
                                                      uint8_t original[2], uint32_t *new_end,
                                                      uint8_t *count, uint8_t *end) {
    if (!raw_fat_read_sector(fat, lba, msc_root_shadow)) {
        return BOOT_EXPORT_STORAGE_ERROR;
    }
    for (uint16_t off = 0; off < fat->bytes_per_sector; off += 32u) {
        const uint8_t *entry = msc_root_shadow + off;
        uint8_t first = entry[0];
        if (*end && *count == 2u) {
            *new_end = lba * (uint32_t)fat->bytes_per_sector + off;
            return BOOT_EXPORT_OK;
        }
        if (!*end && first != 0 && first != 0xE5u && entry[11] != 0x0Fu &&
            (buf_equal(entry, (const uint8_t *)BOOTLOADER_FAT_NAME, 11) ||
             buf_equal(entry, (const uint8_t *)BOOTLOADER_FAT_INFO_NAME, 11))) {
            if (!raw_fat_replace_backup(fat, lba * (uint32_t)fat->bytes_per_sector + off, entry)) {
                return BOOT_EXPORT_STORAGE_ERROR;
            }
            first = 0xE5u;
        }
        if (first == 0x00u || first == 0xE5u || *end) {
            if (first == 0x00u) {
                *end = 1;
            }
            if (*count < 2u) {
                original[*count] = *end ? 0 : first;
                slots[(*count)++] = lba * (uint32_t)fat->bytes_per_sector + off;
            }
        }
    }
    return BOOT_EXPORT_OK;
}

static boot_export_result_t raw_fat_export_dir_slots(const raw_fat_volume_t *fat,
                                                     uint32_t slots[2], uint8_t original[2],
                                                     uint32_t *new_end) {
    uint8_t count = 0;
    uint8_t end = 0;
    uint32_t cluster = fat->root_cluster;
    uint32_t sector = 0;
    uint32_t guard = 0;
    while (fat->type == FAT_TYPE_32 ?
           (cluster >= 2u && !raw_fat_cluster_is_eoc(fat, cluster) && guard++ < 4096u) :
           sector < fat->root_dir_sectors) {
        uint32_t lba = fat->type == FAT_TYPE_32 ? raw_fat_cluster_lba(fat, cluster) :
            fat->root_lba + sector;
        uint8_t sectors = fat->type == FAT_TYPE_32 ? fat->sectors_per_cluster : 1u;
        for (uint8_t i = 0; i < sectors; ++i) {
            boot_export_result_t result = raw_fat_export_dir_sector(fat, lba + i, slots,
                                                                   original, new_end, &count, &end);
            if (result != BOOT_EXPORT_OK) {
                return result;
            }
            if (*new_end) {
                return BOOT_EXPORT_OK;
            }
        }
        ++sector;
        if (fat->type == FAT_TYPE_32 && !raw_fat_next_cluster(fat, cluster, &cluster)) {
            return BOOT_EXPORT_STORAGE_ERROR;
        }
    }
    return count == 2u ? BOOT_EXPORT_OK : BOOT_EXPORT_NO_SPACE;
}

static boot_export_result_t raw_fat_export_data(const raw_fat_volume_t *fat,
                                               uint16_t start, const uint8_t *data,
                                               uint32_t size, boot_export_progress_fn_t progress) {
    uint32_t offset = 0;
    uint16_t index = start;
    while (offset < size) {
        uint32_t lba = raw_fat_cluster_lba(fat, raw_screenshot_clusters[index++]);
        for (uint8_t s = 0; s < fat->sectors_per_cluster && offset < size; ++s) {
            // Compare as 32 bits: a remaining size that is a multiple of 64 KiB
            // would truncate to zero. The offset would then never advance and
            // the outer loop would keep taking the next raw_screenshot_clusters
            // entry, past its end, writing zero-filled sectors at arbitrary
            // volume addresses.
            uint32_t left = size - offset;
            uint16_t chunk = left < fat->bytes_per_sector ? (uint16_t)left : fat->bytes_per_sector;
            uint32_t addr = (lba + s) * (uint32_t)fat->bytes_per_sector;
            buf_zero(msc_root_shadow, fat->bytes_per_sector);
            buf_copy(msc_root_shadow, data + offset, chunk);
            if (!raw_storage_write_bytes(addr, msc_root_shadow, fat->bytes_per_sector)) {
                return BOOT_EXPORT_STORAGE_ERROR;
            }
            raw_write_loaded = 0;
            if (!w25q_read(addr, raw_write_sector, chunk) ||
                !buf_equal(raw_write_sector, data + offset, chunk)) {
                return BOOT_EXPORT_VERIFY_ERROR;
            }
            offset += chunk;
            if (progress) {
                progress((uint8_t)(offset * 90u / size));
            }
        }
    }
    return BOOT_EXPORT_OK;
}

static uint8_t raw_fat_export_entry(uint32_t addr, const char name[11],
                                   uint32_t cluster, uint32_t size) {
    uint8_t entry[32];
    uint8_t verify[32];
    buf_zero(entry, sizeof(entry));
    buf_copy(entry, (const uint8_t *)name, 11);
    entry[11] = 0x20;
    entry[12] = 0x18; // Lowercase short filename and extension.
    put_le16(entry + 20, (uint16_t)(cluster >> 16));
    put_le16(entry + 26, (uint16_t)cluster);
    put_le32(entry + 28, size);
    return raw_storage_write_bytes(addr, entry, sizeof(entry)) &&
        w25q_read(addr, verify, sizeof(verify)) && buf_equal(entry, verify, sizeof(entry));
}

static const char stock_logo_sfn[] = "LOGO2C23BMP";

static uint32_t stock_logo_bmp_size(const uint8_t *p) {
    uint32_t size = le32_at(p + 2), pixels = le32_at(p + 10), dib = le32_at(p + 14);
    uint32_t width = le32_at(p + 18), compression = le32_at(p + 30);
    int32_t height = (int32_t)le32_at(p + 22);
    if (le16_at(p) != 0x4d42u || size > STOCK_LOGO_MAX_BYTES || pixels > size ||
        pixels < 54u || dib < 40u || dib > pixels - 14u || (pixels & 1u) ||
        !width || width > 320u || !height || height < -240 || height > 240 ||
        le16_at(p + 26) != 1 || le16_at(p + 28) != 16) return 0;
    if (compression && (compression != 3u || pixels < 66u || le32_at(p + 54) != 0xf800u ||
        le32_at(p + 58) != 0x07e0u || le32_at(p + 62) != 0x001fu)) return 0;
    uint32_t rows = (uint32_t)(height < 0 ? -height : height);
    return ((width * 2u + 3u) & ~3u) * rows <= size - pixels ? size : 0;
}

typedef struct {
    uint32_t addr, next_end;
    uint8_t existing, original;
} logo_dir_slot_t;

// "logo2c23.bmp" fits in one VFAT entry even if the host chose another alias.
static uint8_t logo_lfn(const uint8_t *entry) {
    static const uint8_t offsets[] = {1,3,5,7,9,14,16,18,20,22,24,28,30};
    static const char name[] = "LOGO2C23.BMP";
    if (entry[0] != 0x41u) return 0;
    for (unsigned i = 0; i < sizeof(name); ++i) {
        uint16_t ch = le16_at(entry + offsets[i]);
        if (ch > 127u || ascii_upper((uint8_t)ch) != (uint8_t)name[i]) return 0;
    }
    return 1;
}

static uint8_t raw_fat_logo_slot(const raw_fat_volume_t *fat, logo_dir_slot_t *slot) {
    uint32_t cluster = fat->root_cluster, count = raw_fat_cluster_count(fat);
    uint8_t end = 0;
    int16_t logo_lfn_checksum = -1;
    *slot = (logo_dir_slot_t){0};
    for (uint32_t block = 0; ; ++block) {
        uint32_t lba = fat->root_lba, sectors = fat->root_dir_sectors;
        if (fat->type == FAT_TYPE_32) {
            if (raw_fat_cluster_is_eoc(fat, cluster)) break;
            if (block >= count || cluster < 2 || cluster - 2u >= count) return 0;
            lba = raw_fat_cluster_lba(fat, cluster);
            sectors = fat->sectors_per_cluster;
        }
        for (uint32_t s = 0; s < sectors; ++s) {
            if (!raw_fat_read_sector(fat, lba + s, msc_root_shadow)) return 0;
            for (unsigned off = 0; off < fat->bytes_per_sector; off += 32) {
                const uint8_t *e = msc_root_shadow + off;
                uint32_t addr = (lba + s) * fat->bytes_per_sector + off;
                if (end) { slot->next_end = addr; return 1; }
                if (!e[0] || e[0] == 0xe5u) {
                    if (!e[0] && slot->addr) return 1;
                    if (!slot->addr) { slot->addr = addr; slot->original = e[0]; }
                    end = !e[0];
                    logo_lfn_checksum = -1;
                } else if (e[11] == 0x0fu) {
                    logo_lfn_checksum = logo_lfn(e) ? e[13] : -1;
                } else {
                    unsigned n = 0;
                    while (n < 11u && ascii_upper(e[n]) == (uint8_t)stock_logo_sfn[n]) ++n;
                    uint8_t sum = 0;
                    if (logo_lfn_checksum >= 0) {
                        for (unsigned j = 0; j < 11u; ++j)
                            sum = (uint8_t)(((sum & 1u) << 7) + (sum >> 1) + e[j]);
                    }
                    if (n == 11u || logo_lfn_checksum == sum) {
                        if (e[11] & 0x18u) return 0;
                        slot->addr = addr;
                        slot->existing = 1;
                        return 1;
                    }
                    logo_lfn_checksum = -1;
                }
            }
        }
        if (fat->type != FAT_TYPE_32) break;
        if (!raw_fat_next_cluster(fat, cluster, &cluster)) return 0;
    }
    return slot->addr != 0;
}

static uint8_t raw_fat_verify_logo(const raw_fat_volume_t *fat, uint32_t cluster,
                                   const uint8_t *src, uint32_t size) {
    uint32_t count = raw_fat_cluster_count(fat);
    while (size) {
        if (cluster < 2u || cluster - 2u >= count) return 0;
        uint32_t lba = raw_fat_cluster_lba(fat, cluster);
        for (unsigned i = 0; i < fat->sectors_per_cluster && size; ++i) {
            uint16_t n = size < fat->bytes_per_sector ? (uint16_t)size : fat->bytes_per_sector;
            if (!raw_fat_read_sector(fat, lba + i, msc_root_shadow) ||
                !buf_equal(src, msc_root_shadow, n)) return 0;
            src += n;
            size -= n;
        }
        if (!raw_fat_next_cluster(fat, cluster, &cluster)) return 0;
    }
    return raw_fat_cluster_is_eoc(fat, cluster);
}

static uint8_t raw_fat_backup_stock_logo(const void *storage) {
    const raw_fat_volume_t *fat = storage;
    logo_dir_slot_t slot;
    if (!raw_fat_geometry_valid(fat) || !raw_write_flush() || !raw_fat_logo_slot(fat, &slot))
        return 0;
    if (!slot.existing) {
        const uint8_t *src = fw_update_stock_logo();
        uint32_t size = stock_logo_bmp_size(src);
        if (!size) return 0;
        const uint8_t end = 0;
        uint32_t bytes = (uint32_t)fat->bytes_per_sector * fat->sectors_per_cluster;
        uint16_t n = (uint16_t)((size + bytes - 1u) / bytes);
        if (!raw_fat_find_free_clusters(fat, n) ||
            raw_fat_export_data(fat, 0, src, size, 0) != BOOT_EXPORT_OK ||
            (slot.next_end && !raw_storage_write_bytes(slot.next_end, &end, 1))) return 0;
        // Verify the on-disk chain and contents before publishing the name.
        // A retry trusts the existing filename, so an incomplete copy must
        // never appear under that name.
        if (!raw_fat_link_clusters(fat, n) ||
            !raw_fat_verify_logo(fat, raw_screenshot_clusters[0], src, size) ||
            !raw_fat_export_entry(slot.addr, stock_logo_sfn, raw_screenshot_clusters[0], size)) {
            if (raw_storage_write_bytes(slot.addr, &slot.original, 1))
                (void)raw_fat_write_cluster_range(fat, 0, n, 1);
            return 0;
        }
        msc_unit_attention = MSC_MEDIA_CHANGED;
    }
    logo_update_write_protect = 1;
    return 1;
}

static void raw_fat_export_rollback(const raw_fat_volume_t *fat, uint16_t count,
                                   const uint32_t slots[2], const uint8_t original[2]) {
    for (uint8_t i = 0; i < 2u; ++i) {
        (void)raw_storage_write_bytes(slots[i], original + i, 1);
    }
    (void)raw_fat_write_cluster_range(fat, 0, count, 1);
}

boot_export_result_t usb_msc_export_bootloader(const char *version,
                                               boot_export_progress_fn_t progress) {
    fw_update_status_t status;
    raw_fat_volume_t fat;
    uint32_t slots[2];
    uint32_t new_end = 0;
    uint8_t original[2];
    char info[192];
    uint16_t clusters;
    uint16_t info_size;
    uint8_t was_enabled = usb_ready;
    boot_export_result_t result;

    if (!bootloader_readable()) {
        return BOOT_EXPORT_PROTECTED;
    }
    const uint8_t *source = bootloader_source();
    if (!bootloader_vectors_valid(source)) {
        return BOOT_EXPORT_INVALID;
    }

    // Stop USB IRQ access before checking the shared FAT buffers and detaching.
    if (was_enabled) {
        REG32(0xE000E180u) = 1u << 20;
    }
    fw_update_status(&status);
    if (msc_state != MSC_IDLE || raw_write_failed || raw_update_scan_pending ||
        raw_update_streaming || msc_update_candidate ||
        (status.state != FW_UPDATE_STATE_IDLE && status.state != FW_UPDATE_STATE_ERROR)) {
        if (was_enabled) {
            REG32(NVIC_ISER0) = 1u << 20;
        }
        return BOOT_EXPORT_BUSY;
    }
    if (was_enabled) {
        REG32(USB_BASE + 0x40u) |= 2u;
        REG32(USB_BASE + 0x60u) |= 2u;
        usb_msc_set_enabled(0);
        delay_ms(100);
    }
    result = BOOT_EXPORT_STORAGE_ERROR;
    if (!raw_write_flush()) {
        goto done;
    }
    raw_write_loaded = 0;
    if (!raw_fat_mount(&fat)) {
        goto done;
    }
    result = raw_fat_export_dir_slots(&fat, slots, original, &new_end);
    if (result != BOOT_EXPORT_OK) {
        goto done;
    }
    clusters = (uint16_t)((BOOTLOADER_SIZE + fat.bytes_per_sector * fat.sectors_per_cluster - 1u) /
                          (fat.bytes_per_sector * fat.sectors_per_cluster));
    if (!raw_fat_find_free_clusters(&fat, (uint16_t)(clusters + 1u))) {
        result = BOOT_EXPORT_NO_SPACE;
        goto done;
    }
    if (progress) {
        progress(0);
    }
    info_size = bootloader_describe(info, sizeof(info), bootloader_crc32(source, BOOTLOADER_SIZE), version);
    if (!info_size) {
        result = BOOT_EXPORT_STORAGE_ERROR;
        goto done;
    }
    // Write and verify the data first; publish directory entries only at the end.
    result = raw_fat_export_data(&fat, 0, source, BOOTLOADER_SIZE, progress);
    if (result == BOOT_EXPORT_OK) {
        result = raw_fat_export_data(&fat, clusters, (const uint8_t *)info, info_size, 0);
    }
    if (result != BOOT_EXPORT_OK) {
        goto done;
    }
    const uint8_t zero = 0;
    if ((new_end && !raw_storage_write_bytes(new_end, &zero, 1)) ||
        !raw_fat_link_clusters(&fat, clusters) ||
        !raw_fat_write_cluster_range(&fat, clusters, 1, 0) ||
        !raw_fat_export_entry(slots[0], BOOTLOADER_FAT_NAME, raw_screenshot_clusters[0], BOOTLOADER_SIZE) ||
        !raw_fat_export_entry(slots[1], BOOTLOADER_FAT_INFO_NAME, raw_screenshot_clusters[clusters], info_size)) {
        raw_fat_export_rollback(&fat, (uint16_t)(clusters + 1u), slots, original);
        result = BOOT_EXPORT_STORAGE_ERROR;
        goto done;
    }
    if (progress) {
        progress(100);
    }
done:
    raw_write_loaded = 0;
    raw_write_dirty = 0;
    if (was_enabled) {
        usb_msc_set_enabled(1);
    }
    return result;
}

// Frees a chain in batches that fit the shared cluster list. Each batch's
// successor is read before the batch is freed; the guard stops on loops.
static uint8_t raw_fat_release_chain(const raw_fat_volume_t *fat, uint32_t cluster) {
    uint32_t last = raw_fat_cluster_count(fat) + 1u;
    uint32_t guard = 0;
    uint16_t count = 0;

    while (cluster >= 2u && !raw_fat_cluster_is_eoc(fat, cluster)) {
        if (cluster > last || ++guard > last) {
            return 0;
        }
        raw_screenshot_clusters[count++] = cluster;
        if (!raw_fat_next_cluster(fat, cluster, &cluster)) {
            return 0;
        }
        if (count == SCREENSHOT_CLUSTER_COUNT && !raw_fat_write_cluster_range(fat, 0, count, 1)) {
            return 0;
        }
        count %= SCREENSHOT_CLUSTER_COUNT;
    }
    return !count || raw_fat_write_cluster_range(fat, 0, count, 1);
}

// Marks the short entry at addr and its LFN entries in front of it deleted (ordinals 1, 2, ...
// up to 0x40, 20 at most, same checksum), within the directory region; writes changed sectors only.
static uint8_t raw_fat_mark_deleted(const raw_fat_volume_t *fat, uint32_t addr, uint8_t checksum) {
    uint32_t bps = fat->bytes_per_sector;
    uint32_t span = bps * fat->sectors_per_cluster;
    uint32_t floor = fat->type == FAT_TYPE_32 ?
        fat->data_lba * bps + (addr - fat->data_lba * bps) / span * span : fat->root_lba * bps;
    uint32_t loaded = UINT32_MAX;
    uint8_t done = 0, dirty = 0;

    for (uint8_t ordinal = 0; !done; ++ordinal, addr -= 32u) {
        uint32_t base = addr & ~(uint32_t)(MSC_SECTOR_SIZE - 1u);
        if (base != loaded) {
            if ((loaded != UINT32_MAX && !w25q_write_sector(loaded, raw_write_sector)) ||
                !w25q_read(base, raw_write_sector, MSC_SECTOR_SIZE)) {
                return 0;
            }
            loaded = base;
            dirty = 0;
        }
        uint8_t *entry = &raw_write_sector[addr - base];
        if (ordinal && (entry[11] != 0x0Fu || entry[13] != checksum ||
                        (entry[0] & 0xBFu) != ordinal)) {
            break;
        }
        done = (ordinal && (entry[0] & 0x40u)) || ordinal == 20u || addr < floor + 32u;
        entry[0] = 0xE5u;
        dirty = 1;
    }
    return !dirty || w25q_write_sector(loaded, raw_write_sector);
}

// Deleting only the short entry leaked the image's clusters and LFN entries on every update.
// The entry (still a .BIN?) is marked deleted before its chain is freed, so a failure leaves
// lost clusters at worst, never an entry pointing at free space.
static void raw_fat_delete_update_file(const raw_fat_file_t *file) {
    raw_fat_volume_t fat;
    uint8_t entry[32];
    uint8_t checksum = 0;

    if (!file->dir_byte_addr || !raw_write_flush() || !raw_fat_mount(&fat) ||
        !w25q_read(file->dir_byte_addr, entry, sizeof(entry)) || (entry[11] & 0x18u) ||
        !buf_equal(entry, file->short_name, sizeof(file->short_name)) ||
        raw_fat_entry_cluster(&fat, entry) != file->first_cluster || le32_at(entry + 28) != file->size) {
        return;
    }
    for (uint8_t i = 0; i < 11u; ++i) {
        checksum = (uint8_t)(((checksum & 1u) << 7) + (checksum >> 1) + entry[i]);
    }
    if (raw_fat_mark_deleted(&fat, file->dir_byte_addr, checksum)) {
        // Never follow a damaged tail into space not accounted for by this file.
        uint32_t cluster = file->first_cluster, last = raw_fat_cluster_count(&fat) + 1u;
        uint32_t count = 1u + (file->size - 1u) / (fat.bytes_per_sector * fat.sectors_per_cluster);
        if (count < last) {
            while (count && cluster >= 2u && cluster <= last &&
                   raw_fat_next_cluster(&fat, cluster, &cluster)) --count;
            if (!count && raw_fat_cluster_is_eoc(&fat, cluster)) {
                (void)raw_fat_release_chain(&fat, file->first_cluster);
            }
        }
    }
    raw_write_loaded = 0;
    raw_write_dirty = 0;
}

static void raw_fat_scan_and_stage_update(void) {
    raw_fat_volume_t fat;

    if (!raw_fat_mount(&fat)) {
        return;
    }
    if (!raw_fat_find_update_file(&fat, &staged_file)) {
        return;
    }

    msc_update_candidate = 1;
    raw_update_streaming = 1;
    if (!raw_fat_stage_update_file(&fat, &staged_file)) {
        fw_update_status_t status;
        fw_update_staging_failed();
        fw_update_status(&status);
        if (status.error != FW_UPDATE_ERR_LOGO_BACKUP) raw_fat_delete_update_file(&staged_file);
        logo_update_write_protect = 0;
        msc_update_candidate = 0;
    }
    raw_update_streaming = 0;
}

static uint8_t raw_write_prepare(uint32_t lba) {
    if (raw_write_loaded && raw_write_lba == lba) {
        return 1;
    }
    if (!raw_write_flush()) {
        raw_write_failed = 1;
        return 0;
    }
    if (!w25q_read(lba * (uint32_t)MSC_SECTOR_SIZE, raw_write_sector, MSC_SECTOR_SIZE)) {
        raw_write_loaded = 0;
        raw_write_failed = 1;
        return 0;
    }
    raw_write_lba = lba;
    raw_write_loaded = 1;
    raw_write_dirty = 0;
    return 1;
}

static void raw_write_chunk(uint32_t lba, uint16_t offset, const uint8_t *data, uint16_t len) {
    if (raw_write_failed || lba >= msc_disk_sectors || offset >= MSC_SECTOR_SIZE) {
        raw_write_failed = 1;
        return;
    }
    if (len > (uint16_t)(MSC_SECTOR_SIZE - offset)) {
        len = (uint16_t)(MSC_SECTOR_SIZE - offset);
    }
    if (!raw_write_prepare(lba)) {
        return;
    }
    for (uint16_t i = 0; i < len; ++i) {
        if (raw_write_sector[offset + i] != data[i]) {
            raw_write_sector[offset + i] = data[i];
            raw_write_dirty = 1;
            msc_write_changed = 1;
        }
    }
}

static uint8_t disk_fill_chunk(uint32_t lba, uint16_t offset, uint8_t *dst, uint16_t len) {
    if (lba < msc_disk_sectors) {
        uint32_t addr = lba * (uint32_t)MSC_SECTOR_SIZE + offset;
        return w25q_read(addr, dst, len);
    }
    return 0;
}

static void msc_start_read10(uint32_t lba, uint16_t blocks, uint32_t host_len) {
    uint32_t available = 0;
    if (lba < msc_disk_sectors) {
        uint32_t max_blocks = msc_disk_sectors - lba;
        if (blocks > max_blocks) {
            blocks = (uint16_t)max_blocks;
        }
        available = (uint32_t)blocks * MSC_SECTOR_SIZE;
    }
    if (available > host_len) {
        available = host_len;
    }
    if (!available) {
        msc_set_sense(0x05, 0x21);
        msc_start_small_in(0, MSC_CSW_FAIL, host_len);
        return;
    }
    msc_read_lba = lba;
    msc_read_remaining = available;
    msc_sector_pos = MSC_SECTOR_SIZE;
    msc_residue = host_len - available;
    msc_csw_status = MSC_CSW_OK;
    msc_state = MSC_SEND_READ_DATA;
    msc_send_next_in();
}

static void msc_send_next_in(void) {
    uint16_t n;
    if (msc_state == MSC_SEND_SMALL_DATA) {
        n = min_u16((uint16_t)(msc_data_len - msc_data_pos), USB_EP1_SIZE);
        ep1_send_raw(&msc_small[msc_data_pos], n);
        msc_data_pos += n;
        if (msc_data_pos >= msc_data_len) {
            msc_state = MSC_SEND_CSW;
            msc_data_pos = 0;
            msc_prepare_csw(msc_csw_status, msc_residue);
        }
    } else if (msc_state == MSC_SEND_READ_DATA) {
        if (!msc_read_remaining) {
            msc_prepare_csw(msc_csw_status, msc_residue);
            msc_send_next_in();
            return;
        }
        if (msc_sector_pos >= MSC_SECTOR_SIZE) {
            msc_sector_pos = 0;
        }
        n = min_u16((uint16_t)(MSC_SECTOR_SIZE - msc_sector_pos), USB_EP1_SIZE);
        if (n > msc_read_remaining) {
            n = (uint16_t)msc_read_remaining;
        }
        if (!disk_fill_chunk(msc_read_lba, msc_sector_pos, msc_small, n)) {
            msc_set_sense(0x03, 0x11);
            msc_residue += msc_read_remaining;
            msc_read_remaining = 0;
            msc_prepare_csw(MSC_CSW_FAIL, msc_residue);
            // End the failed data phase before sending its status wrapper.
            ep1_send_raw(0, 0);
            return;
        }
        ep1_send_raw(msc_small, n);
        msc_sector_pos = (uint16_t)(msc_sector_pos + n);
        if (msc_sector_pos >= MSC_SECTOR_SIZE) {
            ++msc_read_lba;
        }
        msc_read_remaining -= n;
    } else if (msc_state == MSC_SEND_CSW) {
        n = min_u16((uint16_t)(msc_data_len - msc_data_pos), USB_EP1_SIZE);
        ep1_send_raw(&msc_small[msc_data_pos], n);
        msc_data_pos += n;
        if (msc_data_pos >= msc_data_len) {
            msc_state = MSC_IDLE;
        }
    }
}

static void msc_inquiry(uint32_t host_len) {
    buf_zero(msc_small, 36);
    msc_small[0] = 0x00;
    msc_small[1] = 0x80;
    msc_small[2] = 0x00;
    msc_small[3] = 0x01;
    msc_small[4] = 31;
    buf_copy(&msc_small[8], (const uint8_t *)"F2C23T  ", 8);
    buf_copy(&msc_small[16], (const uint8_t *)"W25Q RAW FLASH  ", 16);
    buf_copy(&msc_small[32], (const uint8_t *)"0001", 4);
    msc_start_small_in(min_u16(36, (uint16_t)host_len), MSC_CSW_OK,
                       host_len > 36u ? host_len - 36u : 0u);
}

static void msc_request_sense(uint32_t host_len) {
    buf_zero(msc_small, 18);
    msc_small[0] = 0x70;
    msc_small[2] = msc_sense_key;
    msc_small[7] = 10;
    msc_small[12] = msc_sense_asc;
    msc_start_small_in(min_u16(18, (uint16_t)host_len), MSC_CSW_OK,
                       host_len > 18u ? host_len - 18u : 0u);
    msc_set_sense(0, 0);
}

static void msc_read_capacity(uint32_t host_len) {
    buf_zero(msc_small, 8);
    put_be32(&msc_small[0], msc_disk_sectors ? msc_disk_sectors - 1u : 0u);
    put_be32(&msc_small[4], MSC_SECTOR_SIZE);
    msc_start_small_in(min_u16(8, (uint16_t)host_len), MSC_CSW_OK,
                       host_len > 8u ? host_len - 8u : 0u);
}

static void msc_read_format_capacities(uint32_t host_len) {
    buf_zero(msc_small, 12);
    msc_small[3] = 8;
    put_be32(&msc_small[4], msc_disk_sectors);
    msc_small[8] = 0x02;
    msc_small[9] = (uint8_t)(MSC_SECTOR_SIZE >> 16);
    msc_small[10] = (uint8_t)(MSC_SECTOR_SIZE >> 8);
    msc_small[11] = (uint8_t)MSC_SECTOR_SIZE;
    msc_start_small_in(min_u16(12, (uint16_t)host_len), MSC_CSW_OK,
                       host_len > 12u ? host_len - 12u : 0u);
}

static void msc_mode_sense6(uint32_t host_len) {
    buf_zero(msc_small, 4);
    msc_small[0] = 3;
    msc_small[2] = 0x00;
    msc_start_small_in(min_u16(4, (uint16_t)host_len), MSC_CSW_OK,
                       host_len > 4u ? host_len - 4u : 0u);
}

static void msc_mode_sense10(uint32_t host_len) {
    buf_zero(msc_small, 8);
    msc_small[1] = 6;
    msc_small[3] = 0x00;
    msc_start_small_in(min_u16(8, (uint16_t)host_len), MSC_CSW_OK,
                       host_len > 8u ? host_len - 8u : 0u);
}

static void msc_start_out(uint32_t lba, uint32_t data_len, uint8_t status) {
    msc_discard_remaining = data_len;
    msc_discard_status = status;
    msc_residue = status == MSC_CSW_FAIL ? data_len : 0;
    msc_write_lba = lba;
    msc_write_pos = 0;
    raw_write_loaded = 0;
    raw_write_dirty = 0;
    raw_write_failed = 0;
    msc_write_changed = 0;
    msc_state = MSC_DISCARD_OUT_DATA;
}

static uint8_t msc_report_unit_attention(uint8_t op, uint32_t data_len, uint8_t data_in) {
    if (!msc_unit_attention || op == 0x03u || op == 0x12u) {
        return 0;
    }

    if (msc_unit_attention > MSC_MEDIA_CHANGED) {
        --msc_unit_attention;
        msc_set_sense(0x02, 0x3A); // NOT READY - MEDIUM NOT PRESENT
    } else {
        msc_unit_attention = 0;
        msc_set_sense(0x06, 0x28); // UNIT ATTENTION - MEDIUM MAY HAVE CHANGED
    }
    // Finish the BOT data phase before sending a failed status wrapper.
    // For IN, the host clears HALT before asking for the status; for OUT,
    // accept and discard the full transfer without touching the disk.
    if (!data_len) {
        msc_start_small_in(0, MSC_CSW_FAIL, 0);
    } else if (data_in) {
        msc_residue = data_len;
        msc_state = MSC_WAIT_IN_CLEAR;
        ep_set_tx_stat(1, USB_STAT_STALL);
    } else {
        msc_start_out(0, data_len, MSC_CSW_FAIL);
    }
    return 1;
}

static void msc_handle_cbw(const uint8_t *cbw, uint16_t len) {
    uint32_t data_len;
    uint8_t op;
    if (len != 31u || le32(&cbw[0]) != 0x43425355u || cbw[14] > 16u) {
        msc_set_sense(0x05, 0x20);
        msc_state = MSC_IDLE;
        return;
    }
    msc_tag = le32(&cbw[4]);
    data_len = le32(&cbw[8]);
    op = cbw[15];
    if (msc_report_unit_attention(op, data_len, cbw[12] & 0x80u)) {
        return;
    }
    switch (op) {
    case 0x00:
    case 0x1E:
    case 0x2F:
    case 0x35:
        msc_set_sense(0, 0);
        msc_start_small_in(0, MSC_CSW_OK, data_len);
        break;
    case 0x1B:
        msc_set_sense(0, 0);
        msc_start_small_in(0, MSC_CSW_OK, data_len);
        break;
    case 0x12:
        msc_inquiry(data_len);
        break;
    case 0x03:
        msc_request_sense(data_len);
        break;
    case 0x23:
        msc_read_format_capacities(data_len);
        break;
    case 0x25:
        msc_read_capacity(data_len);
        break;
    case 0x1A:
        msc_mode_sense6(data_len);
        break;
    case 0x5A:
        msc_mode_sense10(data_len);
        break;
    case 0x28:
        msc_start_read10(be32(&cbw[17]), be16(&cbw[22]), data_len);
        break;
    case 0x2A:
    {
        uint32_t lba = be32(&cbw[17]);
        uint16_t blocks = be16(&cbw[22]);
        uint32_t expected = (uint32_t)blocks * MSC_SECTOR_SIZE;
        uint8_t ok = 1;
        msc_set_sense(0, 0);
        if (data_len != expected || lba >= msc_disk_sectors ||
            blocks > (uint16_t)(msc_disk_sectors - lba)) {
            ok = 0;
            msc_set_sense(0x05, 0x21);
        } else if (logo_update_write_protect) {
            ok = 0;
            msc_set_sense(0x07, 0x27); // DATA PROTECT until install or failure.
        }
        if (data_len) {
            msc_start_out(lba, data_len, ok ? MSC_CSW_OK : MSC_CSW_FAIL);
        } else {
            msc_start_small_in(0, ok ? MSC_CSW_OK : MSC_CSW_FAIL, 0);
        }
        break;
    }
    default:
        msc_set_sense(0x05, 0x20);
        msc_start_small_in(0, MSC_CSW_FAIL, data_len);
        break;
    }
}

static void ep1_out(void) {
    uint16_t len = pma_get_rx_count(1);
    if (len > sizeof(msc_out_packet)) {
        len = sizeof(msc_out_packet);
    }
    ep_set_rx_stat(1, USB_STAT_NAK);
    pma_read(USB_EP1_RX, msc_out_packet, len);
    ep_clear_rx_ctr(1);
    msc_out_len = len;
    msc_out_pos = 0;
    msc_out_pending = 1;
}

static void msc_finish_write(void) {
    if (raw_write_failed) {
        msc_discard_status = MSC_CSW_FAIL;
        msc_set_sense(0x03, 0x0C);
    } else if (msc_discard_status == MSC_CSW_OK && msc_write_changed) {
        raw_update_scan_pending = 1;
        msc_update_quiet_since_ms = board_millis();
    }
    msc_prepare_csw(msc_discard_status, msc_residue);
    msc_send_next_in();
}

static void msc_start_sector_flush(void) {
    if (!raw_write_dirty) return;
    if (!w25q_write_sector_start(raw_write_lba * (uint32_t)MSC_SECTOR_SIZE, raw_write_sector)) {
        raw_write_failed = 1;
        raw_write_dirty = 0;
        return;
    }
    raw_flush_epoch = msc_io_epoch;
    raw_flush_pending = 1;
}

// One packet or one flash step per poll; OUT stays NAKed until its buffer is free.
static void msc_storage_poll(void) {
    if (!msc_out_pending && !raw_flush_pending) return;
    uint8_t rearm_out = 0;
    uint32_t enabled = cdc_pause_usb_irq();
    if (raw_flush_pending) {
        w25q_write_status_t status = w25q_write_sector_poll();
        if (status == W25Q_WRITE_BUSY) {
            cdc_restore_usb_irq(enabled);
            return;
        }
        raw_flush_pending = 0;
        raw_write_dirty = 0;
        if (raw_flush_epoch != msc_io_epoch) {
            raw_write_loaded = 0;
        } else {
            rearm_out = 1;
            if (status != W25Q_WRITE_DONE) raw_write_failed = 1;
            if (!msc_discard_remaining) msc_finish_write();
        }
    }
    if (!usb_ready || !usb_configured) {
        cdc_restore_usb_irq(enabled);
        return;
    }
    if (msc_out_pending) {
        if (msc_state == MSC_DISCARD_OUT_DATA) {
            uint32_t lba = msc_write_lba + msc_write_pos / MSC_SECTOR_SIZE;
            uint16_t offset = (uint16_t)(msc_write_pos % MSC_SECTOR_SIZE);
            uint16_t len = min_u16((uint16_t)(msc_out_len - msc_out_pos), (uint16_t)(MSC_SECTOR_SIZE - offset));
            if (!len || len > msc_discard_remaining) {
                raw_write_failed = 1;
                msc_out_pos = msc_out_len;
                msc_discard_remaining = 0;
            } else {
                if (msc_discard_status == MSC_CSW_OK) {
                    raw_write_chunk(lba, offset, &msc_out_packet[msc_out_pos], len);
                }
                msc_write_pos += len;
                msc_out_pos = (uint16_t)(msc_out_pos + len);
                msc_discard_remaining -= len;
                if ((uint16_t)(offset + len) == MSC_SECTOR_SIZE || !msc_discard_remaining) {
                    msc_start_sector_flush();
                }
            }
            if (!raw_flush_pending && !msc_discard_remaining) msc_finish_write();
        } else {
            if (msc_state == MSC_IDLE) msc_handle_cbw(msc_out_packet, msc_out_len);
            msc_out_pos = msc_out_len;
        }
        if (msc_out_pos == msc_out_len) {
            msc_out_pending = 0;
            rearm_out = 1;
        }
    }
    // Hand the single OUT buffer back only after consuming its packet.
    // An idle poll may run after USB accepted a packet but before ep1_out().
    if (rearm_out && !msc_out_pending && !raw_flush_pending) ep_set_rx_stat(1, USB_STAT_VALID);
    cdc_restore_usb_irq(enabled);
}

static void ep1_in(void) {
    ep_clear_tx_ctr(1);
    if (msc_state != MSC_IDLE) {
        msc_send_next_in();
    }
}

// Leave room for several complete scope frames.
enum { CDC_TX_BUF_SIZE = 4096, USB_IRQ_MASK = 1u << 20 };
static uint8_t cdc_tx_buf[CDC_TX_BUF_SIZE];
static volatile uint16_t cdc_tx_head;
static volatile uint16_t cdc_tx_tail;
static volatile uint8_t cdc_tx_busy;
static volatile uint8_t cdc_tx_seen;
static uint8_t cdc_rx_command[32];
static volatile uint8_t cdc_rx_pending;

static uint32_t cdc_pause_usb_irq(void) {
    uint32_t enabled = REG32(NVIC_ISER0) & USB_IRQ_MASK;
    REG32(0xE000E180u) = USB_IRQ_MASK;
#if defined(__arm__)
    __asm__ volatile("dsb\nisb" ::: "memory");
#endif
    return enabled;
}

static void cdc_restore_usb_irq(uint32_t enabled) {
    if (enabled) {
        REG32(NVIC_ISER0) = enabled;
    }
}

static void usb_link_poll(void) {
#if SCOPE_RATE_PROBE
    static uint8_t prev_charge;
    if (prev_charge != battery_is_charging()) {
        prev_charge = battery_is_charging();
        ++diag_charge;
    }
#endif
    uint32_t enabled = cdc_pause_usb_irq();
    uint16_t frame = USB_FNR & 0x07FFu;
    uint32_t now = board_wall_cycles();
    if (frame != usb_last_frame) {
        usb_last_frame = frame;
        usb_last_frame_ticks = now;
        usb_suspended = 0;
    } else if ((uint32_t)(now - usb_last_frame_ticks) >= USB_LINK_QUIET_CYCLES) {
#if SCOPE_RATE_PROBE
        if (!usb_suspended) ++diag_quiet;
#endif
        // No VBUS input is available: an advancing SOF frame is our host link.
        // Preserve SET_CONFIGURATION so host suspend/resume does not lose it.
        usb_suspended = 1;
    }
    cdc_restore_usb_irq(enabled);
}

// Returns the text after `prefix`, or 0 when `cmd` does not start with it.
static const char *cdc_match_prefix(const char *cmd, const char *prefix) {
    while (*prefix) {
        if (*cmd != *prefix) {
            return 0;
        }
        ++cmd;
        ++prefix;
    }
    return cmd;
}

static uint8_t cdc_command_end(const char *text) {
    while (*text == '\r' || *text == '\n') ++text;
    return *text == '\0';
}

static uint8_t cdc_parse_u32(const char *text, uint32_t *out) {
    uint32_t value = 0;
    uint8_t digits = 0;

    while (*text >= '0' && *text <= '9') {
        uint32_t digit = (uint32_t)(*text - '0');
        if (value > UINT32_MAX / 10u ||
            (value == UINT32_MAX / 10u && digit > UINT32_MAX % 10u)) {
            return 0;
        }
        value = value * 10u + digit;
        ++text;
        ++digits;
    }
    if (!digits || !cdc_command_end(text)) {
        return 0;
    }
    *out = value;
    return 1;
}

static uint16_t cdc_append_u32(char *dst, uint16_t pos, uint32_t value) {
    char digits[10];
    uint8_t count = 0;

    if (!value) {
        dst[pos++] = '0';
        return pos;
    }
    while (value && count < 10u) {
        digits[count++] = (char)('0' + (value % 10u));
        value /= 10u;
    }
    while (count) {
        dst[pos++] = digits[--count];
    }
    return pos;
}

static void cdc_send_gen_state(void) {
    char buf[48];
    uint16_t pos = 0;
    const char *prefix = "$GEN,";

    while (*prefix) buf[pos++] = *prefix++;
    pos = cdc_append_u32(buf, pos, ui_gen_is_running());
    buf[pos++] = ',';
    pos = cdc_append_u32(buf, pos, ui_gen_frequency());
    buf[pos++] = ',';
    pos = cdc_append_u32(buf, pos, ui_gen_wave());
    buf[pos++] = ',';
    pos = cdc_append_u32(buf, pos, ui_gen_amplitude());
    buf[pos++] = '\r';
    buf[pos++] = '\n';

    usb_cdc_send_bytes((const uint8_t *)buf, pos);
}

static void cdc_send_gen_duty(void) {
    char buf[12] = "$DUTY,";
    uint16_t pos = cdc_append_u32(buf, 6, ui_gen_duty());
    buf[pos++] = '\r';
    buf[pos++] = '\n';
    usb_cdc_send_bytes((const uint8_t *)buf, pos);
}

// What is running, and how the last in-app update went. With the keypad off
// the device the About screen is out of reach, so this is the only way to
// confirm that an update actually replaced the firmware.
static void cdc_send_identity(void) {
    char buf[64];
    uint16_t pos = 0;
    const char *parts[3] = {"$VER,", ui_firmware_version(), "," HW_TARGET_NAME};

    for (uint8_t i = 0; i < 3u; ++i) {
        const char *text = parts[i];
        while (*text && pos < (uint16_t)(sizeof(buf) - 2u)) {
            buf[pos++] = *text++;
        }
    }
    buf[pos++] = '\r';
    buf[pos++] = '\n';
    usb_cdc_send_bytes((const uint8_t *)buf, pos);
}

static void cdc_send_update_state(void) {
    // "$UPD," plus four 32-bit decimals, three commas and CRLF.
    char buf[64];
    uint16_t pos = 0;
    const char *prefix = "$UPD,";
    fw_update_status_t status;

    fw_update_status(&status);
    while (*prefix) buf[pos++] = *prefix++;
    pos = cdc_append_u32(buf, pos, status.state);
    buf[pos++] = ',';
    pos = cdc_append_u32(buf, pos, status.error);
    buf[pos++] = ',';
    pos = cdc_append_u32(buf, pos, status.bytes);
    buf[pos++] = ',';
    pos = cdc_append_u32(buf, pos, status.expected_size);
    buf[pos++] = '\r';
    buf[pos++] = '\n';
    usb_cdc_send_bytes((const uint8_t *)buf, pos);
}

// Handles GEN:* commands. Returns 1 when the command was consumed.
static uint8_t handle_cdc_gen_command(const char *cmd) {
    const char *arg;
    uint32_t value;

    arg = cdc_match_prefix(cmd, "GEN:");
    if (!arg) {
        return 0;
    }
    if ((arg = cdc_match_prefix(cmd, "GEN:RUN")) != 0 && cdc_command_end(arg)) {
        ui_gen_set_output(1);
    } else if ((arg = cdc_match_prefix(cmd, "GEN:STOP")) != 0 && cdc_command_end(arg)) {
        ui_gen_set_output(0);
    } else if ((arg = cdc_match_prefix(cmd, "GEN:?")) != 0 && cdc_command_end(arg)) {
        cdc_send_gen_state();
        return 1;
    } else if ((arg = cdc_match_prefix(cmd, "GEN:FREQ:")) != 0) {
        if (!cdc_parse_u32(arg, &value)) return 1;
        ui_gen_set_frequency(value);
    } else if ((arg = cdc_match_prefix(cmd, "GEN:WAVE:")) != 0) {
        if (!cdc_parse_u32(arg, &value) || value >= 256u) return 1;
        ui_gen_set_wave((uint8_t)value);
    } else if ((arg = cdc_match_prefix(cmd, "GEN:AMP:")) != 0) {
        if (!cdc_parse_u32(arg, &value) || value >= 256u) return 1;
        ui_gen_set_amplitude((uint8_t)value);
    } else if ((arg = cdc_match_prefix(cmd, "GEN:DUTY:")) != 0) {
        if (*arg == '?' && cdc_command_end(arg + 1)) {
            cdc_send_gen_duty();
        } else if (cdc_parse_u32(arg, &value) && value <= UINT8_MAX) {
            ui_gen_set_duty((uint8_t)value);
            cdc_send_gen_state();
            cdc_send_gen_duty();
        }
        return 1;
    } else {
        return 0;
    }
    cdc_send_gen_state();
    return 1;
}

static void handle_cdc_mode_command(const char *cmd) {
    static const char *const screens[] = {"DMM", "SCOPE", "GEN"};
    static const struct { const char *name; uint8_t mode; } modes[] = {
        { "AUTO", DMM_MODE_AUTO }, { "DCV", DMM_MODE_DCV }, { "ACV", DMM_MODE_ACV },
        { "RES", DMM_MODE_RES }, { "DIODE", DMM_MODE_DIODE }, { "CAP", DMM_MODE_CAP },
        { "LIVE", DMM_MODE_LIVE }, { "CONT", DMM_MODE_CONT },
        { "TEMP", DMM_MODE_TEMP }, { "TEMPF", DMM_MODE_TEMP_F },
        { "ACA", DMM_MODE_AC_HI_CURR }, { "DCA", DMM_MODE_DC_HI_CURR },
        { "ACMA", DMM_MODE_AC_LO_CURR }, { "DCMA", DMM_MODE_DC_LO_CURR },
        { "MA", DMM_MODE_DC_LO_CURR },
    };

    for (uint8_t i = 0; i < sizeof(screens) / sizeof(screens[0]); ++i) {
        const char *rest = cdc_match_prefix(cmd, screens[i]);
        if (rest && cdc_command_end(rest)) {
            ui_set_main_mode(i);
            return;
        }
    }
    for (uint8_t i = 0; i < sizeof(modes) / sizeof(modes[0]); ++i) {
        const char *rest = cdc_match_prefix(cmd, modes[i].name);
        if (rest && cdc_command_end(rest)) {
            ui_set_main_mode(0);
            ui_set_dmm_mode(modes[i].mode);
            return;
        }
    }
}

static void handle_cdc_rx_command(const char *cmd) {
    const char *arg;
    if (!cmd) return;
    if (handle_cdc_gen_command(cmd)) return;
    if ((arg = cdc_match_prefix(cmd, "MODE:")) != 0) {
        handle_cdc_mode_command(arg);
    } else if ((arg = cdc_match_prefix(cmd, "KEY:")) != 0) {
        // Presses a button as if it had been pushed on the device, so the
        // whole interface can be walked from a PC.
        static const struct { const char *name; uint32_t mask; } keys[] = {
            { "MENU", KEY_MENU }, { "OK", KEY_OK },
            { "UP", KEY_UP }, { "DOWN", KEY_DOWN },
            { "LEFT", KEY_LEFT }, { "RIGHT", KEY_RIGHT },
            { "AUTO", KEY_AUTO }, { "MOVE", KEY_MOVE }, { "SAVE", KEY_SAVE },
            { "CH1", KEY_CH1 }, { "CH2", KEY_CH2 },
            { "F2", KEY_F2 }, { "F3", KEY_F3 }, { "F4", KEY_F4 },
            { "AUTO_LONG", KEY_AUTO_LONG }, { "SAVE_LONG", KEY_SAVE_LONG },
            { "MOVE_LONG", KEY_MOVE_LONG }, { "F2_LONG", KEY_F2_LONG },
            { "F3_LONG", KEY_F3_LONG }, { "F4_LONG", KEY_F4_LONG },
            { "CH1_LONG", KEY_CH1_LONG },
        };
        for (uint8_t i = 0; i < sizeof(keys) / sizeof(keys[0]); ++i) {
            const char *rest = cdc_match_prefix(arg, keys[i].name);
            // The receive buffer still holds the line ending, and a short
            // name must not match a longer one: "MOVE" is not "MOVE_LONG".
            if (rest && cdc_command_end(rest)) {
                ui_inject_keys(keys[i].mask);
                break;
            }
        }
#if SCOPE_RATE_PROBE
#if LEGACY_RING_TRIGGER
    } else if ((arg=cdc_match_prefix(cmd,"BENCH:RING?")) != 0 && cdc_command_end(arg)) {
        extern void ui_scope_bench_ring(void);
        ui_scope_bench_ring();
    } else if ((arg = cdc_match_prefix(cmd, "BENCH:ORIGIN:")) != 0 &&
               (*arg == '0' || *arg == '1') && cdc_command_end(arg+1)) {
        extern void ui_scope_bench_origin(uint8_t ring);
        ui_scope_bench_origin(*arg == '1');
#endif
    } else if ((arg = cdc_match_prefix(cmd, "BENCH:TRIG?")) != 0 && cdc_command_end(arg)) {
        extern void ui_scope_bench_trigger(void);
        ui_scope_bench_trigger();
    } else if ((arg = cdc_match_prefix(cmd, "BENCH:LINK?")) != 0 && cdc_command_end(arg)) {
        uint32_t vals[] = {TMR_CNT(TMR2_BASE), TMR_PR(TMR2_BASE), diag_susp, diag_quiet, diag_rst, diag_charge};
        char line[96];
        uint16_t n = 0;
        for (const char *p = "$LINK"; *p; ++p) line[n++] = *p;
        for (unsigned i = 0; i < sizeof(vals)/sizeof(vals[0]); ++i) {
            line[n++] = ',';
            n = cdc_append_u32(line, n, vals[i]);
        }
        line[n++] = '\r'; line[n++] = '\n';
        usb_cdc_send_bytes((const uint8_t *)line, n);
    } else if ((arg = cdc_match_prefix(cmd, "BENCH:RAW")) != 0 &&
               (*arg == '1' || *arg == '2') && cdc_command_end(arg+1)) {
        extern void ui_scope_bench_raw(uint8_t ch);
        ui_scope_bench_raw((uint8_t)(*arg-'1'));
#endif
    } else if ((arg = cdc_match_prefix(cmd, "SCOPE:FREQ?")) != 0 && cdc_command_end(arg)) {
        char line[34];
        uint16_t n = 0;
        for (const char *p = "$FREQ"; *p; ++p) line[n++] = *p;
        for (uint8_t ch = 0; ch < 2; ++ch) {
            char value[12];
            ui_scope_frequency_text(value, ch);
            line[n++] = ',';
            for (const char *p = value; *p; ++p) line[n++] = *p;
        }
        line[n++] = '\r'; line[n++] = '\n';
        usb_cdc_send_bytes((const uint8_t *)line, n);
    } else if ((arg = cdc_match_prefix(cmd, "VER?")) != 0 && cdc_command_end(arg)) {
        // Replies $VER,<version>,<hardware>
        cdc_send_identity();
    } else if ((arg = cdc_match_prefix(cmd, "UPD?")) != 0 && cdc_command_end(arg)) {
        // Replies $UPD,<state>,<error>,<bytes staged>,<expected size>
        cdc_send_update_state();
    } else if ((arg = cdc_match_prefix(cmd, "SHOT")) != 0 && cdc_command_end(arg)) {
        // Saves the current screen as IMG_NN.BMP on the USB drive. The reply
        // ($SHOT,OK or $SHOT,ERR) is sent once the file has been written.
        ui_request_screenshot();
    } else if (cmd[0] == 'S' && cmd[1] == 'C' && cmd[2] == 'O' && cmd[3] == 'P' && cmd[4] == 'E' && cmd[5] == ':') {
        const char *s = cmd + 6;
        if (s[0] == 'R' && s[1] == 'U' && s[2] == 'N') {
            ui_scope_set_running(1);
        } else if (s[0] == 'S' && s[1] == 'T' && s[2] == 'O' && s[3] == 'P') {
            ui_scope_set_running(0);
        } else if (s[0] == 'A' && s[1] == 'U' && s[2] == 'T' && s[3] == 'O') {
            ui_scope_trigger_auto();
        } else if (s[0] == 'T' && s[1] == 'B' && s[2] == ':') {
            if (s[3] == '+') ui_scope_step_timebase(1);
            else if (s[3] == '-') ui_scope_step_timebase(-1);
        } else if (s[0] == 'C' && s[1] == 'H' && s[2] == '1' && s[3] == ':') {
            if (s[4] == '+') ui_scope_step_vdiv(0, 1);
            else if (s[4] == '-') ui_scope_step_vdiv(0, -1);
        } else if (s[0] == 'C' && s[1] == 'H' && s[2] == '2' && s[3] == ':') {
            if (s[4] == '+') ui_scope_step_vdiv(1, 1);
            else if (s[4] == '-') ui_scope_step_vdiv(1, -1);
        }
    }
}

// Keep OUT NAKed until the main loop can run the command outside the IRQ.
static void cdc_receive_command(void) {
    uint16_t len = pma_get_rx_count(3);
    if (usb_configured && !cdc_rx_pending && len && len < sizeof(cdc_rx_command)) {
        pma_read(USB_EP3_RX, cdc_rx_command, len);
        cdc_rx_command[len] = 0;
        cdc_rx_pending = 1;
    }
    ep_clear_rx_ctr(3);
    ep_set_rx_stat(3, usb_configured && !cdc_rx_pending ? USB_STAT_VALID : USB_STAT_NAK);
}

static void cdc_poll_command(void) {
    if (!cdc_rx_pending) {
        return;
    }
    uint8_t command[sizeof(cdc_rx_command)];
    uint32_t irq = cdc_pause_usb_irq();
    uint8_t pending = cdc_rx_pending && usb_configured;
    if (pending) {
        buf_copy(command, cdc_rx_command, sizeof(command));
        cdc_rx_pending = 0;
        ep_set_rx_stat(3, USB_STAT_VALID);
    }
    cdc_restore_usb_irq(irq);
    if (pending) {
        handle_cdc_rx_command((const char *)command);
    }
}

static void cdc_pump_tx(void) {
    if (!usb_cdc_is_configured() || cdc_tx_busy) {
        return;
    }
    if (cdc_tx_head == cdc_tx_tail) {
        return;
    }
    uint8_t packet[USB_EP3_SIZE];
    uint16_t count = 0;
    while (cdc_tx_tail != cdc_tx_head && count < USB_EP3_SIZE) {
        packet[count++] = cdc_tx_buf[cdc_tx_tail];
        cdc_tx_tail = (uint16_t)((cdc_tx_tail + 1u) % CDC_TX_BUF_SIZE);
    }
    if (count > 0) {
        cdc_tx_busy = 1;
        pma_write(USB_EP3_TX, packet, count);
        pma_set_tx(3, USB_EP3_TX, count);
        ep_set_tx_stat(3, USB_STAT_VALID);
    }
}

static void cdc_tx_complete(void) {
    cdc_tx_seen = 1;
    cdc_tx_busy = 0;
    cdc_pump_tx();
}

usb_cdc_stream_t usb_cdc_stream_state(void) {
    // Leave command replies alone, and do not build another frame behind a
    // host that has not consumed the previous one. DTR is not required.
    if (!usb_cdc_is_configured() || cdc_tx_busy || cdc_tx_head != cdc_tx_tail) {
        return USB_CDC_STREAM_BLOCKED;
    }
    return cdc_tx_seen ? USB_CDC_STREAM_READY : USB_CDC_STREAM_PROBE;
}

static void cdc_reset_tx(void) {
    cdc_tx_head = cdc_tx_tail = 0;
    cdc_tx_busy = cdc_tx_seen = 0;
}

void usb_cdc_send_bytes(const uint8_t *data, uint16_t len) {
    if (!usb_cdc_is_configured()) {
        return;
    }
    uint32_t irq = cdc_pause_usb_irq();
    uint16_t free_bytes = (uint16_t)((cdc_tx_tail - cdc_tx_head - 1u) & (CDC_TX_BUF_SIZE - 1u));
    // Drop a whole line rather than corrupting a line already in flight.
    if (usb_configured && len <= free_bytes) {
        for (uint16_t i = 0; i < len; ++i) {
            cdc_tx_buf[cdc_tx_head] = data[i];
            cdc_tx_head = (uint16_t)((cdc_tx_head + 1u) % CDC_TX_BUF_SIZE);
        }
        cdc_pump_tx();
    }
    cdc_restore_usb_irq(irq);
}

void usb_cdc_send_dmm(const char *mode, const char *val, const char *unit, uint8_t valid) {
    char buf[64];
    uint16_t pos = 0;
    const char *prefix = "$DMM,";
    const char *status_str = valid ? "OK" : "HOLD";

    while (*prefix) buf[pos++] = *prefix++;
    while (*mode) buf[pos++] = *mode++;
    buf[pos++] = ',';
    while (*val) buf[pos++] = *val++;
    buf[pos++] = ',';
    while (*unit) buf[pos++] = *unit++;
    buf[pos++] = ',';
    while (*status_str) buf[pos++] = *status_str++;
    buf[pos++] = '\r';
    buf[pos++] = '\n';

    usb_cdc_send_bytes((const uint8_t *)buf, pos);
}

uint8_t usb_cdc_is_configured(void) {
    return usb_configured && !usb_suspended;
}


static void usb_handle_setup(const uint8_t *setup) {
    uint8_t bm = setup[0];
    uint8_t req = setup[1];
    uint16_t value = (uint16_t)setup[2] | ((uint16_t)setup[3] << 8);
    uint16_t index = (uint16_t)setup[4] | ((uint16_t)setup[5] << 8);
    uint16_t len = (uint16_t)setup[6] | ((uint16_t)setup[7] << 8);
    uint16_t n;

    if ((bm & 0x60u) == 0x20u) {
        if (req == 0xFE && len == 1u) {
            msc_small[0] = 0;
            ep0_send(msc_small, 1, len);
        } else if (req == 0xFF && bm == 0x21 && !value && !index && !len && usb_configured) {
            msc_bulk_reset();
            ep0_send_zlp();
        } else if (req == 0x20) {
            if (len > 0) {
                ep0_state = EP0_RX_DATA;
                ep_set_rx_stat(0, USB_STAT_VALID);
                ep_set_tx_stat(0, USB_STAT_NAK);
            } else {
                ep0_send_zlp();
            }
        } else if (req == 0x21) {
            static const uint8_t line_coding[7] = { 0x00, 0xC2, 0x01, 0x00, 0x00, 0x00, 0x08 };
            ep0_send(line_coding, 7, len);
        } else if (req == 0x22 || req == 0x23) {
            ep0_send_zlp();
        } else {
            ep0_stall();
        }
        (void)index;
        return;
    }

    if ((bm & 0x60u) != 0x00u) {
        ep0_stall();
        return;
    }

    switch (req) {
    case 0x06:
        if ((value >> 8) == 1u) {
            ep0_send(usb_device_desc, sizeof(usb_device_desc), len);
        } else if ((value >> 8) == 2u) {
            ep0_send(usb_config_desc, sizeof(usb_config_desc), len);
        } else if ((value >> 8) == 3u) {
            n = make_string_desc((uint8_t)value);
            if (n) {
                ep0_send(msc_small, n, len);
            } else {
                ep0_stall();
            }
        } else {
            ep0_stall();
        }
        break;
    case 0x05:
        ep0_pending_address = (uint8_t)(value & 0x7Fu);
        ep0_address_pending = 1;
        ep0_send_zlp();
        break;
    case 0x09:
        usb_configured = (uint8_t)value;
        usb_suspended = 0;
        usb_last_frame = USB_FNR & 0x07FFu;
        usb_last_frame_ticks = board_wall_cycles();
        ep_set_type(1, USB_EP_TYPE_BULK);
        pma_set_tx(1, USB_EP1_TX, 0);
        pma_set_rx(1, USB_EP1_RX, USB_EP1_SIZE);
        ep_set_tx_stat(1, USB_STAT_NAK);
        ep_set_rx_stat(1, USB_STAT_VALID);
        msc_abort_transfer();
        ep_set_type(2, USB_EP_TYPE_INTERRUPT);
        pma_set_tx(2, USB_EP2_TX, 0);
        ep_set_tx_stat(2, USB_STAT_NAK);
        ep_set_rx_stat(2, USB_STAT_DISABLED);
        ep_set_type(3, USB_EP_TYPE_BULK);
        pma_set_tx(3, USB_EP3_TX, 0);
        pma_set_rx(3, USB_EP3_RX, USB_EP3_SIZE);
        ep_set_tx_stat(3, USB_STAT_NAK);
        ep_set_rx_stat(3, USB_STAT_VALID);
        cdc_reset_tx();
        cdc_rx_pending = 0;
        ep0_send_zlp();
        break;
    case 0x08:
        msc_small[0] = usb_configured;
        ep0_send(msc_small, 1, len);
        break;
    case 0x00:
        msc_small[0] = 0;
        msc_small[1] = 0;
        ep0_send(msc_small, 2, len);
        break;
    case 0x01:
        if (bm == 0x02 && !value && !len && (index == 0x81u || index == 0x01u) && usb_configured) {
            msc_clear_bulk_halt(index);
            if (index == 0x81u && msc_state == MSC_WAIT_IN_CLEAR) {
                msc_prepare_csw(MSC_CSW_FAIL, msc_residue);
                msc_send_next_in();
            }
        }
        ep0_send_zlp();
        break;
    case 0x03:
        ep0_send_zlp();
        break;
    default:
        ep0_stall();
        break;
    }
}

static void ep0_rx(void) {
    uint8_t setup[8];
    uint16_t reg = USB_EPR(0);
    if (reg & USB_EP_SETUP) {
        pma_read(USB_EP0_RX, setup, 8);
        ep_clear_rx_ctr(0);
        ep_set_tx_stat(0, USB_STAT_NAK);
        ep_set_rx_stat(0, USB_STAT_NAK);
        usb_handle_setup(setup);
    } else {
        ep_clear_rx_ctr(0);
        if (ep0_state == EP0_RX_DATA) {
            ep0_state = EP0_IDLE;
            ep0_send_zlp();
        } else {
            ep_set_rx_stat(0, USB_STAT_VALID);
        }
    }
}

static void ep0_tx(void) {
    ep_clear_tx_ctr(0);
    if (ep0_state == EP0_TX_DATA && ep0_left) {
        ep0_send_next();
        return;
    }
    if (ep0_address_pending) {
        ep0_address_pending = 0;
        USB_DADDR = (uint16_t)(USB_DADDR_EF | ep0_pending_address);
    }
    ep0_state = EP0_IDLE;
    ep_set_rx_stat(0, USB_STAT_VALID);
}

static void usb_reset_core(void) {
    USB_BTABLE = 0;
    USB_DADDR = USB_DADDR_EF;

    ep_set_type(0, USB_EP_TYPE_CONTROL);
    pma_set_tx(0, USB_EP0_TX, 0);
    pma_set_rx(0, USB_EP0_RX, USB_EP0_SIZE);
    ep_set_tx_stat(0, USB_STAT_NAK);
    ep_set_rx_stat(0, USB_STAT_VALID);

    ep_set_type(1, USB_EP_TYPE_BULK);
    pma_set_tx(1, USB_EP1_TX, 0);
    pma_set_rx(1, USB_EP1_RX, USB_EP1_SIZE);
    ep_set_tx_stat(1, USB_STAT_NAK);
    ep_set_rx_stat(1, USB_STAT_NAK);

    ep_set_type(2, USB_EP_TYPE_INTERRUPT);
    pma_set_tx(2, USB_EP2_TX, 0);
    ep_set_tx_stat(2, USB_STAT_NAK);
    ep_set_rx_stat(2, USB_STAT_DISABLED);

    ep_set_type(3, USB_EP_TYPE_BULK);
    pma_set_tx(3, USB_EP3_TX, 0);
    pma_set_rx(3, USB_EP3_RX, USB_EP3_SIZE);
    ep_set_tx_stat(3, USB_STAT_NAK);
    ep_set_rx_stat(3, USB_STAT_NAK);

    ep0_state = EP0_IDLE;
    ep0_address_pending = 0;
    usb_configured = 0;
    usb_suspended = 1;
    msc_abort_transfer();
    msc_unit_attention = 0;
    msc_set_sense(0, 0);

    cdc_reset_tx();
    cdc_rx_pending = 0;
}

void usb_msc_init(void) {
    uint32_t w25q_bytes;

    if (usb_ready) {
        return;
    }

    w25q_init();
    w25q_bytes = w25q_capacity_bytes();
    msc_disk_sectors = w25q_bytes >= MSC_SECTOR_SIZE ? w25q_bytes / MSC_SECTOR_SIZE : 0u;

    RCC_APB2ENR |= (1u << 2); // GPIOA
    RCC_APB1ENR |= (1u << 23); // USBFS
    RCC_APB2ENR |= (1u << 22); // USBFS APB2 gate on AT32
    RCC_CFGR2 |= 1u << 25; // USB clock source enable on AT32
    REG32(RCC_BASE + 0x54u) |= (1u << 8) | (1u << 9);
    GPIO_CRH(GPIOA_BASE) = (GPIO_CRH(GPIOA_BASE) & ~((0xFu << 12) | (0xFu << 16))) |
                           (0x4u << 12) | (0x4u << 16);

    REG32(USB_BASE + 0x40u) |= 2u;
    REG32(USB_BASE + 0x60u) |= 2u;
    delay_ms(20);

    USB_CNTR = USB_CNTR_FRES | USB_CNTR_PDWN;
    delay_ms(4);
    USB_CNTR = USB_CNTR_FRES;
    delay_ms(4);
    USB_CNTR = 0;
    USB_ISTR = 0;
    usb_reset_core();
    USB_CNTR = USB_CNTR_CTRM | USB_CNTR_RESETM | USB_CNTR_SUSPM | USB_CNTR_WKUPM;

    REG32(0x4001580Cu) = 7990u;
    REG32(0x40015810u) = 8000u;
    REG32(0x40015814u) = 8010u;
    REG32(0x40015804u) = (REG32(0x40015804u) & ~3u) | 3u;
    REG32(USB_BASE + 0x60u) &= ~2u;
    REG32(USB_BASE + 0x40u) &= ~2u;

    REG32(NVIC_ISER0) = 1u << 20;
    usb_ready = 1;
}

void usb_msc_set_enabled(uint8_t enabled) {
    if (enabled) {
        usb_msc_init();
        return;
    }
    if (!usb_ready) {
        return;
    }

    USB_CNTR = USB_CNTR_FRES | USB_CNTR_PDWN;
    USB_ISTR = 0;
    REG32(0xE000E180u) = 1u << 20; // USB_LP_CAN1_RX0 IRQ disable
    RCC_APB1ENR &= ~(1u << 23);
    RCC_APB2ENR &= ~(1u << 22);
    usb_ready = 0;
    usb_configured = 0;
    usb_suspended = 1;
    cdc_rx_pending = 0;
    msc_abort_transfer();
}

void usb_msc_poll(void) {
    fw_update_status_t status;

    msc_storage_poll();
    if (logo_update_write_protect) {
        fw_update_status(&status);
        if (status.state == FW_UPDATE_STATE_ERROR || status.state == FW_UPDATE_STATE_IDLE)
            logo_update_write_protect = 0;
    }
    if (!usb_ready) {
        return;
    }
    usb_link_poll();
    cdc_poll_command();
    if (msc_out_pending || raw_flush_pending) return;

    if (raw_update_scan_pending && !raw_update_streaming && !msc_update_candidate) {
        if (board_millis() - msc_update_quiet_since_ms < MSC_UPDATE_IDLE_APPLY_MS) {
            return;
        }
        if (!usb_msc_storage_begin()) {
            return;
        }
        raw_update_scan_pending = 0;
        raw_fat_scan_and_stage_update();
        msc_update_quiet_since_ms = board_millis();
        usb_msc_storage_end();
    }

    if (!msc_update_candidate) {
        return;
    }
    fw_update_status(&status);
    if (status.state == FW_UPDATE_STATE_ERROR) {
        if (!usb_msc_storage_begin()) {
            return;
        }
        raw_fat_delete_update_file(&staged_file);
        usb_msc_storage_end();
        msc_update_candidate = 0;
        return;
    }
    if (board_millis() - msc_update_quiet_since_ms < MSC_UPDATE_IDLE_APPLY_MS) {
        return;
    }
    if (status.state == FW_UPDATE_STATE_READY &&
        status.expected_size >= 8192u &&
        status.bytes >= status.expected_size) {
        if (!usb_msc_storage_begin()) {
            return;
        }
        if (!fw_update_request_apply()) {
            fw_update_staging_failed();
        }
        raw_fat_delete_update_file(&staged_file);
        usb_msc_storage_end();
        msc_update_candidate = 0;
    }
}

void USB_LP_CAN1_RX0_IRQHandler(void) {
    uint16_t istr;
    if (!usb_ready) {
        return;
    }
    uint8_t budget = 8;
    while (budget-- && ((istr = USB_ISTR) & (USB_ISTR_CTR | USB_ISTR_RESET | USB_ISTR_SUSP | USB_ISTR_WKUP))) {
        if (istr & USB_ISTR_RESET) {
#if SCOPE_RATE_PROBE
            ++diag_rst;
#endif
            USB_ISTR = (uint16_t)~USB_ISTR_RESET;
            usb_reset_core();
            continue;
        }
        if (istr & USB_ISTR_SUSP) {
#if SCOPE_RATE_PROBE
            ++diag_susp;
#endif
            USB_ISTR = (uint16_t)~USB_ISTR_SUSP;
            usb_suspended = 1;
        }
        if (istr & USB_ISTR_WKUP) {
            USB_ISTR = (uint16_t)~USB_ISTR_WKUP;
            usb_suspended = 0;
            usb_last_frame = USB_FNR & 0x07FFu;
            usb_last_frame_ticks = board_wall_cycles();
        }
        if (istr & USB_ISTR_CTR) {
            uint8_t ep = (uint8_t)(istr & 0x0Fu);
            uint16_t reg = USB_EPR(ep);
            if (ep == 0) {
                if (reg & USB_EP_CTR_RX) {
                    ep0_rx();
                }
                if (USB_EPR(0) & USB_EP_CTR_TX) {
                    ep0_tx();
                }
            } else if (ep == 1) {
                if (reg & USB_EP_CTR_RX) {
                    ep1_out();
                }
                if (USB_EPR(1) & USB_EP_CTR_TX) {
                    ep1_in();
                }
            } else if (ep == 2) {
                if (reg & USB_EP_CTR_TX) {
                    ep_clear_tx_ctr(2);
                    ep_set_tx_stat(2, USB_STAT_NAK);
                }
            } else if (ep == 3) {
                if (reg & USB_EP_CTR_RX) {
                    cdc_receive_command();
                }
                if (USB_EPR(3) & USB_EP_CTR_TX) {
                    ep_clear_tx_ctr(3);
                    cdc_tx_complete();
                }
            } else {
                if (reg & USB_EP_CTR_RX) {
                    ep_clear_rx_ctr(ep);
                }
                if (reg & USB_EP_CTR_TX) {
                    ep_clear_tx_ctr(ep);
                }
            }
        }
    }
}
