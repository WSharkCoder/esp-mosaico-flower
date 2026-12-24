// SPDX-License-Identifier: Apache-2.0
/* Device-only reader for the flower_res data partition container.
 *
 * Container layout (little-endian, built by tools/build_data_partition.py):
 *   0x0000  header: magic "FLD1", u16 version, u16 entry_count,
 *           u32 total_size, u32 table_offset, 16 reserved bytes
 *   table   entry_count x { char name[32], u32 offset, u32 size,
 *                           u32 crc32, u32 reserved }
 *   0x1000  payloads aligned to 4 KiB
 * The header and entry table are cached once in internal RAM at boot; reads
 * go through esp_partition_read into caller buffers. */
#include <string.h>
#include "private/flower_device_data.h"
#include "esp_log.h"
#include "esp_partition.h"

#define FLOWER_DATA_LOG_TAG "flower"

typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint16_t version;
    uint16_t entry_count;
    uint32_t total_size;
    uint32_t table_offset;
    uint8_t reserved[16];
} flower_data_header_t;

typedef struct __attribute__((packed)) {
    char name[FLOWER_DATA_NAME_LEN];
    uint32_t offset;
    uint32_t size;
    uint32_t crc32;
    uint32_t reserved;
} flower_data_entry_t;

static const esp_partition_t *s_partition;
static flower_data_header_t s_header;
static flower_data_entry_t s_entries[FLOWER_DATA_MAX_ENTRIES];
static bool s_ready;
static bool s_attempted;

static bool open_container(void)
{
    if (s_ready) return true;
    if (s_attempted) return false;
    s_attempted = true;
    s_partition = esp_partition_find_first(
        ESP_PARTITION_TYPE_DATA,
        (esp_partition_subtype_t)FLOWER_DATA_PARTITION_SUBTYPE,
        FLOWER_DATA_PARTITION_LABEL);
    if (!s_partition) {
        ESP_LOGE(FLOWER_DATA_LOG_TAG, "flower_data partition %s missing",
                 FLOWER_DATA_PARTITION_LABEL);
        return false;
    }
    if (esp_partition_read(s_partition, 0, &s_header, sizeof(s_header)) != ESP_OK) {
        ESP_LOGE(FLOWER_DATA_LOG_TAG, "flower_data header read failed");
        return false;
    }
    if (s_header.magic != FLOWER_DATA_MAGIC ||
        s_header.version != FLOWER_DATA_VERSION ||
        s_header.entry_count == 0u ||
        s_header.entry_count > FLOWER_DATA_MAX_ENTRIES ||
        s_header.total_size > s_partition->size ||
        s_header.table_offset < sizeof(s_header) ||
        (uint64_t)s_header.table_offset +
                (uint64_t)s_header.entry_count * sizeof(flower_data_entry_t) >
            s_header.total_size) {
        ESP_LOGE(FLOWER_DATA_LOG_TAG, "flower_data bad header");
        return false;
    }
    for (uint32_t i = 0; i < s_header.entry_count; ++i) {
        const uint32_t entry_off = s_header.table_offset +
                                   i * (uint32_t)sizeof(flower_data_entry_t);
        if (esp_partition_read(s_partition, entry_off, &s_entries[i],
                               sizeof(flower_data_entry_t)) != ESP_OK) {
            ESP_LOGE(FLOWER_DATA_LOG_TAG, "flower_data table read failed");
            return false;
        }
        const flower_data_entry_t *entry = &s_entries[i];
        if (!memchr(entry->name, '\0', FLOWER_DATA_NAME_LEN) ||
            entry->size == 0u ||
            entry->offset % FLOWER_DATA_ALIGN != 0u ||
            entry->offset < FLOWER_DATA_ALIGN ||
            (uint64_t)entry->offset + entry->size > s_header.total_size) {
            ESP_LOGE(FLOWER_DATA_LOG_TAG, "flower_data bad entry %u", i);
            return false;
        }
    }
    s_ready = true;
    return true;
}

bool flower_device_data_lookup(const char *name, uint32_t *offset, uint32_t *size)
{
    if (!name || !open_container()) return false;
    for (uint32_t i = 0; i < s_header.entry_count; ++i) {
        if (strcmp(s_entries[i].name, name) == 0) {
            if (offset) *offset = s_entries[i].offset;
            if (size) *size = s_entries[i].size;
            return true;
        }
    }
    return false;
}

bool flower_device_data_read(const char *name, uint32_t rel_offset, void *dst,
                             size_t len)
{
    uint32_t offset = 0, size = 0;
    if (!dst && len) return false;
    if (!flower_device_data_lookup(name, &offset, &size)) return false;
    if (rel_offset > size || len > (size_t)(size - rel_offset)) return false;
    if (!len) return true;
    const esp_err_t err = esp_partition_read(
        s_partition, (size_t)offset + rel_offset, dst, len);
    if (err != ESP_OK) {
        ESP_LOGE(FLOWER_DATA_LOG_TAG, "flower_data read %s failed err=%d",
                 name, (int)err);
        return false;
    }
    return true;
}
