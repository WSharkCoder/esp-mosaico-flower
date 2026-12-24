// SPDX-License-Identifier: Apache-2.0
/* Device-only reader for the flower_res data partition container.
 *
 * Container layout (little-endian, built by tools/build_data_partition.py):
 *   0x0000  header: magic "FLD1", u16 version, u16 entry_count,
 *           u32 total_size, u32 table_offset, 16 reserved bytes
 *   table   entry_count x { char name[32], u32 offset, u32 size,
 *                           u32 crc32, u32 reserved }
 *   0x1000  payloads aligned to 4 KiB
 * The partition is mapped into the data address space once when opened and
 * the map is kept until shutdown, so callers read payloads with normal cached
 * loads instead of slow esp_partition_read() calls. If mapping fails, a
 * warning is logged and the reader falls back to esp_partition_read(). */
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
static const uint8_t *s_map_base;
static esp_partition_mmap_handle_t s_map_handle;
static uint32_t s_map_len;
static bool s_mapped;
static flower_data_header_t s_header;
static flower_data_entry_t s_entries[FLOWER_DATA_MAX_ENTRIES];
static bool s_ready;
static bool s_attempted;
static bool s_mapped_logged;

static void release_mapping(void)
{
    if (s_mapped) {
        esp_partition_munmap(s_map_handle);
        s_mapped = false;
    }
    s_map_base = NULL;
    s_map_handle = 0;
    s_map_len = 0;
}

static esp_err_t read_raw(uint32_t offset, void *dst, size_t len)
{
    if (s_mapped) {
        if ((uint64_t)offset + (uint64_t)len > s_partition->size) {
            return ESP_ERR_INVALID_SIZE;
        }
        if ((uint64_t)offset + (uint64_t)len <= s_map_len) {
            memcpy(dst, s_map_base + offset, len);
            return ESP_OK;
        }
    }
    return esp_partition_read(s_partition, offset, dst, len);
}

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
    /* Do NOT add ESP_PARTITION_MMAP_BLOCKS_WRITE here: without it the mapping
     * is permanent and spi_flash_mmap releases the mmap lock immediately, so
     * the mapping stays readable while flash writes/erases proceed. With
     * BLOCKS_WRITE the lock is held until munmap, blocking every later flash
     * write (OTA health, NVS) and deadlocking the main task. */
    const void *map_base = NULL;
    esp_partition_mmap_handle_t map_handle = 0;
    esp_err_t map_err = esp_partition_mmap(
        s_partition, 0, s_partition->size,
        (esp_partition_mmap_flag_t)ESP_PARTITION_MMAP_DATA,
        &map_base, &map_handle);
    if (map_err == ESP_OK && map_base) {
        s_map_base = (const uint8_t *)map_base;
        s_map_handle = map_handle;
        s_map_len = s_partition->size;
        s_mapped = true;
        if (!s_mapped_logged) {
            s_mapped_logged = true;
            ESP_LOGI(FLOWER_DATA_LOG_TAG, "flower_data mapped base=%p size=%lu",
                     (void *)s_map_base, (unsigned long)s_partition->size);
        }
    } else {
        if (map_err == ESP_OK) {
            /* spi_flash_mmap can report success with a NULL pointer when the
             * physical range was already mapped; release its handle and use
             * the read fallback instead. */
            if (map_handle) esp_partition_munmap(map_handle);
            map_err = ESP_ERR_INVALID_STATE;
        }
        ESP_LOGW(FLOWER_DATA_LOG_TAG,
                 "flower_data mmap failed err=%d; using read fallback",
                 (int)map_err);
        s_map_base = NULL;
        s_map_handle = 0;
        s_map_len = 0;
        s_mapped = false;
    }
    if (read_raw(0, &s_header, sizeof(s_header)) != ESP_OK) {
        ESP_LOGE(FLOWER_DATA_LOG_TAG, "flower_data header read failed");
        release_mapping();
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
        release_mapping();
        return false;
    }
    for (uint32_t i = 0; i < s_header.entry_count; ++i) {
        const uint32_t entry_off = s_header.table_offset +
                                   i * (uint32_t)sizeof(flower_data_entry_t);
        if (read_raw(entry_off, &s_entries[i], sizeof(flower_data_entry_t)) !=
            ESP_OK) {
            ESP_LOGE(FLOWER_DATA_LOG_TAG, "flower_data table read failed");
            release_mapping();
            return false;
        }
        const flower_data_entry_t *entry = &s_entries[i];
        if (!memchr(entry->name, '\0', FLOWER_DATA_NAME_LEN) ||
            entry->size == 0u ||
            entry->offset % FLOWER_DATA_ALIGN != 0u ||
            entry->offset < FLOWER_DATA_ALIGN ||
            (uint64_t)entry->offset + entry->size > s_header.total_size) {
            ESP_LOGE(FLOWER_DATA_LOG_TAG, "flower_data bad entry %u", i);
            release_mapping();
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

bool flower_device_data_ptr(const char *name, const void **data, uint32_t *size)
{
    if (!name || !data || !open_container()) return false;
    if (!s_mapped || !s_map_base) return false;
    for (uint32_t i = 0; i < s_header.entry_count; ++i) {
        if (strcmp(s_entries[i].name, name) == 0) {
            const flower_data_entry_t *entry = &s_entries[i];
            if ((uint64_t)entry->offset + entry->size > s_map_len) return false;
            /* s_map_base is the partition start returned by the offset-0 mmap;
             * add entry->offset exactly once. */
            *data = s_map_base + entry->offset;
            if (size) *size = entry->size;
            return true;
        }
    }
    return false;
}

bool flower_device_data_unmap(void)
{
    if (!s_mapped) return true;
    esp_partition_munmap(s_map_handle);
    s_mapped = false;
    s_map_base = NULL;
    s_map_handle = 0;
    s_map_len = 0;
    ESP_LOGI(FLOWER_DATA_LOG_TAG, "flower_data unmapped");
    return true;
}

bool flower_device_data_remap_len(uint32_t len)
{
    if (s_mapped) return true;
    if (!s_partition) {
        ESP_LOGE(FLOWER_DATA_LOG_TAG, "flower_data remap failed err=%d",
                 (int)ESP_ERR_INVALID_STATE);
        return false;
    }
    const uint32_t part_size = s_partition->size;
    if (len == 0u || len > part_size) len = part_size;
    len = (len + 0xFFFFu) & ~0xFFFFu;
    if (len > part_size) len = part_size;
    const void *map_base = NULL;
    esp_partition_mmap_handle_t map_handle = 0;
    esp_err_t map_err = esp_partition_mmap(
        s_partition, 0, len,
        (esp_partition_mmap_flag_t)ESP_PARTITION_MMAP_DATA,
        &map_base, &map_handle);
    if (map_err == ESP_OK && map_base) {
        s_map_base = (const uint8_t *)map_base;
        s_map_handle = map_handle;
        s_map_len = len;
        s_mapped = true;
        ESP_LOGI(FLOWER_DATA_LOG_TAG, "flower_data remapped base=%p size=%lu",
                 (void *)s_map_base, (unsigned long)s_map_len);
        return true;
    }
    if (map_err == ESP_OK) {
        if (map_handle) esp_partition_munmap(map_handle);
        map_err = ESP_ERR_INVALID_STATE;
    }
    ESP_LOGE(FLOWER_DATA_LOG_TAG, "flower_data remap failed err=%d",
             (int)map_err);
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
    const esp_err_t err = read_raw(offset + rel_offset, dst, len);
    if (err != ESP_OK) {
        ESP_LOGE(FLOWER_DATA_LOG_TAG, "flower_data read %s failed err=%d",
                 name, (int)err);
        return false;
    }
    return true;
}

void flower_device_data_shutdown(void)
{
    release_mapping();
    s_partition = NULL;
    memset(&s_header, 0, sizeof(s_header));
    memset(s_entries, 0, sizeof(s_entries));
    s_ready = false;
    s_attempted = false;
}
