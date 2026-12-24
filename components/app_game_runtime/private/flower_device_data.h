// SPDX-License-Identifier: Apache-2.0
/* Device-only reader for the external flower_res data partition container
 * built by tools/build_data_partition.py. The application image keeps only
 * code and small rodata; large runtime assets live in this writable data
 * partition. The partition is memory-mapped once at boot so device loaders
 * can decode/read directly from the flash mapping; a read fallback keeps
 * working if mapping is unavailable. */
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define FLOWER_DATA_PARTITION_LABEL "flower_res"
#define FLOWER_DATA_PARTITION_SUBTYPE 0x40
#define FLOWER_DATA_MAGIC 0x31444C46u /* "FLD1" */
#define FLOWER_DATA_VERSION 1u
#define FLOWER_DATA_MAX_ENTRIES 8u
#define FLOWER_DATA_NAME_LEN 32u
#define FLOWER_DATA_ALIGN 4096u

/* Resolve a container entry by name. Returns false when the partition or
 * entry is missing/corrupt. Boot-time init path only; no locking. */
bool flower_device_data_lookup(const char *name, uint32_t *offset, uint32_t *size);

/* Return the memory-mapped pointer and size of the named entry. The pointer is
 * valid until flower_device_data_unmap() or flower_device_data_shutdown().
 * Returns false when the entry is missing or lies outside the current
 * partition mapping (callers then use flower_device_data_read). */
bool flower_device_data_ptr(const char *name, const void **data, uint32_t *size);

/* Read len bytes starting at rel_offset within the named entry. Uses the
 * mapping when available and falls back to esp_partition_read otherwise. */
bool flower_device_data_read(const char *name, uint32_t rel_offset, void *dst,
                             size_t len);

/* Release the partition mapping while keeping the partition handle and the
 * container header/entry table valid for read fallback. Returns true when no
 * mapping remains (including when it was already unmapped). */
bool flower_device_data_unmap(void);

/* Re-map the partition from offset 0 with len bytes (0 or > partition size
 * maps the whole partition), rounded up to 64 KiB and capped to the partition
 * size. Keeps the existing mapping if one is active. */
bool flower_device_data_remap_len(uint32_t len);

/* Release the partition mapping and reset cached container state. */
void flower_device_data_shutdown(void);

#ifdef __cplusplus
}
#endif
