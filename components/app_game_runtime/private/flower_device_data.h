// SPDX-License-Identifier: Apache-2.0
/* Device-only reader for the external flower_res data partition container
 * built by tools/build_data_partition.py. The application image keeps only
 * code and small rodata; large runtime assets live in this writable data
 * partition and are copied into PSRAM on demand by the device loaders. */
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

/* Read len bytes starting at rel_offset within the named entry. */
bool flower_device_data_read(const char *name, uint32_t rel_offset, void *dst,
                             size_t len);

#ifdef __cplusplus
}
#endif
