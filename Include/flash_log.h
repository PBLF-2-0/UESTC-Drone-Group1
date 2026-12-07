#ifndef FLASH_LOG_H
#define FLASH_LOG_H

#include "w25q128.h"

enum {
    FLASH_LOG_SECTORS = 16u,
    FLASH_LOG_RECENT = 16u,
    FLASH_LOG_BASE = W25Q128_SIZE - (FLASH_LOG_SECTORS + 1u) * W25Q128_SECTOR_SIZE,
    FLASH_LOG_END = W25Q128_SIZE - W25Q128_SECTOR_SIZE
};

enum log_kind { LOG_BOOT = 1u, LOG_HEARTBEAT = 2u, LOG_MOTOR_CHANGE = 3u, LOG_STAGE = 4u };

struct flash_log_record {
    uint32_t magic, sequence, kind, uptime_ms;
    uint32_t reset_flags, panic_code, cfsr, hfsr;
    uint32_t input_count, motor_count, oled_count, motor_mask;
    uint32_t dshot_errors, vdda_mv, vin_mv, crc32;
};

/* Sole caller is the board Flash task. Index 0 is the newest valid record. */
struct flash_log_ref { uint32_t address, sequence; };
enum flash_result flash_log_open(void);
enum flash_result flash_log_append(struct flash_log_record *record);
unsigned flash_log_recent_count(void);
enum flash_result flash_log_recent(unsigned index, struct flash_log_record *record);
unsigned flash_log_snapshot(struct flash_log_ref refs[FLASH_LOG_RECENT]);
/* Same export limit; preserve up to eight recent stage transitions. */
unsigned flash_log_export(struct flash_log_ref refs[FLASH_LOG_RECENT]);
enum flash_result flash_log_read_ref(struct flash_log_ref ref, struct flash_log_record *record);

#endif
