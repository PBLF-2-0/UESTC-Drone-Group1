#ifndef BOARD_FLASH_H
#define BOARD_FLASH_H

#include <stdint.h>
#include <stdbool.h>

enum { BOARD_FLASH_TEST_REQUEST = 0x46313238u };
/* Priority of the board Flash task (board_flash.c; main.c orders the rest). */
enum { BOARD_FLASH_PRIO = 10u };

struct board_flash_observation {
    uint32_t jedec_id, probe_result, probe_done, task_error;
    uint32_t test_request, test_runs, test_result, restore_result;
    uint32_t read_result, first_word;
    uint32_t log_ready, log_result, log_writes, log_sequence, log_request;
};

struct flash_log_record;
struct stage_log_event;
extern volatile struct board_flash_observation g_board_flash;
extern volatile bool g_pid_archive_ready;
void board_flash_start(void);
void board_flash_snapshot(struct flash_log_record *record);
void board_flash_stage_event(const struct stage_log_event *event);

/* Persistent settings, motor task side. boot() returns true once the flash task
 * has resolved the boot copy (loaded, defaults, rejected or no Flash). */
struct board_settings;
bool board_flash_settings_boot(struct board_settings *settings, uint8_t *source, uint32_t *sequence);
/* Queue one packed copy for the flash task; generation identifies the request. */
void board_flash_settings_request(const uint8_t *payload, uint32_t generation);
/* True when the request with this generation has finished. */
bool board_flash_settings_done(uint32_t generation, uint16_t *result, uint32_t *sequence);

#endif
