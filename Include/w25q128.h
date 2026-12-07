#ifndef W25Q128_H
#define W25Q128_H

#include <stddef.h>
#include <stdint.h>

enum {
    W25Q128_JEDEC_ID = 0xef4018u,
    W25Q128_SIZE = 16u * 1024u * 1024u,
    W25Q128_PAGE_SIZE = 256u,
    W25Q128_SECTOR_SIZE = 4096u
};

enum flash_result {
    FLASH_OK, FLASH_ARGUMENT, FLASH_IN_USE, FLASH_IO, FLASH_WRONG_ID,
    FLASH_TIMEOUT, FLASH_PROTECTED, FLASH_NEEDS_ERASE, FLASH_VERIFY,
    FLASH_NOT_READY, FLASH_TEST_NOT_EMPTY
};

/* Task context only. A failed program or erase can leave the target partially changed. */
enum flash_result w25q128_probe(uint32_t *jedec_id);
enum flash_result w25q128_read(uint32_t address, void *data, size_t length);
enum flash_result w25q128_program_page(uint32_t address, const void *data, size_t length);
/* Same without the blank pre-read and the read-back (record rows only). */
enum flash_result w25q128_program_page_unverified(uint32_t address, const void *data, size_t length);
enum flash_result w25q128_erase_sector(uint32_t address);

#endif
