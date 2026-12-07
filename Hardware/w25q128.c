#include "w25q128.h"
#include "spi3_flash_bus.h"
#include "ucos_ii.h"

enum {
    READ_ID = 0x9f, READ_STATUS = 0x05, READ_DATA = 0x03,
    WRITE_ENABLE = 0x06, WRITE_DISABLE = 0x04, PROGRAM_PAGE = 0x02, ERASE_SECTOR = 0x20,
    BUSY = 1u, WRITE_LATCH = 2u, PROGRAM_TIMEOUT_MS = 10u, ERASE_TIMEOUT_MS = 500u
};

static bool owned, present;

static bool claim(void)
{
    OS_CPU_SR cpu_sr;
    OS_ENTER_CRITICAL();
    const bool available = !owned;
    if (available) owned = true;
    OS_EXIT_CRITICAL();
    return available;
}

static enum flash_result release(enum flash_result result)
{
    OS_CPU_SR cpu_sr;
    OS_ENTER_CRITICAL();
    owned = false;
    OS_EXIT_CRITICAL();
    return result;
}

static enum flash_result finish_frame(bool transferred)
{
    const bool idle = spi3_flash_release();
    return idle && transferred ? FLASH_OK : FLASH_IO;
}

static enum flash_result read_status(uint8_t *status)
{
    spi3_flash_select();
    return finish_frame(spi3_flash_exchange(READ_STATUS, NULL) &&
                        spi3_flash_exchange(0xffu, status));
}

static enum flash_result wait_ready(unsigned timeout_ms, uint8_t *status)
{
    const uint32_t start = OSTimeGet();
    for (unsigned polls = 0; polls <= timeout_ms; ++polls) {
        const enum flash_result result = read_status(status);
        if (result != FLASH_OK || !(*status & BUSY)) return result;
        if (OSTimeGet() - start >= timeout_ms || polls == timeout_ms) break;
        OSTimeDly(1u);
    }
    return FLASH_TIMEOUT;
}

static enum flash_result command(uint8_t opcode)
{
    spi3_flash_select();
    return finish_frame(spi3_flash_exchange(opcode, NULL));
}

static bool send_address(uint8_t opcode, uint32_t address)
{
    return spi3_flash_exchange(opcode, NULL) &&
           spi3_flash_exchange((uint8_t)(address >> 16), NULL) &&
           spi3_flash_exchange((uint8_t)(address >> 8), NULL) &&
           spi3_flash_exchange((uint8_t)address, NULL);
}

static enum flash_result read_data(uint32_t address, uint8_t *data, size_t length)
{
    spi3_flash_select();
    bool ok = send_address(READ_DATA, address);
    for (size_t i = 0; ok && i < length; ++i) ok = spi3_flash_exchange(0xffu, &data[i]);
    return finish_frame(ok);
}

static bool valid_span(uint32_t address, size_t length)
{
    return address < W25Q128_SIZE && length <= W25Q128_SIZE - address;
}

enum flash_result w25q128_probe(uint32_t *jedec_id)
{
    if (!jedec_id) return FLASH_ARGUMENT;
    if (!claim()) return FLASH_IN_USE;
    OS_CPU_SR cpu_sr;
    OS_ENTER_CRITICAL();
    spi3_flash_init();
    OS_EXIT_CRITICAL();
    uint8_t status;
    /* A core reset can leave an external sector erase in progress. */
    enum flash_result result = wait_ready(ERASE_TIMEOUT_MS, &status);
    *jedec_id = 0;
    if (result == FLASH_OK) {
        uint8_t id[3] = {0};
        spi3_flash_select();
        bool ok = spi3_flash_exchange(READ_ID, NULL);
        for (unsigned i = 0; ok && i < sizeof id; ++i) ok = spi3_flash_exchange(0xffu, &id[i]);
        result = finish_frame(ok);
        if (result == FLASH_OK) {
            *jedec_id = ((uint32_t)id[0] << 16) | ((uint32_t)id[1] << 8) | id[2];
            if (*jedec_id != W25Q128_JEDEC_ID) result = FLASH_WRONG_ID;
        }
    }
    present = result == FLASH_OK;
    return release(result);
}

enum flash_result w25q128_read(uint32_t address, void *data, size_t length)
{
    if ((!data && length) || !valid_span(address, length)) return FLASH_ARGUMENT;
    if (!claim()) return FLASH_IN_USE;
    uint8_t status;
    enum flash_result result = present ? wait_ready(ERASE_TIMEOUT_MS, &status) : FLASH_NOT_READY;
    if (result == FLASH_OK && length) result = read_data(address, data, length);
    return release(result);
}

static enum flash_result mutate(uint8_t opcode, uint32_t address, const uint8_t *data,
                                size_t length, unsigned timeout_ms)
{
    uint8_t status;
    enum flash_result result = command(WRITE_ENABLE);
    if (result == FLASH_OK) result = read_status(&status);
    if (result == FLASH_OK && (status & WRITE_LATCH) == 0u) result = FLASH_PROTECTED;
    if (result == FLASH_OK) {
        spi3_flash_select();
        bool ok = send_address(opcode, address);
        for (size_t i = 0; ok && i < length; ++i) ok = spi3_flash_exchange(data[i], NULL);
        result = finish_frame(ok);
    }
    if (result == FLASH_OK) result = wait_ready(timeout_ms, &status);
    if (result == FLASH_OK && (status & WRITE_LATCH) != 0u) result = FLASH_PROTECTED;
    if (result != FLASH_OK) (void)command(WRITE_DISABLE);
    return result;
}

static enum flash_result program(uint32_t address, const void *data, size_t length, bool verify)
{
    if (!data || !length || !valid_span(address, length) ||
        length > W25Q128_PAGE_SIZE - address % W25Q128_PAGE_SIZE) return FLASH_ARGUMENT;
    if (!claim()) return FLASH_IN_USE;
    uint8_t status, page[W25Q128_PAGE_SIZE];
    const uint8_t *input = data;
    enum flash_result result = present ? wait_ready(ERASE_TIMEOUT_MS, &status) : FLASH_NOT_READY;
    if (verify && result == FLASH_OK) result = read_data(address, page, length);
    for (size_t i = 0; verify && result == FLASH_OK && i < length; ++i) {
        if ((page[i] & input[i]) != input[i]) result = FLASH_NEEDS_ERASE;
    }
    if (result == FLASH_OK) result = mutate(PROGRAM_PAGE, address, input, length, PROGRAM_TIMEOUT_MS);
    if (verify && result == FLASH_OK) result = read_data(address, page, length);
    for (size_t i = 0; verify && result == FLASH_OK && i < length; ++i) {
        if (page[i] != input[i]) result = FLASH_VERIFY;
    }
    return release(result);
}

enum flash_result w25q128_program_page(uint32_t address, const void *data, size_t length)
{
    return program(address, data, length, true);
}

/* Unverified page program for pre-erased flight-record sectors (directory
 * pages, tags and marks continue to use verified w25q128_program_page). */
enum flash_result w25q128_program_page_unverified(uint32_t address, const void *data, size_t length)
{
    return program(address, data, length, false);
}

enum flash_result w25q128_erase_sector(uint32_t address)
{
    if (!valid_span(address, W25Q128_SECTOR_SIZE) || address % W25Q128_SECTOR_SIZE)
        return FLASH_ARGUMENT;
    if (!claim()) return FLASH_IN_USE;
    uint8_t status;
    enum flash_result result = present ? wait_ready(ERASE_TIMEOUT_MS, &status) : FLASH_NOT_READY;
    if (result == FLASH_OK) result = mutate(ERASE_SECTOR, address, NULL, 0u, ERASE_TIMEOUT_MS);
    return release(result);
}
