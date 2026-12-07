#include "flash_log.h"
#include <stdbool.h>
#include <stddef.h>

enum {
    RECORD_MAGIC = 0x31474f4cu, /* LOG1 */
    RECORDS_PER_SECTOR = W25Q128_SECTOR_SIZE / sizeof(struct flash_log_record),
    RECORDS_PER_PAGE = W25Q128_PAGE_SIZE / sizeof(struct flash_log_record)
};

_Static_assert(sizeof(struct flash_log_record) == 64u, "Flash log on-media record size");
_Static_assert(W25Q128_PAGE_SIZE % sizeof(struct flash_log_record) == 0u, "Page-aligned records");

struct sector_state { unsigned next_slot; bool usable; };
static struct sector_state sectors[FLASH_LOG_SECTORS];
static struct flash_log_ref recent[FLASH_LOG_RECENT];
enum { RESERVED_EVENTS = 8u };
static struct flash_log_ref events[RESERVED_EVENTS];
static unsigned event_count;
static unsigned recent_count, current_sector;
static uint32_t next_sequence;
static bool opened;

static uint32_t sector_address(unsigned sector)
{
    return FLASH_LOG_BASE + sector * W25Q128_SECTOR_SIZE;
}

static unsigned sector_number(uint32_t address)
{
    return (address - FLASH_LOG_BASE) / W25Q128_SECTOR_SIZE;
}

static uint32_t checksum(const struct flash_log_record *record)
{
    /* Reflected LOG1 CRC-32. Four-bit table occupies 64 bytes of program Flash. */
    static const uint32_t nibble[16] = {
        0x00000000u, 0x1db71064u, 0x3b6e20c8u, 0x26d930acu,
        0x76dc4190u, 0x6b6b51f4u, 0x4db26158u, 0x5005713cu,
        0xedb88320u, 0xf00f9344u, 0xd6d6a3e8u, 0xcb61b38cu,
        0x9b64c2b0u, 0x86d3d2d4u, 0xa00ae278u, 0xbdbdf21cu
    };
    const uint8_t *bytes = (const uint8_t *)record;
    uint32_t crc = UINT32_MAX;
    for (size_t i = 0; i < offsetof(struct flash_log_record, crc32); ++i) {
        crc ^= bytes[i];
        crc = (crc >> 4) ^ nibble[crc & 15u];
        crc = (crc >> 4) ^ nibble[crc & 15u];
    }
    return ~crc;
}

static bool valid(const struct flash_log_record *record)
{
    return record->magic == RECORD_MAGIC && record->kind >= LOG_BOOT &&
        record->kind <= LOG_STAGE && record->crc32 == checksum(record);
}

static bool blank(const struct flash_log_record *record)
{
    const uint8_t *bytes = (const uint8_t *)record;
    for (size_t i = 0; i < sizeof *record; ++i)
        if (bytes[i] != 0xffu) return false;
    return true;
}

static bool newer(uint32_t sequence, uint32_t previous)
{
    const uint32_t distance = sequence - previous;
    return distance != 0u && distance < 0x80000000u;
}

static void insert(struct flash_log_ref *list, unsigned *count, unsigned capacity,
                   struct flash_log_ref item)
{
    unsigned index = 0;
    while (index < *count && !newer(item.sequence,list[index].sequence)) {
        if (list[index].sequence == item.sequence) return;
        ++index;
    }
    if (index == capacity) return;
    if (*count < capacity) ++*count;
    for (unsigned i = *count - 1u; i > index; --i) list[i]=list[i-1u];
    list[index]=item;
}

static void remember(uint32_t address, const struct flash_log_record *record)
{
    const struct flash_log_ref item={address,record->sequence};
    insert(recent,&recent_count,FLASH_LOG_RECENT,item);
    if (record->kind==LOG_STAGE) insert(events,&event_count,RESERVED_EVENTS,item);
}

static void forget_sector(unsigned sector)
{
    unsigned keep = 0;
    for (unsigned i = 0; i < recent_count; ++i) {
        if (sector_number(recent[i].address) != sector) recent[keep++] = recent[i];
    }
    recent_count = keep;
    keep=0;
    for (unsigned i=0;i<event_count;i++)
        if (sector_number(events[i].address)!=sector) events[keep++]=events[i];
    event_count=keep;
}

static enum flash_result scan_sector(unsigned sector)
{
    struct flash_log_record page[RECORDS_PER_PAGE];
    unsigned next = 0;
    bool owned = false;
    const uint32_t start = sector_address(sector);
    for (unsigned slot = 0; slot < RECORDS_PER_SECTOR; slot += RECORDS_PER_PAGE) {
        const enum flash_result result = w25q128_read(start + slot * sizeof page[0], page, sizeof page);
        if (result != FLASH_OK) return result;
        for (unsigned i = 0; i < RECORDS_PER_PAGE; ++i) {
            const unsigned record_slot = slot + i;
            if (!blank(&page[i])) next = record_slot + 1u;
            if (valid(&page[i])) {
                owned = true;
                remember(start + record_slot * sizeof page[0], &page[i]);
            }
        }
    }
    /* A nonempty sector without a valid LOG1 record may contain unrelated data. */
    sectors[sector] = (struct sector_state){next, owned || !next};
    return FLASH_OK;
}

enum flash_result flash_log_open(void)
{
    opened = false;
    recent_count = event_count = 0;
    next_sequence = 1u;
    current_sector = FLASH_LOG_SECTORS;
    for (unsigned sector = 0; sector < FLASH_LOG_SECTORS; ++sector) {
        const enum flash_result result = scan_sector(sector);
        if (result != FLASH_OK) return result;
        if (sectors[sector].usable && current_sector == FLASH_LOG_SECTORS) current_sector = sector;
    }
    if (recent_count) {
        current_sector = sector_number(recent[0].address);
        next_sequence = recent[0].sequence + 1u;
    }
    if (current_sector == FLASH_LOG_SECTORS) return FLASH_PROTECTED;
    opened = true;
    return FLASH_OK;
}

static enum flash_result advance_sector(void)
{
    /* Keep the current sector intact while creating space in another one. */
    for (unsigned offset = 1u; offset < FLASH_LOG_SECTORS; ++offset) {
        const unsigned sector = (current_sector + offset) % FLASH_LOG_SECTORS;
        if (!sectors[sector].usable) continue;
        if (sectors[sector].next_slot) {
            const enum flash_result result = w25q128_erase_sector(sector_address(sector));
            forget_sector(sector);
            if (result != FLASH_OK) {
                sectors[sector].usable = false;
                return result;
            }
        }
        sectors[sector].next_slot = 0u;
        current_sector = sector;
        return FLASH_OK;
    }
    return FLASH_PROTECTED;
}

enum flash_result flash_log_append(struct flash_log_record *record)
{
    if (!opened) return FLASH_NOT_READY;
    if (!record || record->kind < LOG_BOOT || record->kind > LOG_STAGE) return FLASH_ARGUMENT;
    if (sectors[current_sector].next_slot >= RECORDS_PER_SECTOR) {
        const enum flash_result result = advance_sector();
        if (result != FLASH_OK) return result;
    }
    const unsigned slot = sectors[current_sector].next_slot++;
    const uint32_t address = sector_address(current_sector) + slot * sizeof *record;
    record->magic = RECORD_MAGIC;
    record->sequence = next_sequence++;
    record->crc32 = checksum(record);
    const enum flash_result result = w25q128_program_page(address, record, sizeof *record);
    if (result == FLASH_OK) remember(address,record);
    return result;
}

unsigned flash_log_recent_count(void) { return opened ? recent_count : 0u; }

enum flash_result flash_log_recent(unsigned index, struct flash_log_record *record)
{
    if (!opened) return FLASH_NOT_READY;
    if (!record || index >= recent_count) return FLASH_ARGUMENT;
    return flash_log_read_ref(recent[index], record);
}

unsigned flash_log_snapshot(struct flash_log_ref refs[FLASH_LOG_RECENT])
{
    const unsigned count = flash_log_recent_count();
    for (unsigned i = 0; i < count; ++i) refs[i] = recent[i];
    return count;
}

unsigned flash_log_export(struct flash_log_ref refs[FLASH_LOG_RECENT])
{
    if (!opened) return 0;
    unsigned count=0;
    for (unsigned i=0;i<event_count;i++) refs[count++]=events[i];
    for (unsigned i=0;i<recent_count && count<FLASH_LOG_RECENT;i++)
        insert(refs,&count,FLASH_LOG_RECENT,recent[i]);
    return count;
}

enum flash_result flash_log_read_ref(struct flash_log_ref ref, struct flash_log_record *record)
{
    if (!opened) return FLASH_NOT_READY;
    if (!record || ref.address < FLASH_LOG_BASE || ref.address >= FLASH_LOG_END ||
        ref.address % sizeof *record) return FLASH_ARGUMENT;
    const enum flash_result result = w25q128_read(ref.address, record, sizeof *record);
    if (result != FLASH_OK) return result;
    return valid(record) && record->sequence == ref.sequence ? FLASH_OK : FLASH_VERIFY;
}
