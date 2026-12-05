/* Two-sector append-only journal: first 8 KiB of external W25Q64.
 * Each snapshot is CRC protected, committed last. The previous sector remains
 * intact until a verified newer record exists in the other sector. */
#include "CarStorage.h"
#include "CarConfig.h"
#include "CarProtocol.h"
#include <string.h>
#define MAGIC 0x43535431u
#define COMMIT 0x434F4D54u
#define RECORD_SIZE 64u
typedef struct {
    uint32_t magic, version, sequence;
    CarStoredData data;
    /* Progi zajmują pierwszy dawny wyraz reserved, który miał wartość 0. */
    uint32_t reserved[4];
    uint32_t crc, commit;
} Record;
/* Sprawdzenie rozmiaru rekordu podczas kompilacji, także w trybie C99. */
typedef char RecordSizeMustMatchStorageLayout[(sizeof(Record) == RECORD_SIZE) ? 1 : -1];
static W25Q_HandleTypeDef *device;
static CarStoredData current;
static uint32_t sequence, latestAddress;
static bool ready, haveRecord;
/** Oblicza CRC-32 z n bajtów bufora p na potrzeby weryfikacji rekordu. */
static uint32_t Crc(const uint8_t *p, uint32_t n)
{
    uint32_t crc = ~0u;
    while (n--) {
        crc ^= *p++;
        for (unsigned i = 0; i < 8; ++i) crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
    }
    return ~crc;
}
/** Sprawdza, czy wszystkie bajty rekordu r mają wartość skasowanej pamięci NOR (0xFF). */
static bool Empty(const Record *r)
{
    const uint8_t *p = (const uint8_t *)r;
    for (unsigned i = 0; i < sizeof(*r); ++i) if (p[i] != 0xFFu) return false;
    return true;
}
/** Sprawdza nagłówek, znacznik zakończenia zapisu, CRC i zakresy pól rekordu r. */
static bool ValidData(const CarStoredData *data)
{
    return data->stopSeconds >= CAR_MIN_STOP_SECONDS && data->stopSeconds <= CAR_MAX_STOP_SECONDS &&
           data->bootCounter <= 0xFFFFFFu && data->rootInitialized <= 1u &&
           ((!data->runningMv && !data->stoppedMv) ||
            Car_ThresholdsValid(data->runningMv, data->stoppedMv));
}

static bool Valid(const Record *r)
{
    return r->magic == MAGIC && r->version == 1u && r->commit == COMMIT &&
           r->sequence != 0u && r->crc == Crc((const uint8_t *)r, sizeof(*r)-8u) &&
           ValidData(&r->data);
}
/** Odtwarza najnowszy poprawny rekord. NULL wybiera ustawienia domyślne w RAM. */
bool CarStorage_Init(W25Q_HandleTypeDef *flash)
{
    device = NULL; ready = false; haveRecord = false; sequence = 0u;
    bool allEmpty = true;
    for (uint32_t addr = 0; flash && addr < 2u*W25Q64_SECTOR_SIZE; addr += RECORD_SIZE) {
        Record r;
        if (!W25Q_Read(flash, addr, (uint8_t *)&r, sizeof(r))) return false;
        if (!Empty(&r)) allEmpty = false;
        if (Valid(&r) && (!haveRecord || r.sequence > sequence)) {
            sequence = r.sequence; current = r.data; latestAddress = addr; haveRecord = true;
        }
    }
    /* Never silently reset boot/replay counters on corrupt, nonblank media. */
    if (!haveRecord && !allEmpty) return false;
    if (!haveRecord) {
        memset(&current, 0, sizeof(current));
        current.stopSeconds = CAR_DEFAULT_STOP_SECONDS;
    }
    if (!current.runningMv && !current.stoppedMv) {
        current.runningMv = CAR_DEFAULT_RUNNING_MV;
        current.stoppedMv = CAR_DEFAULT_STOPPED_MV;
    }
    device = flash;
    ready = true;
    return true;
}
/** Udostępnia do odczytu bieżącą kopię danych w RAM, przygotowaną przez CarStorage_Init(). */
const CarStoredData *CarStorage_Get(void) { return &current; }
/** Kopia danych pozostaje dostępna w RAM po przejściu w tryb awaryjny. */
bool CarStorage_Ready(void) { return ready; }
bool CarStorage_IsPersistent(void) { return device != NULL; }
void CarStorage_UseRam(void) { device = NULL; }

/** Dopisuje i weryfikuje pełny rekord w W25Q64. */
static bool SavePersistent(const CarStoredData *data)
{
    if (sequence == UINT32_MAX) return false;
    uint32_t sector = haveRecord ? latestAddress & ~(W25Q64_SECTOR_SIZE-1u) : 0u;
    uint32_t addr = haveRecord ? latestAddress + RECORD_SIZE : 0u;
    Record r;
    /* Skip torn records; never program over non-erased bytes. */
    while (addr < sector + W25Q64_SECTOR_SIZE) {
        if (!W25Q_Read(device, addr, (uint8_t *)&r, sizeof(r))) return false;
        if (Empty(&r)) break;
        addr += RECORD_SIZE;
    }
    if (addr >= sector + W25Q64_SECTOR_SIZE) {
        addr = sector ^ W25Q64_SECTOR_SIZE;
        if (!W25Q_EraseSector(device, addr)) return false;
    }
    memset(&r, 0, sizeof(r));
    r.magic = MAGIC; r.version = 1u; r.sequence = sequence + 1u; r.data = *data;
    r.crc = Crc((const uint8_t *)&r, sizeof(r)-8u); r.commit = COMMIT;
    /* Znacznik commit zapisujemy osobno na końcu. Po zaniku zasilania skanowanie
     * pomija rekord bez poprawnego znacznika. */
    if (!W25Q_Write(device, addr, (const uint8_t *)&r, sizeof(r)-4u) ||
        !W25Q_Write(device, addr+sizeof(r)-4u, (const uint8_t *)&r.commit, 4u)) return false;
    Record check;
    if (!W25Q_Read(device, addr, (uint8_t *)&check, sizeof(check)) || memcmp(&check, &r, sizeof(r))) return false;
    sequence = r.sequence; latestAddress = addr; haveRecord = true;
    return true;
}

/** Ponawia nieudany zapis i po drugim błędzie zachowuje dane wyłącznie w RAM. */
bool CarStorage_Save(const CarStoredData *data)
{
    if (!ready || !data || !ValidData(data)) return false;
    if (CarStorage_IsPersistent() && !SavePersistent(data) && !SavePersistent(data)) {
        CarStorage_UseRam();
    }
    current = *data;
    return true;
}
