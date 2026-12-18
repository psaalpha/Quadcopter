#include "mag_storage.h"
#include <stdint.h>
#include <string.h>

#define FIRST_PAGE 0x0800f800u
#define PAGE_BYTES 1024u
#define MAGIC      0x51434647u
#define SCHEMA     0x2002u /* QMC5883P +/-2 G. Do not reuse legacy 0x2001 offsets. */

typedef struct {
    uint32_t magic;
    uint16_t schema, length;
    uint32_t generation;
    uint16_t payload_crc, header_crc;
    MagCalibration cal;
} MagRecord;

typedef char CheckRecordSize[sizeof(MagRecord) == 40 ? 1 : -1];

#ifdef QUADCOPTER_FREERTOS
#include "stm32f10x.h"

static void read_record(uint32_t address, MagRecord *out)
{
    memcpy(out, (const void *)address, sizeof(*out));
}
#endif

static uint16_t crc16(const void *data, unsigned length)
{
    const uint8_t *bytes = data;
    uint16_t crc = 0xffffu;
    unsigned i;
    while (length--) {
        crc ^= (uint16_t)*bytes++ << 8;
        for (i = 0; i < 8; ++i)
            crc = (uint16_t)((crc & 0x8000u) ? (crc << 1) ^ 0x1021u : (unsigned)crc << 1);
    }
    return crc;
}

int mag_calibration_valid(const MagCalibration *cal)
{
    unsigned i;
    for (i = 0; i < 3; ++i) {
        if (!(cal->offset[i] > -30000 && cal->offset[i] < 30000 &&
              cal->scale[i] >= 0.25f && cal->scale[i] <= 4.0f)) return 0;
    }
    return 1;
}

static int valid_record(const MagRecord *r)
{
    return r->magic == MAGIC && r->schema == SCHEMA && r->length == sizeof(r->cal)
        && r->header_crc == crc16((const uint8_t *)r + 4, 8)
        && r->payload_crc == crc16(&r->cal, sizeof(r->cal))
        && mag_calibration_valid(&r->cal);
}

/* Select by generation, including the transition from UINT32_MAX to zero. */
static uint32_t newest(MagRecord *record)
{
    MagRecord other;
    int a, b;
    read_record(FIRST_PAGE, record);
    read_record(FIRST_PAGE + PAGE_BYTES, &other);
    a = valid_record(record);
    b = valid_record(&other);
    if (b && (!a || (other.generation != record->generation &&
                     other.generation - record->generation < 0x80000000u))) {
        *record = other;
        return FIRST_PAGE + PAGE_BYTES;
    }
    return a ? FIRST_PAGE : 0;
}

int mag_load(MagCalibration *cal)
{
    MagRecord record;
    if (!newest(&record)) return 0;
    *cal = record.cal;
    return 1;
}

static int program_bytes(uint32_t address, const void *src, unsigned length)
{
    const uint8_t *bytes = src;
    unsigned i;
    for (i = 0; i < length; i += 2) {
        uint16_t value = (uint16_t)(bytes[i] | ((uint16_t)bytes[i + 1] << 8));
        if (FLASH_ProgramHalfWord(address + i, value) != FLASH_COMPLETE) return 0;
    }
    return 1;
}

/* Sole writer: MagnetometerTask. Synchronous bench save, no global IRQ mask. */
int mag_save(const MagCalibration *cal)
{
    MagRecord record, check;
    uint32_t current, target;
    int ok;
    if (!mag_calibration_valid(cal)) return 0;
    current = newest(&record);
    target = current == FIRST_PAGE ? FIRST_PAGE + PAGE_BYTES : FIRST_PAGE;
    record.generation = current ? record.generation + 1u : 1u;
    record.magic = MAGIC;
    record.schema = SCHEMA;
    record.length = sizeof(*cal);
    record.cal = *cal;
    record.payload_crc = crc16(&record.cal, sizeof(record.cal));
    record.header_crc = crc16((const uint8_t *)&record + 4, 8);

    /* Keep the old page intact. Only commit a complete, verified body. */
    FLASH_Unlock();
    FLASH_ClearFlag(FLASH_FLAG_EOP | FLASH_FLAG_PGERR | FLASH_FLAG_WRPRTERR);
    ok = FLASH_ErasePage(target) == FLASH_COMPLETE &&
         program_bytes(target + 4, (const uint8_t *)&record + 4, sizeof(record) - 4);
    if (ok) {
        read_record(target, &check);
        ok = memcmp((const uint8_t *)&check + 4, (const uint8_t *)&record + 4,
                    sizeof(record) - 4) == 0 &&
             program_bytes(target, &record.magic, sizeof(record.magic));
    }
    FLASH_Lock();
    if (!ok) return 0;
    read_record(target, &check);
    return valid_record(&check) && memcmp(&check, &record, sizeof(check)) == 0;
}
