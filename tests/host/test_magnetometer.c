#include <assert.h>
#include <stdint.h>
#include <string.h>

/* Two flash pages. Fail before a chosen erase or halfword program. */
static uint8_t pages[2048];
static int unlocked, budget;
enum { FLASH_COMPLETE = 1, FLASH_FLAG_EOP = 2, FLASH_FLAG_PGERR = 4,
       FLASH_FLAG_WRPRTERR = 8 };

static uint8_t *page_at(uint32_t address)
{
    assert(address >= 0x0800f800u && address < 0x08010000u);
    return pages + (address - 0x0800f800u);
}

#define read_record(addr, out) memcpy((out), page_at(addr), sizeof(*(out)))
static void FLASH_Unlock(void) { assert(!unlocked); unlocked = 1; }
static void FLASH_Lock(void) { assert(unlocked); unlocked = 0; }
static void FLASH_ClearFlag(unsigned flags) { assert(unlocked && flags == 14); }

static int FLASH_ErasePage(uint32_t addr)
{
    assert(unlocked && !(addr % 1024));
    if (budget-- <= 0) return 0;
    memset(page_at(addr), 0xff, 1024);
    return FLASH_COMPLETE;
}

static int FLASH_ProgramHalfWord(uint32_t addr, uint16_t value)
{
    uint8_t *ptr = page_at(addr);
    assert(unlocked && !(addr % 2) && ptr[0] == 255 && ptr[1] == 255);
    if (budget-- <= 0) return 0;
    ptr[0] = (uint8_t)value;
    ptr[1] = (uint8_t)(value >> 8);
    return FLASH_COMPLETE;
}

#include "mag_storage.c"
#include "magnetometer.c"

static void storage_test(void)
{
    MagCalibration a = {{10, -20, 30}, {1, 1, 1}}, b = a, loaded;
    MagRecord record;
    int cut;
    b.offset[1] = 50;
    memset(pages, 255, sizeof(pages));
    assert(!mag_load(&loaded));
    budget = 21;
    assert(mag_save(&a) && !unlocked && budget == 0);
    for (cut = 0; cut < 21; ++cut) {
        budget = cut;
        assert(!mag_save(&b) && !unlocked);
        assert(mag_load(&loaded) && !memcmp(&loaded, &a, sizeof(a)));
    }
    budget = 21;
    assert(mag_save(&b) && mag_load(&loaded) && loaded.offset[1] == 50);
    pages[1024 + 16] ^= 1; /* bad payload */
    assert(mag_load(&loaded) && loaded.offset[1] == -20);
    pages[1024 + 16] ^= 1;
    pages[1024 + 8] ^= 1; /* bad generation */
    assert(mag_load(&loaded) && loaded.offset[1] == -20);
    read_record(FIRST_PAGE, &record);
    record.schema = 0x2001;
    record.header_crc = crc16((uint8_t *)&record + 4, 8);
    memcpy(pages, &record, sizeof(record));
    assert(!mag_load(&loaded));
    record.schema = SCHEMA;
    record.generation = UINT32_MAX;
    record.header_crc = crc16((uint8_t *)&record + 4, 8);
    memcpy(pages, &record, sizeof(record));
    budget = 21;
    assert(mag_save(&b) && mag_load(&loaded) && loaded.offset[1] == 50);
    a.scale[0] = NAN;
    assert(!mag_save(&a) && !unlocked);
}

static void calibration_test(void)
{
    const int16_t lo[] = {-90, -180, -270}, hi[] = {110, 220, 330};
    const int16_t north[] = {10, -180, 30};
    MagnetometerData data = {0};
    MagCalibration saved;
    unsigned i, pass;
    TickType_t start = UINT32_MAX - 10000u;
    calibration_edge(1); /* startup high or release without a falling edge */
    assert(!calibration_pending);
    calibration_edge(0);
    assert(!calibration_pending);
    calibration_edge(1);
    assert(calibration_pending);
    calibration_pending = 0;
    begin_calibration(start);
    calibration_edge(0);
    calibration_edge(1);
    assert(!calibration_pending);
    assert(!update_magnetometer(MAG_OVERFLOW, NULL, start + 10, &data));
    assert(!update_magnetometer(MAG_NEW, hi, start + 19999, &data));
    assert(calibrating && samples == 1);
    assert(!update_magnetometer(MAG_IO_ERROR, NULL, start + 20000, &data));
    assert(!calibrating && calibration_errors == 1);
    for (pass = 0; pass < 3; ++pass) {
        begin_calibration(0);
        budget = pass == 1 ? 10 : 21;
        for (i = 0; i < 40; ++i) {
            const int16_t *v = (pass && (i & 1)) ? lo : hi;
            assert(!update_magnetometer(MAG_NEW, v, i * 20, &data));
        }
        assert(!update_magnetometer(MAG_NOT_READY, NULL, 20000, &data));
        assert(!calibrating);
        if (pass < 2) assert(active.offset[0] == 0 && active.scale[0] == 1);
    }
    assert(calibration_errors == 2 && flash_errors == 1 && calibration_successes == 1);
    assert(mag_load(&saved) && !memcmp(&saved, &active, sizeof(active)));
    assert(active.offset[0] == 10 && active.scale[0] == 2);
    assert(update_magnetometer(MAG_NEW, north, 20020, &data));
    assert(data.mag_x == 0 && data.mag_y == -200 && data.mag_z == 0);
    assert(fabsf(data.heading_deg - 270) < 0.001f);
    assert(!update_magnetometer(MAG_NOT_READY, NULL, 20030, &data));
    assert(!update_magnetometer(MAG_OVERFLOW, NULL, 20040, &data));
    assert(correct(INT16_MAX, 0) == INT16_MAX && correct(INT16_MIN, 0) == INT16_MIN);
}

int main(void)
{
    storage_test();
    calibration_test();
    return 0;
}
