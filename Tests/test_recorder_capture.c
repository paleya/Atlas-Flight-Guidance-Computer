/* Exercise real register decoders, CSV formatting and FatFs with simulated conversions. */
#include "devices.h"
#include "spi_registers.h"
#include "onboard.h"
#include "journal.h"
#include "memory_card.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(x) do { if (!(x)) { fprintf(stderr, "capture line %d: %s\n", __LINE__, #x); exit(1); } } while (0)
GPIO_TypeDef test_sensor_port;
SPI_HandleTypeDef hspi2, hspi3;
static TestTimer timer;
TIM_HandleTypeDef htim2 = {.Instance=&timer};
static unsigned conversion, last_read, sequence, normal_high_g, normal_mag;
static unsigned mmc_triggers, mmc_data_reads;
static uint32_t tick_offset, mmc_read_delay;
static bool bypass, measuring, temperature, primary_offline, primary_silent;
static bool mmc_ready;
static Journal journal;
static Record latest;

uint32_t HAL_GetTick(void) { return tick_offset + timer.CNT / 1000; }
void osDelay(uint32_t ms) { timer.CNT += 1000*ms; }
Phase current_phase(void) { return CALIBRATION; }
void estimator_high_g(const Record *r, uint32_t us) { (void)r; (void)us; normal_high_g++; }
void estimator_magnetic(const Record *r, uint32_t us) { (void)r; (void)us; normal_mag++; }
void estimator_step(const Record *r, uint32_t us, Phase phase) { (void)r; (void)us; (void)phase; }
void estimator_gap(uint32_t missed) { (void)missed; }

bool spi_configure(SpiChip chip, uint8_t reg, uint8_t value, uint8_t mask) {
    CHECK(chip.cs == CS_ADXL375_Pin);
    if (reg == 0x38) { CHECK(!measuring && mask == 0xc0); bypass = value == 0; }
    if (reg == 0x2d) measuring = (value & 8) != 0;
    if (reg == 0x2c) CHECK(value == 0x0e);
    return true;
}
bool spi_write(SpiChip chip, uint8_t reg, uint8_t value) {
    CHECK(chip.cs == CS_MMC5983_Pin);
    if (reg == 0x09) {
        CHECK(value == 0x21 || value == 0x22);
        temperature = value == 0x22;
        mmc_triggers++;
        mmc_ready = false;
    }
    return true;
}
bool spi_read(SpiChip chip, uint8_t reg, uint8_t *data, unsigned length) {
    memset(data, 0, length);
    if (chip.cs == CS_ADXL375_Pin) {
        if (reg == 0x80) data[0] = 0xe5;
        else if (reg == 0xb0) {
            CHECK(bypass && measuring);
            if (conversion > last_read) data[0] = 0x80 | (conversion > last_read + 1);
        } else {
            CHECK(reg == 0xf2 && length == 6);
            data[0] = (uint8_t)(2*conversion);
            data[1] = (uint8_t)((2*conversion) >> 8);
            last_read = conversion;
        }
    } else if (chip.cs == CS_MMC5983_Pin) {
        if (reg == 0xaf) data[0] = 0x30;
        else if (reg == 0x88) data[0] = mmc_ready ? (temperature ? 2 : 1) : 0;
        else {
            CHECK(mmc_ready);
            mmc_data_reads++;
            osDelay(mmc_read_delay);
            if (temperature) {
                CHECK(reg == 0x87 && length == 1);
                data[0] = 100;
            } else {
                CHECK(reg == 0x80 && length == 7);
                data[0] = data[2] = data[4] = 0x80;
            }
        }
    } else {
        CHECK(chip.cs == CS_LSM6DSV16B_Pin);
        if (primary_offline) return false;
        if (reg == 0x9e) data[0] = primary_silent ? 0 : 3;
        else CHECK(reg == 0xa0 && length == 14);
    }
    return true;
}
void publish(Record *r) {
    r->sequence = ++sequence;
    r->uptime_ms = HAL_GetTick();
    latest = *r;
    if (journal.opened) {
        char csv[LINE_CAPACITY];
        CHECK(record_csv(r, csv, sizeof csv));
        if (journal.used >= 4096) CHECK(journal_sync(&journal) == JOURNAL_FLUSHED);
        CHECK(journal_append(&journal, csv));
    }
}
static void check_card(void) {
    static char content[150000];
    FATFS volume;
    FIL file;
    UINT count;
    CHECK(f_mount(&volume, "0:", 1) == FR_OK);
    CHECK(f_open(&file, "0:A0000000.CSV", FA_READ) == FR_OK);
    CHECK(f_read(&file, content, sizeof content - 1, &count) == FR_OK && f_eof(&file));
    CHECK(f_close(&file) == FR_OK && f_mount(NULL, "0:", 0) == FR_OK);
    content[count] = 0;
    CHECK(!strncmp(content, CSV_HEADER, strlen(CSV_HEADER)));
    char *line = content + strlen(CSV_HEADER);
    unsigned prior = 0, flagged = 0;
    for (unsigned i = 1; i <= 960; i++) {
        unsigned seq, ms, x, reads, overruns;
        int consumed = 0;
        CHECK(sscanf(line, "%u,%u,,calibration,adxl375,ax_raw=%u ay_raw=0 az_raw=0 "
                     "read_count=%u overrun_reads=%u archive_only=0%n",
                     &seq, &ms, &x, &reads, &overruns, &consumed) == 5);
        CHECK(consumed > 0 && !strncmp(line + consumed, "\r\n", 2));
        unsigned source = i*1600 / 960;
        flagged += source > prior + 1;
        CHECK(seq == i && ms == i*1000/960 && x == source*2 && reads == i && overruns == flagged);
        prior = source;
        line += consumed + 2;
    }
    CHECK(*line == 0 && prior == 1600 && flagged == 640);
}
static void check_timers(void) {
    char csv[LINE_CAPACITY];
    const Kind kinds[] = {IMU, ESTIMATED_MOTION, ESTIMATED_POLAR, ESTIMATED_ANGULAR};
    const unsigned index[] = {7, 10, 10, 8};
    const struct { uint32_t tick; const char *decimal; } ticks[] = {
        {INT32_MAX, "2147483647"}, {UINT32_C(0x80000000), "2147483648"},
        {UINT32_MAX, "4294967295"}, {0, "0"}
    };
    for (unsigned i=0; i < sizeof kinds/sizeof kinds[0]; i++) {
        Record r = {.kind=kinds[i]};
        for (unsigned j=0; j < sizeof ticks/sizeof ticks[0]; j++) {
            r.value[index[i]] = (int32_t)ticks[j].tick;
            CHECK(record_csv(&r, csv, sizeof csv));
            char *field = strstr(csv, "sample_us32=");
            CHECK(field && !strcmp(field + strlen("sample_us32="), ticks[j].decimal));
        }
    }
    CHECK(lsm_poll(UINT32_MAX) && latest.kind == IMU && (uint32_t)latest.value[7] == UINT32_MAX);
}

static void check_outage_file(void) {
    FATFS volume;
    FIL file;
    char content[8192];
    UINT size;
    CHECK(f_mount(&volume, "0:", 1) == FR_OK);
    CHECK(f_open(&file, "0:A0000001.CSV", FA_READ) == FR_OK);
    CHECK(f_read(&file, content, sizeof content - 1, &size) == FR_OK && f_eof(&file));
    CHECK(f_close(&file) == FR_OK && f_mount(NULL, "0:", 0) == FR_OK);
    content[size] = 0;
    CHECK(!strncmp(content, CSV_HEADER, strlen(CSV_HEADER)));
    char *row = strtok(content + strlen(CSV_HEADER), "\r\n");
    CHECK(row && strstr(row, ",gnss,fix=0 ok=0 "));
    for (unsigned i=0; i<52; i++) {
        row = strtok(NULL, "\r\n");
        CHECK(row && strstr(row, " archive_only=1"));
        if (i == 0) CHECK(strstr(row, ",adxl375,") && strstr(row, "read_count=961 overrun_reads=641"));
        else if (i == 51) CHECK(strstr(row, ",mmc_temp,temp_raw=100 "));
        else CHECK(strstr(row, ",mmc5983,mx_raw=131072 "));
    }
    CHECK(!strtok(NULL, "\r\n"));
}

static void check_magnetic_deadline(void) {
    tick_offset = UINT32_MAX - 30 - HAL_GetTick();
    CHECK(mmc_start() && !temperature);
    unsigned rows = sequence, triggers = mmc_triggers, reads = mmc_data_reads;
    osDelay(100);
    mmc_ready = true;
    CHECK(mmc_poll(SENSOR_NORMAL_READ));
    CHECK(sequence == rows && normal_mag == 0 && mmc_data_reads == reads);
    CHECK(mmc_triggers == triggers + 1 && !temperature && !mmc_ready);
    CHECK(mmc_poll(SENSOR_NORMAL_READ) && sequence == rows);

    osDelay(99);
    mmc_ready = true;
    mmc_read_delay = 1; /* Cross the age limit during the SPI data transfer. */
    CHECK(mmc_poll(SENSOR_NORMAL_READ));
    CHECK(sequence == rows && normal_mag == 0 && mmc_data_reads == reads + 1);
    CHECK(mmc_triggers == triggers + 2 && !temperature && !mmc_ready);
    mmc_read_delay = 0;
    triggers = mmc_triggers;

    for (unsigned i = 0; i < 50; i++) {
        osDelay(5);
        mmc_ready = true;
        CHECK(mmc_poll(SENSOR_NORMAL_READ) && latest.kind == MAGNETIC);
    }
    CHECK(normal_mag == 50 && sequence == rows + 50);
    CHECK(mmc_triggers == triggers + 50 && temperature);
    rows = sequence; triggers = mmc_triggers; reads = mmc_data_reads;

    osDelay(100);
    mmc_ready = true;
    CHECK(mmc_poll(SENSOR_ARCHIVE_ONLY));
    CHECK(sequence == rows && mmc_data_reads == reads);
    CHECK(mmc_triggers == triggers + 1 && temperature && !mmc_ready);
    CHECK(mmc_poll(SENSOR_ARCHIVE_ONLY) && sequence == rows);
    osDelay(5);
    mmc_ready = true;
    CHECK(mmc_poll(SENSOR_ARCHIVE_ONLY));
    CHECK(sequence == rows + 1 && latest.kind == MAG_TEMP && latest.value[1] == 1);
    CHECK(normal_mag == 50 && !temperature);

    osDelay(99);
    CHECK(mmc_poll(SENSOR_NORMAL_READ));
    osDelay(1);
    CHECK(!mmc_poll(SENSOR_NORMAL_READ));
}
int main(void) {
    test_card_format();
    CHECK(journal_open(&journal, false) == JOURNAL_READY && adxl_start());
    for (unsigned i = 1; i <= 960; i++) {
        timer.CNT = i*1000000 / 960;
        conversion = i*1600 / 960;
        CHECK(adxl_poll(SENSOR_NORMAL_READ));
        CHECK(adxl_poll(SENSOR_NORMAL_READ)); /* no new conversion on the second poll */
    }
    CHECK(normal_high_g == 960 && journal_sync(&journal) == JOURNAL_FLUSHED);
    CHECK(journal.synced_rows == 960 && journal_close(&journal));
    check_card();
    CHECK(journal_open(&journal, false) == JOURNAL_READY && journal.file_number == 1);
    Record no_fix = {.kind=GNSS};
    publish(&no_fix); /* Last receiver packet before silence. */
    primary_offline = true;
    CHECK(!lsm_poll(timer.CNT) && latest.kind == GNSS);
    CHECK(adxl_start()); /* Per-boot counts survive a device setup retry. */
    conversion += 10;
    CHECK(adxl_poll(SENSOR_ARCHIVE_ONLY));
    CHECK(latest.value[3] == 961 && latest.value[4] == 641 && latest.value[5] == 1 && normal_high_g == 960);
    CHECK(mmc_start());
    for (unsigned i = 0; i < 50; i++) {
        osDelay(5);
        mmc_ready = true;
        CHECK(mmc_poll(SENSOR_ARCHIVE_ONLY));
        CHECK(latest.kind == MAGNETIC && latest.value[0] == 131072 && latest.value[3] == 1);
    }
    osDelay(5);
    mmc_ready = true;
    CHECK(mmc_poll(SENSOR_ARCHIVE_ONLY));
    CHECK(latest.kind == MAG_TEMP && latest.value[0] == 100 && latest.value[1] == 1 && normal_mag == 0);
    CHECK(journal_sync(&journal) == JOURNAL_FLUSHED && journal.synced_rows == 53 && journal_close(&journal));
    check_outage_file();
    primary_offline = false;
    check_timers();
    /* A responsive bus with no data-ready conversions is a sensor failure. */
    timer.CNT+=99000; primary_silent=true;
    CHECK(lsm_poll(timer.CNT));
    timer.CNT+=1000; CHECK(!lsm_poll(timer.CNT));
    primary_silent=false; CHECK(lsm_poll(timer.CNT));
    CHECK(!adxl_poll(SENSOR_NORMAL_READ));
    conversion++; CHECK(adxl_poll(SENSOR_NORMAL_READ));
    timer.CNT+=99000; CHECK(adxl_poll(SENSOR_NORMAL_READ));
    timer.CNT+=1000; CHECK(!adxl_poll(SENSOR_NORMAL_READ));
    check_magnetic_deadline();
    puts("FatFs readback: 960 distinct high-g rows, 640 flagged reads in one simulated second; archive-only sensors and unsigned timer boundaries passed.");
    puts("Expired magnetic and temperature reads require a fresh conversion.");
    return 0;
}
