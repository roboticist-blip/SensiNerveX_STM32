/**
 * @file    DataLogger.c
 * @brief   NOR flash record logger. See DataLogger.h for the layout.
 * @version 2.0.1
 */
#include "DataLogger.h"
#include "NorFlash.h"
#include "Utils.h"
#include <string.h>
#include <stdio.h>
#include <stddef.h>

#define REC_MAGIC    0xA5U
#define HDR_SIZE     32U
#define DATA_SIZE    2048U
#define FEAT_BYTES   (FEATURE_VECTOR_SIZE * sizeof(float))

/* Common 32-byte record. The fields a, b and q depend on the type:
 *   'W' window : a=pitch  b=roll           q=probabilities x 10000
 *   'F' round  : a=loss   b=total samples
 *   'D' feature: q=probabilities x 10000, q[3]=CRC of the feature block
 *   'I' imu    : raw[] = ax,ay,az,gx,gy,gz in sensor counts                */
typedef struct {
    uint8_t  magic, type, flag, label;
    uint32_t seq;
    uint32_t time;
    union {
        struct { float a; uint32_t b; uint16_t q[4]; } v;
        int16_t raw[8];
    } u;
    uint16_t session;
    uint16_t crc;
} Record_t;

_Static_assert(sizeof(Record_t) == HDR_SIZE, "record must be 32 bytes");
_Static_assert(HDR_SIZE + FEAT_BYTES <= DATA_SIZE, "feature record too large");

typedef struct {
    uint32_t base, size, rec, count;
    uint8_t  usable;
} Region_t;

static Region_t s_reg[DLOG_REGIONS] = {
    { .base = 0x000000U, .size = 0x200000U, .rec = HDR_SIZE  },
    { .base = 0x200000U, .size = 0x100000U, .rec = DATA_SIZE },
    { .base = 0x300000U, .size = 0x100000U, .rec = HDR_SIZE  },
};

static uint8_t  s_ready, s_capture;
static uint16_t s_session = 1U;
static uint32_t s_dropped, s_errors;
static uint8_t  s_buf[DATA_SIZE] __attribute__((aligned(4)));

static uint32_t capacity(const Region_t *r) { return r->size / r->rec; }

static uint8_t is_blank(const uint8_t *p, uint32_t n)
{
    while (n--) {
        if (*p++ != 0xFFU) return 0U;
    }
    return 1U;
}

static uint16_t record_crc(const Record_t *r)
{
    return Utils_CRC16((const uint8_t *)r, offsetof(Record_t, crc));
}

static uint8_t read_record(const Region_t *r, uint32_t idx, Record_t *out)
{
    return NOR_Read(r->base + idx * r->rec, out, HDR_SIZE);
}

/* Records are contiguous from the region start: binary search the first blank */
static void scan_region(Region_t *r)
{
    Record_t rec;
    uint32_t lo = 0U, hi = capacity(r);

    r->usable = 0U;
    while (lo < hi) {
        uint32_t mid = lo + (hi - lo) / 2U;
        if (!read_record(r, mid, &rec)) return;
        if (is_blank((const uint8_t *)&rec, HDR_SIZE)) hi = mid;
        else                                           lo = mid + 1U;
    }
    r->count = lo;

    if (lo > 0U) {
        if (!read_record(r, 0U, &rec) || rec.magic != REC_MAGIC) {
            LOG_ERR("Flash region at 0x%06lX holds unknown data, erase with 'E'", r->base);
            return;
        }
        if (read_record(r, lo - 1U, &rec) && rec.crc == record_crc(&rec) &&
            rec.session >= s_session) {
            s_session = (uint16_t)(rec.session + 1U);
        }
    }
    r->usable = 1U;
}

uint8_t DataLogger_Init(SPI_HandleTypeDef *hspi)
{
    if (!NOR_Init(hspi)) {
        LOG_ERR("NOR flash not detected, logging disabled");
        return 0U;
    }
    for (uint32_t i = 0U; i < DLOG_REGIONS; i++) {
        scan_region(&s_reg[i]);
    }
    s_ready = 1U;
    LOG_INF("Flash log: session %u, LOG %lu DATA %lu IMU %lu records", s_session,
            s_reg[DLOG_LOG].count, s_reg[DLOG_DATA].count, s_reg[DLOG_IMU].count);
    return 1U;
}

/* Returns the address of the next blank slot, or 0 if the region cannot accept it */
static uint8_t reserve(Region_t *r, uint32_t *addr)
{
    Record_t probe;

    if (!s_ready || !r->usable || r->count >= capacity(r) ||
        !read_record(r, r->count, &probe) ||
        !is_blank((const uint8_t *)&probe, HDR_SIZE)) {
        s_dropped++;
        return 0U;
    }
    *addr = r->base + r->count * r->rec;
    return 1U;
}

static void fill_header(Record_t *h, uint8_t type, uint8_t flag, uint8_t label,
                        uint32_t seq, uint32_t time)
{
    memset(h, 0, sizeof(*h));
    h->magic = REC_MAGIC;
    h->type  = type;
    h->flag  = flag;
    h->label = label;
    h->seq   = seq;
    h->time  = time;
    h->session = s_session;
}

static void append(Region_t *r, Record_t *h)
{
    uint32_t addr;

    if (!reserve(r, &addr)) return;
    h->crc = record_crc(h);
    if (NOR_Program(addr, h, HDR_SIZE)) r->count++;
    else                                s_errors++;
}

static uint16_t quantize(float p)
{
    return (uint16_t)(Utils_ClampF(p, 0.0f, 1.0f) * 10000.0f + 0.5f);
}

void DataLogger_LogWindow(uint32_t seq, uint32_t millis, float pitch, float roll,
                          uint8_t pred, const float prob[NN_OUTPUT_SIZE], uint8_t label)
{
    Record_t h;
    fill_header(&h, 'W', pred, label, seq, millis);
    h.u.v.a = pitch;
    memcpy(&h.u.v.b, &roll, sizeof(roll));
    for (uint32_t i = 0U; i < NN_OUTPUT_SIZE; i++) h.u.v.q[i] = quantize(prob[i]);
    append(&s_reg[DLOG_LOG], &h);
}

void DataLogger_LogFLRound(uint32_t round, uint32_t millis, float mean_loss,
                           uint32_t total_samples, uint8_t server_connected)
{
    Record_t h;
    fill_header(&h, 'F', server_connected, 0U, round, millis);
    h.u.v.a = mean_loss;
    h.u.v.b = total_samples;
    append(&s_reg[DLOG_LOG], &h);
}

void DataLogger_LogRawWindow(uint32_t seq, uint32_t millis, uint8_t label, uint8_t pred,
                             const float prob[NN_OUTPUT_SIZE], const float *features)
{
    Region_t *r = &s_reg[DLOG_DATA];
    Record_t h;
    uint32_t addr;

    if (!s_capture || !reserve(r, &addr)) return;

    fill_header(&h, 'D', pred, label, seq, millis);
    for (uint32_t i = 0U; i < NN_OUTPUT_SIZE; i++) h.u.v.q[i] = quantize(prob[i]);
    h.u.v.q[3] = Utils_CRC16((const uint8_t *)features, FEAT_BYTES);
    h.crc = record_crc(&h);

    memset(s_buf, 0xFF, sizeof(s_buf));
    memcpy(s_buf, &h, HDR_SIZE);
    memcpy(&s_buf[HDR_SIZE], features, FEAT_BYTES);

    if (NOR_Program(addr, s_buf, DATA_SIZE)) r->count++;
    else                                     s_errors++;
}

static int16_t to_count(float v)
{
    return (int16_t)Utils_ClampF(v + ((v >= 0.0f) ? 0.5f : -0.5f), -32768.0f, 32767.0f);
}

void DataLogger_LogRawIMU(uint32_t seq, uint32_t micros,
                          float ax, float ay, float az,
                          float gx, float gy, float gz,
                          uint8_t label, uint8_t pred)
{
    Record_t h;

    if (!s_capture) return;

    const float a = IMU_ACCEL_SENSITIVITY / GRAVITY_MSS;
    fill_header(&h, 'I', pred, label, seq, micros);
    h.u.raw[0] = to_count(ax * a);
    h.u.raw[1] = to_count(ay * a);
    h.u.raw[2] = to_count(az * a);
    h.u.raw[3] = to_count(gx * IMU_GYRO_SENSITIVITY);
    h.u.raw[4] = to_count(gy * IMU_GYRO_SENSITIVITY);
    h.u.raw[5] = to_count(gz * IMU_GYRO_SENSITIVITY);
    append(&s_reg[DLOG_IMU], &h);
}

void DataLogger_SetCapture(uint8_t on) { s_capture = on ? 1U : 0U; }

void DataLogger_GetStats(DataLogger_Stats_t *out)
{
    for (uint32_t i = 0U; i < DLOG_REGIONS; i++) {
        out->used[i]     = s_reg[i].count;
        out->capacity[i] = capacity(&s_reg[i]);
    }
    out->dropped      = s_dropped;
    out->write_errors = s_errors;
    out->session      = s_session;
    out->ready        = s_ready;
    out->capture      = s_capture;
}

#define EMIT(...)                                                   \
    do {                                                            \
        int _n = snprintf(line, sizeof(line), __VA_ARGS__);         \
        if (_n > 0) Utils_LogWrite(line, (uint16_t)_n);             \
    } while (0)

void DataLogger_Dump(DataLogger_Region_t region)
{
    static const char *const names[DLOG_REGIONS] = { "LOG", "DATA", "IMU" };
    char line[160];
    Record_t h;

    if (!s_ready || region >= DLOG_REGIONS) return;
    const Region_t *r = &s_reg[region];
    uint32_t bad = 0U;

    EMIT("#BEGIN %s %lu\r\n", names[region], r->count);
    if (region == DLOG_LOG) {
        EMIT("session,type,seq_or_round,millis,pitch_or_loss,roll_or_samples,"
             "pred_or_srv,p_normal,p_imbalance,p_looseness,label\r\n");
    } else if (region == DLOG_DATA) {
        EMIT("session,seq,millis,label,pred,p_normal,p_imbalance,p_looseness");
        for (uint32_t i = 0U; i < FEATURE_VECTOR_SIZE; i++) EMIT(",f%lu", i);
        EMIT("\r\n");
    } else {
        EMIT("session,seq,micros,ax,ay,az,gx,gy,gz,label,pred\r\n");
    }

    for (uint32_t i = 0U; i < r->count; i++) {
        if (!read_record(r, i, &h) || h.magic != REC_MAGIC || h.crc != record_crc(&h)) {
            bad++;
            continue;
        }
        double p0 = (double)h.u.v.q[0] / 10000.0;
        double p1 = (double)h.u.v.q[1] / 10000.0;
        double p2 = (double)h.u.v.q[2] / 10000.0;

        if (h.type == 'W') {
            float roll;
            memcpy(&roll, &h.u.v.b, sizeof(roll));
            EMIT("%u,W,%lu,%lu,%.4f,%.4f,%u,%.4f,%.4f,%.4f,%u\r\n", h.session, h.seq, h.time,
                 (double)h.u.v.a, (double)roll, h.flag, p0, p1, p2, h.label);
        } else if (h.type == 'F') {
            EMIT("%u,FL,%lu,%lu,%.6f,%lu,%u,,,,\r\n", h.session, h.seq, h.time,
                 (double)h.u.v.a, h.u.v.b, h.flag);
        } else if (h.type == 'I') {
            const double a = (double)GRAVITY_MSS / (double)IMU_ACCEL_SENSITIVITY;
            const double g = 1.0 / (double)IMU_GYRO_SENSITIVITY;
            EMIT("%u,%lu,%lu,%.5f,%.5f,%.5f,%.4f,%.4f,%.4f,%u,%u\r\n", h.session, h.seq, h.time,
                 h.u.raw[0] * a, h.u.raw[1] * a, h.u.raw[2] * a,
                 h.u.raw[3] * g, h.u.raw[4] * g, h.u.raw[5] * g, h.label, h.flag);
        } else if (h.type == 'D') {
            if (!NOR_Read(r->base + i * r->rec + HDR_SIZE, s_buf, FEAT_BYTES) ||
                Utils_CRC16(s_buf, FEAT_BYTES) != h.u.v.q[3]) {
                bad++;
                continue;
            }
            const float *f = (const float *)(const void *)s_buf;
            EMIT("%u,%lu,%lu,%u,%u,%.4f,%.4f,%.4f", h.session, h.seq, h.time,
                 h.label, h.flag, p0, p1, p2);
            for (uint32_t k = 0U; k < FEATURE_VECTOR_SIZE; k++) EMIT(",%.6f", (double)f[k]);
            EMIT("\r\n");
        }
    }
    EMIT("#END %s bad=%lu\r\n", names[region], bad);
}

void DataLogger_Erase(void)
{
    if (!s_ready) return;
    s_capture = 0U;
    LOG_INF("Erasing flash log, do not remove power...");

    for (uint32_t i = 0U; i < DLOG_REGIONS; i++) {
        Region_t *r = &s_reg[i];
        uint8_t ok = 1U;

        /* Back to front, so an interrupted erase leaves a valid prefix */
        for (uint32_t blk = r->size / NOR_BLOCK_SIZE; blk > 0U && ok; blk--) {
            uint32_t addr = r->base + (blk - 1U) * NOR_BLOCK_SIZE;
            uint8_t blank = 1U;
            for (uint32_t off = 0U; off < NOR_BLOCK_SIZE && blank && ok; off += DATA_SIZE) {
                ok = NOR_Read(addr + off, s_buf, DATA_SIZE);
                blank = is_blank(s_buf, DATA_SIZE);
            }
            if (ok && !blank) {
                ok = NOR_EraseBlock64K(addr) && NOR_WaitReady(NOR_ERASE_TIMEOUT_MS);
            }
        }
        r->usable = ok;
        if (ok) r->count = 0U;
        else    s_errors++;
    }
    s_session = 1U;
    s_dropped = 0U;
    LOG_INF("Flash erase finished");
}
