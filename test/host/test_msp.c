// PC unit tests for MSP framing (src/msp_codec.c) and Betaflight reply
// decoding (src/fc_decode.c). Run from the repo root:
//   gcc -std=c11 -Wall -Wextra -Werror -Isrc test/host/test_msp.c src/msp_codec.c src/fc_decode.c src/hold.c -lm -o test_msp && ./test_msp
// (CI adds -fsanitize=address,undefined; see .github/workflows/build.yml.)

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "fc_decode.h"
#include "msp_codec.h"

static int fails = 0;
#define CHECK(cond) do { if (!(cond)) { printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); fails++; } } while (0)
#define NEAR(a, b, tol) (fabsf((float)(a) - (float)(b)) <= (tol))

// A reply frame "$M>" len cmd payload crc, built by hand here (not by the
// code under test). Returns its length.
static size_t reply(uint8_t dir, uint8_t cmd, const uint8_t *p, uint8_t len, uint8_t *out)
{
    uint8_t crc = (uint8_t)(len ^ cmd);
    out[0] = '$'; out[1] = 'M'; out[2] = dir; out[3] = len; out[4] = cmd;
    for (unsigned i = 0; i < len; i++) {
        out[5 + i] = p[i];
        crc = (uint8_t)(crc ^ p[i]);
    }
    out[5 + len] = crc;
    return (size_t)len + 6U;
}

typedef struct {
    int frames, bad_crc, errors;
    uint8_t cmd, len;
    uint8_t data[255];
} seen_t;

// Feed bytes, record what came out.
static seen_t feed(msp_parser_t *p, const uint8_t *b, size_t n)
{
    seen_t s;
    memset(&s, 0, sizeof s);
    for (size_t i = 0; i < n; i++) {
        msp_parse_result_t r = msp_parser_feed(p, b[i]);
        if (r == MSP_PARSE_FRAME) {
            s.frames++;
            s.cmd = p->cmd;
            s.len = p->len;
            memcpy(s.data, p->data, p->len);
        } else if (r == MSP_PARSE_BAD_CRC) {
            s.bad_crc++;
        } else if (r == MSP_PARSE_ERROR_REPLY) {
            s.errors++;
        }
    }
    return s;
}

static const uint8_t ATT[6] = {0x85, 0xFF, 0xC8, 0x01, 0x10, 0x00};   // -123, 456, 16

static void test_good_frame(void)
{
    uint8_t b[300];
    size_t n = reply('>', 108, ATT, 6, b);
    msp_parser_t p; msp_parser_init(&p);
    seen_t s = feed(&p, b, n);
    CHECK(s.frames == 1 && s.bad_crc == 0 && s.errors == 0);
    CHECK(s.cmd == 108 && s.len == 6 && !memcmp(s.data, ATT, 6));
}

static void test_bad_crc_then_resync(void)
{
    uint8_t b[300];
    size_t n = reply('>', 108, ATT, 6, b);
    b[n - 1] ^= 0x01;                                         // wrong checksum
    n += reply('>', 105, ATT, 4, &b[n]);
    msp_parser_t p; msp_parser_init(&p);
    seen_t s = feed(&p, b, n);
    CHECK(s.bad_crc == 1 && s.frames == 1 && s.cmd == 105 && s.len == 4);
}

static void test_error_reply_is_never_a_frame(void)
{
    uint8_t b[300];
    size_t n = reply('!', 200, NULL, 0, b);
    n += reply('!', 108, ATT, 6, &b[n]);
    msp_parser_t p; msp_parser_init(&p);
    seen_t s = feed(&p, b, n);
    CHECK(s.frames == 0 && s.errors == 2 && s.bad_crc == 0);
}

static void test_garbage_prefix(void)
{
    uint8_t b[300] = {0x00, 0xFF, 'M', '>', 0x24, 0x13, '$', 'X', '$', 'M', '<', 0x7E};
    size_t n = 12;
    n += reply('>', 108, ATT, 6, &b[n]);
    msp_parser_t p; msp_parser_init(&p);
    seen_t s = feed(&p, b, n);
    CHECK(s.frames == 1 && s.cmd == 108 && !memcmp(s.data, ATT, 6));
}

// A '$' where 'M' or the direction byte was expected starts a new header,
// so the frame right behind it isn't lost.
static void test_header_resync(void)
{
    uint8_t b[300] = {'$'};
    size_t n = 1 + reply('>', 108, ATT, 6, &b[1]);            // "$$M>..."
    msp_parser_t p; msp_parser_init(&p);
    seen_t s = feed(&p, b, n);
    CHECK(s.frames == 1 && s.cmd == 108);

    b[0] = '$'; b[1] = 'M';
    n = 2 + reply('>', 105, ATT, 6, &b[2]);                   // "$M$M>..."
    msp_parser_init(&p);
    s = feed(&p, b, n);
    CHECK(s.frames == 1 && s.cmd == 105);

    // A request echoed back ('<') is not a reply: dropped, next frame fine.
    n = reply('<', 1, NULL, 0, b);
    n += reply('>', 108, ATT, 6, &b[n]);
    msp_parser_init(&p);
    s = feed(&p, b, n);
    CHECK(s.frames == 1 && s.cmd == 108);
}

static void test_zero_length_ack(void)
{
    uint8_t b[16];
    size_t n = reply('>', 200, NULL, 0, b);
    CHECK(n == 6 && b[5] == 200);
    msp_parser_t p; msp_parser_init(&p);
    seen_t s = feed(&p, b, n);
    CHECK(s.frames == 1 && s.cmd == 200 && s.len == 0);
    uint8_t len = 99;
    CHECK(msp_parser_payload(&p, NULL, 0, &len) && len == 0);
}

// The largest frame a v1 length byte allows: parsed whole, nothing outside
// the parser or the caller's buffer touched.
static void test_255_byte_payload(void)
{
    uint8_t pay[255], b[300];
    for (unsigned i = 0; i < sizeof pay; i++) pay[i] = (uint8_t)(i * 7U + 3U);
    size_t n = reply('>', 42, pay, 255, b);
    struct { uint8_t g1[32]; msp_parser_t p; uint8_t g2[32]; } w;
    memset(&w, 0xA5, sizeof w);
    msp_parser_init(&w.p);
    seen_t s = feed(&w.p, b, n);
    CHECK(s.frames == 1 && s.len == 255 && !memcmp(s.data, pay, 255));
    for (unsigned i = 0; i < 32; i++) CHECK(w.g1[i] == 0xA5 && w.g2[i] == 0xA5);

    struct { uint8_t g1[16]; uint8_t out[255]; uint8_t g2[16]; } o;
    memset(&o, 0x5A, sizeof o);
    uint8_t len = 0;
    CHECK(msp_parser_payload(&w.p, o.out, sizeof o.out, &len) && len == 255);
    CHECK(!memcmp(o.out, pay, 255));
    for (unsigned i = 0; i < 16; i++) CHECK(o.g1[i] == 0x5A && o.g2[i] == 0x5A);

    // One byte too small: fails, copies nothing, length untouched.
    memset(&o, 0x5A, sizeof o);
    len = 77;
    CHECK(!msp_parser_payload(&w.p, o.out, 254, &len) && len == 77);
    for (unsigned i = 0; i < 255; i++) CHECK(o.out[i] == 0x5A);
    CHECK(!msp_parser_payload(&w.p, NULL, 255, &len));       // nowhere to put it
    CHECK(msp_parser_payload(&w.p, o.out, sizeof o.out, NULL));   // length not wanted
}

// Any single flipped bit in a known frame must never produce a frame.
static void test_single_bit_corruption(void)
{
    uint8_t good[16];
    const size_t n = reply('>', 108, ATT, 6, good);
    for (size_t i = 0; i < n; i++) {
        for (unsigned bit = 0; bit < 8; bit++) {
            uint8_t b[16 + 270];
            memcpy(b, good, n);
            b[i] ^= (uint8_t)(1U << bit);
            memset(&b[n], 0, 270);                            // flush out a longer "length"
            msp_parser_t p; msp_parser_init(&p);
            seen_t s = feed(&p, b, n + 270);
            CHECK(s.frames == 0);
            if (s.frames != 0) printf("  byte %u bit %u\n", (unsigned)i, bit);
        }
    }
}

static void test_parser_bad_state_resets(void)
{
    msp_parser_t p; msp_parser_init(&p);
    p.state = (msp_parse_state_t)99;
    CHECK(msp_parser_feed(&p, 'x') == MSP_PARSE_NONE);
    CHECK(p.state == MSP_S_DOLLAR);
    uint8_t b[16];
    size_t n = reply('>', 108, ATT, 6, b);
    CHECK(feed(&p, b, n).frames == 1);
}

static void test_encode(void)
{
    // MSP_SET_RAW_RC roll 1500, pitch 2000. crc worked out by hand:
    // 04^C8 = CC, ^DC = 10, ^05 = 15, ^D0 = C5, ^07 = C2.
    const uint8_t rc[4] = {0xDC, 0x05, 0xD0, 0x07};
    const uint8_t want[10] = {'$', 'M', '<', 4, 200, 0xDC, 0x05, 0xD0, 0x07, 0xC2};
    uint8_t out[16];
    memset(out, 0xEE, sizeof out);
    CHECK(msp_encode(200, rc, 4, out, sizeof out) == 10);
    CHECK(!memcmp(out, want, 10) && out[10] == 0xEE);
    CHECK(msp_encode(200, rc, 4, out, 10) == 10);             // exact fit
    CHECK(msp_encode(200, rc, 4, out, 9) == 0);               // too small
    CHECK(msp_encode(200, NULL, 4, out, sizeof out) == 0);    // no payload
    CHECK(msp_encode(200, rc, 4, NULL, 100) == 0);
    const uint8_t empty[6] = {'$', 'M', '<', 0, 105, 105};
    CHECK(msp_encode(105, NULL, 0, out, sizeof out) == 6 && !memcmp(out, empty, 6));

    // What we encode parses back once turned into a reply.
    size_t n = msp_encode(200, rc, 4, out, sizeof out);
    out[2] = '>';
    msp_parser_t p; msp_parser_init(&p);
    seen_t s = feed(&p, out, n);
    CHECK(s.frames == 1 && s.cmd == 200 && s.len == 4 && !memcmp(s.data, rc, 4));
}

// ---- fc_decode ---------------------------------------------------------------

static void put16(uint8_t *b, unsigned ch, uint16_t v)        // ch is 1-based
{
    b[2 * (ch - 1)] = (uint8_t)(v & 0xFFU);
    b[2 * (ch - 1) + 1] = (uint8_t)(v >> 8);
}

static void test_attitude_decode(void)
{
    fc_att_t a = {0};
    CHECK(fc_decode_attitude(ATT, 6, &a));
    CHECK(NEAR(a.roll_deg, -12.3f, 1e-4f) && NEAR(a.pitch_deg, 45.6f, 1e-4f));
    const uint8_t ext[6] = {0x00, 0x80, 0xFF, 0x7F, 0, 0};    // -32768, 32767
    CHECK(fc_decode_attitude(ext, 6, &a));
    CHECK(NEAR(a.roll_deg, -3276.8f, 1e-2f) && NEAR(a.pitch_deg, 3276.7f, 1e-2f));
    fc_att_t keep = {1.0f, 2.0f};
    CHECK(!fc_decode_attitude(ATT, 5, &keep));
    CHECK(NEAR(keep.roll_deg, 1.0f, 0.0f) && NEAR(keep.pitch_deg, 2.0f, 0.0f));
    CHECK(!fc_decode_attitude(NULL, 6, &keep));
    CHECK(!fc_decode_attitude(ATT, 6, NULL));
    CHECK(fc_rd_u16((const uint8_t[]){0x34, 0x12}) == 0x1234);
    CHECK(fc_rd_u16((const uint8_t[]){0xFF, 0xFF}) == 0xFFFF);
}

static void test_rc_decode(void)
{
    uint8_t b[36];
    for (unsigned ch = 1; ch <= 18; ch++) put16(b, ch, (uint16_t)(1000U + 10U * (ch - 1U)));
    fc_rc_t rc;
    memset(&rc, 0, sizeof rc);
    CHECK(fc_decode_rc(b, 36, &rc));
    // MSP_RC order: roll, pitch, YAW (ch3), THROTTLE (ch4), AUX1 = ch5 ...
    CHECK(rc.yaw_us == 1020 && rc.thr_us == 1030 && rc.ovr_us == 1050);
    CHECK(rc.stick_roll_us == 1080 && rc.stick_pitch_us == 1090);

    memset(&rc, 0, sizeof rc);
    CHECK(fc_decode_rc(b, 20, &rc) && rc.stick_pitch_us == 1090);   // just long enough
    fc_rc_t keep = {1, 2, 3, 4, 5};
    CHECK(!fc_decode_rc(b, 18, &keep));                       // ch10 missing
    CHECK(keep.thr_us == 1 && keep.ovr_us == 3 && keep.stick_pitch_us == 5);
    CHECK(!fc_decode_rc(b, 19, &keep));
    CHECK(!fc_decode_rc(NULL, 36, &keep));
    CHECK(!fc_decode_rc(b, 36, NULL));

    // Full 16-bit values come through unsigned (no sign round trip).
    put16(b, CH_STICK_ROLL, 0xFFFF);
    put16(b, CH_THROTTLE, 0x8000);
    CHECK(fc_decode_rc(b, 36, &rc) && rc.stick_roll_us == 65535 && rc.thr_us == 32768);
}

// An override channel that isn't a plausible value means the frame says
// nothing about the switch: rejected outright.
static void test_rc_override_validated(void)
{
    const struct { uint16_t us; bool ok; } cases[] = {
        {0, false}, {799, false}, {800, true}, {1500, true}, {2200, true}, {2201, false},
        {0x8000, false}, {0xFFFF, false},
    };
    for (unsigned i = 0; i < sizeof cases / sizeof cases[0]; i++) {
        uint8_t b[36];
        for (unsigned ch = 1; ch <= 18; ch++) put16(b, ch, 1500);
        put16(b, CH_OVERRIDE, cases[i].us);
        fc_rc_t rc = {7, 7, 7, 7, 7};
        CHECK(fc_decode_rc(b, 36, &rc) == cases[i].ok);
        if (cases[i].ok) {
            CHECK(rc.ovr_us == cases[i].us && rc.thr_us == 1500);
        } else {
            CHECK(rc.ovr_us == 7 && rc.thr_us == 7 && rc.stick_roll_us == 7);
        }
    }
}

static void test_version_gate(void)
{
    const struct { uint8_t major, minor; bool ok; } v[] = {
        {4, 5, false}, {25, 12, false}, {26, 5, false}, {26, 0, false},
        {26, 6, true}, {26, 12, true}, {27, 0, true}, {255, 0, true},
    };
    for (unsigned i = 0; i < sizeof v / sizeof v[0]; i++) {
        CHECK(fc_version_hands_back(v[i].major, v[i].minor) == v[i].ok);
    }
}

static void test_override_threshold(void)
{
    CHECK(!fc_override_on(1000));
    CHECK(!fc_override_on(1700));
    CHECK(fc_override_on(1701));
    CHECK(fc_override_on(2000));
}

static void test_ticks(void)
{
    CHECK(fc_ms_to_ticks(150, 100) == 15);
    CHECK(fc_ms_to_ticks(30, 100) == 3);
    CHECK(fc_ms_to_ticks(40, 100) == 4);
    CHECK(fc_ms_to_ticks(15, 100) == 2);                      // rounded up
    CHECK(fc_ms_to_ticks(1, 100) == 1);
    CHECK(fc_ms_to_ticks(0, 100) == 1);                       // never 0
    CHECK(fc_ms_to_ticks(30, 1000) == 30);
    CHECK(fc_ms_to_ticks(UINT32_MAX, 2000) == UINT32_MAX);    // saturates, no wrap

    // STALE_MS 150 at 100 Hz = 15 ticks: 15 old is fresh, 16 is not.
    CHECK(fc_fresh(1015, 1000, 15));
    CHECK(!fc_fresh(1016, 1000, 15));
    CHECK(fc_fresh(1000, 1000, 15));
    // Across the 32-bit tick wrap.
    CHECK(fc_fresh(6, 0xFFFFFFF7U, 15));                      // 15 ticks
    CHECK(!fc_fresh(7, 0xFFFFFFF7U, 15));                     // 16 ticks
    CHECK(fc_fresh(0, UINT32_MAX, 15));
}

int main(void)
{
    test_good_frame();
    test_bad_crc_then_resync();
    test_error_reply_is_never_a_frame();
    test_garbage_prefix();
    test_header_resync();
    test_zero_length_ack();
    test_255_byte_payload();
    test_single_bit_corruption();
    test_parser_bad_state_resets();
    test_encode();
    test_attitude_decode();
    test_rc_decode();
    test_rc_override_validated();
    test_version_gate();
    test_override_threshold();
    test_ticks();
    if (fails) {
        printf("%d check(s) failed\n", fails);
        return 1;
    }
    printf("all msp tests passed\n");
    return 0;
}
