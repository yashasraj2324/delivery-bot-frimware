#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "hdlc.h"
#include "motor_safety.h"

static int g_failures = 0;

#define CHECK(cond, msg)                                                       \
    do {                                                                       \
        if (!(cond)) {                                                         \
            fprintf(stderr, "FAIL [%s:%d]: %s\n", __FILE__, __LINE__, (msg));  \
            g_failures++;                                                      \
        }                                                                      \
    } while (0)

#define CHECK_EQ_INT(actual, expected, msg)                                    \
    do {                                                                       \
        long long _a = (long long)(actual);                                    \
        long long _e = (long long)(expected);                                  \
        if (_a != _e) {                                                        \
            fprintf(stderr, "FAIL [%s:%d]: %s (got %lld, expected %lld)\n",    \
                    __FILE__, __LINE__, (msg), _a, _e);                        \
            g_failures++;                                                      \
        }                                                                      \
    } while (0)

#define CHECK_EQ_HEX(actual, expected, msg)                                    \
    do {                                                                       \
        unsigned long long _a = (unsigned long long)(actual);                  \
        unsigned long long _e = (unsigned long long)(expected);                \
        if (_a != _e) {                                                        \
            fprintf(stderr, "FAIL [%s:%d]: %s (got 0x%llX, expected 0x%llX)\n",\
                    __FILE__, __LINE__, (msg), _a, _e);                        \
            g_failures++;                                                      \
        }                                                                      \
    } while (0)

static void assert_outputs_safe_and_exclusive(const motor_pwm_outputs_t *out) {
    CHECK(out->signed_pwm_l >= -MOTOR_PWM_CAP && out->signed_pwm_l <= MOTOR_PWM_CAP,
          "signed_pwm_l within [-650, 650]");
    CHECK(out->signed_pwm_r >= -MOTOR_PWM_CAP && out->signed_pwm_r <= MOTOR_PWM_CAP,
          "signed_pwm_r within [-650, 650]");
    CHECK(out->l_rpwm_1000 <= MOTOR_PWM_CAP, "l_rpwm_1000 <= 650");
    CHECK(out->l_lpwm_1000 <= MOTOR_PWM_CAP, "l_lpwm_1000 <= 650");
    CHECK(out->r_rpwm_1000 <= MOTOR_PWM_CAP, "r_rpwm_1000 <= 650");
    CHECK(out->r_lpwm_1000 <= MOTOR_PWM_CAP, "r_lpwm_1000 <= 650");
    CHECK(!(out->l_rpwm_1000 > 0 && out->l_lpwm_1000 > 0),
          "Left RPWM and LPWM mutually exclusive");
    CHECK(!(out->r_rpwm_1000 > 0 && out->r_lpwm_1000 > 0),
          "Right RPWM and LPWM mutually exclusive");
    CHECK_EQ_INT((int)out->l_rpwm_1000 - (int)out->l_lpwm_1000,
                 out->signed_pwm_l, "Left RPWM-LPWM matches signed_pwm_l");
    CHECK_EQ_INT((int)out->r_rpwm_1000 - (int)out->r_lpwm_1000,
                 out->signed_pwm_r, "Right RPWM-LPWM matches signed_pwm_r");
}

static void test_hdlc_crc_vectors(void) {
    const uint8_t vec[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    uint16_t crc = hdlc_crc16_ccitt(vec, sizeof(vec));
    CHECK_EQ_HEX(crc, 0x29B1U, "CRC-16-CCITT(\"123456789\") == 0x29B1");

    uint16_t empty_crc = hdlc_crc16_ccitt(vec, 0);
    CHECK_EQ_HEX(empty_crc, 0xFFFFU, "CRC-16-CCITT(empty) == 0xFFFF");
}

static void run_hdlc_roundtrip(const uint8_t *payload, size_t len, const char *label) {
    uint8_t frame[HDLC_MAX_FRAME_BYTES * 2 + 16];
    size_t flen = hdlc_encode(payload, len, frame, sizeof(frame));
    CHECK(flen >= 4U, label);
    CHECK_EQ_HEX(frame[0], HDLC_FLAG_BYTE, "frame starts with 0x7E");
    CHECK_EQ_HEX(frame[flen - 1], HDLC_FLAG_BYTE, "frame ends with 0x7E");

    hdlc_decoder_t dec;
    hdlc_decoder_init(&dec);

    const uint8_t *decoded = NULL;
    size_t decoded_len = 0;
    int last_rc = 0;
    for (size_t i = 0; i < flen; i++) {
        last_rc = hdlc_decoder_feed(&dec, frame[i], &decoded, &decoded_len);
        if (i + 1 < flen) {
            CHECK_EQ_INT(last_rc, 0, "intermediate byte returns 0");
        }
    }
    CHECK_EQ_INT(last_rc, 1, "closing flag returns 1");
    CHECK_EQ_INT(decoded_len, len, "decoded length matches payload length");
    CHECK(decoded != NULL, "decoded payload pointer non-NULL");
    if (decoded != NULL && decoded_len == len && len > 0) {
        CHECK(memcmp(decoded, payload, len) == 0, "decoded payload bytes match");
    }
    CHECK_EQ_INT(dec.crc_errors, 0, "no CRC errors");
    CHECK_EQ_INT(dec.overflow_errors, 0, "no overflow errors");
}

static void test_hdlc_roundtrips(void) {
    const uint8_t special_bytes[] = {
        0x7E, 0x7D, 0x00, 0xFF, 0x5E, 0x5D, 0x7E, 0x7E, 0x7D, 0x7D, 0x01, 0x80
    };
    run_hdlc_roundtrip(special_bytes, sizeof(special_bytes), "special escape bytes round-trip");

    const uint8_t single_7e[] = {0x7E};
    const uint8_t single_7d[] = {0x7D};
    const uint8_t single_00[] = {0x00};
    const uint8_t single_ff[] = {0xFF};
    run_hdlc_roundtrip(single_7e, 1, "1-byte 0x7E");
    run_hdlc_roundtrip(single_7d, 1, "1-byte 0x7D");
    run_hdlc_roundtrip(single_00, 1, "1-byte 0x00");
    run_hdlc_roundtrip(single_ff, 1, "1-byte 0xFF");

    /* Empty payload (0 bytes + 2-byte CRC) */
    uint8_t dummy = 0;
    run_hdlc_roundtrip(&dummy, 0, "empty 0-byte payload round-trip");

    /* Multi-KB XRCE-DDS packet (2000 bytes with dense 0x7E/0x7D) */
    uint8_t big[2000];
    for (size_t i = 0; i < sizeof(big); i++) {
        if (i % 7 == 0) {
            big[i] = HDLC_FLAG_BYTE;
        } else if (i % 11 == 0) {
            big[i] = HDLC_ESC_BYTE;
        } else {
            big[i] = (uint8_t)((i * 37U + 13U) & 0xFFU);
        }
    }
    run_hdlc_roundtrip(big, sizeof(big), "2000-byte multi-KB XRCE-DDS round-trip");

    /* Output capacity too small */
    uint8_t tiny_out[4];
    CHECK_EQ_INT(hdlc_encode(special_bytes, sizeof(special_bytes), tiny_out, sizeof(tiny_out)),
                 0, "encode fails cleanly when out_cap too small");
    CHECK_EQ_INT(hdlc_encode(special_bytes, sizeof(special_bytes), NULL, 64),
                 0, "encode fails cleanly when out_buf is NULL");
}

static void test_hdlc_back_to_back_and_errors(void) {
    const uint8_t p1[] = {0x01, 0x7E, 0x02, 0x7D, 0x03};
    const uint8_t p2[] = {0xAA, 0xBB, 0xCC, 0xDD, 0x7E};
    uint8_t f1[128], f2[128];
    size_t n1 = hdlc_encode(p1, sizeof(p1), f1, sizeof(f1));
    size_t n2 = hdlc_encode(p2, sizeof(p2), f2, sizeof(f2));
    CHECK(n1 > 4 && n2 > 4, "back-to-back encode succeeds");

    hdlc_decoder_t dec;
    hdlc_decoder_init(&dec);
    const uint8_t *out = NULL;
    size_t out_len = 0;

    /* Case A: Repeated 0x7E flags between frames */
    int rc = 0;
    for (size_t i = 0; i < n1; i++) {
        rc = hdlc_decoder_feed(&dec, f1[i], &out, &out_len);
    }
    CHECK_EQ_INT(rc, 1, "repeated-flag frame 1 decoded");
    CHECK_EQ_INT(out_len, sizeof(p1), "frame 1 len");
    CHECK(memcmp(out, p1, sizeof(p1)) == 0, "frame 1 data");

    for (size_t i = 0; i < n2; i++) {
        rc = hdlc_decoder_feed(&dec, f2[i], &out, &out_len);
    }
    CHECK_EQ_INT(rc, 1, "repeated-flag frame 2 decoded");
    CHECK_EQ_INT(out_len, sizeof(p2), "frame 2 len");
    CHECK(memcmp(out, p2, sizeof(p2)) == 0, "frame 2 data");

    /* Case B: Shared single 0x7E between frame 1 and frame 2 */
    hdlc_decoder_init(&dec);
    for (size_t i = 0; i < n1; i++) {
        rc = hdlc_decoder_feed(&dec, f1[i], &out, &out_len);
    }
    CHECK_EQ_INT(rc, 1, "shared-flag frame 1 decoded");
    for (size_t i = 1; i < n2; i++) {
        rc = hdlc_decoder_feed(&dec, f2[i], &out, &out_len);
    }
    CHECK_EQ_INT(rc, 1, "shared-flag frame 2 decoded");
    CHECK_EQ_INT(out_len, sizeof(p2), "shared-flag frame 2 len");
    CHECK(memcmp(out, p2, sizeof(p2)) == 0, "shared-flag frame 2 data");

    /* Case C: Bit-flip CRC corruption & recovery */
    uint8_t bad[128];
    memcpy(bad, f1, n1);
    /* Flip bit in first non-flag byte (guaranteed non-escape if p1[0]=0x01) */
    bad[1] ^= 0x01U;
    hdlc_decoder_init(&dec);
    for (size_t i = 0; i < n1; i++) {
        rc = hdlc_decoder_feed(&dec, bad[i], &out, &out_len);
    }
    CHECK_EQ_INT(rc, -1, "bit-flip CRC corruption returns -1");
    CHECK_EQ_INT(dec.crc_errors, 1, "crc_errors incremented to 1");

    /* Next valid frame recovers cleanly (both with shared and explicit flag) */
    for (size_t i = 0; i < n2; i++) {
        rc = hdlc_decoder_feed(&dec, f2[i], &out, &out_len);
    }
    CHECK_EQ_INT(rc, 1, "recovers cleanly after CRC error");
    CHECK_EQ_INT(out_len, sizeof(p2), "recovered frame len");
    CHECK(memcmp(out, p2, sizeof(p2)) == 0, "recovered frame data");

    /* Case D: Invalid escape (0x7D immediately followed by 0x7E) & recovery */
    hdlc_decoder_init(&dec);
    CHECK_EQ_INT(hdlc_decoder_feed(&dec, HDLC_FLAG_BYTE, &out, &out_len), 0, "start flag");
    CHECK_EQ_INT(hdlc_decoder_feed(&dec, 0x11, &out, &out_len), 0, "byte 1");
    CHECK_EQ_INT(hdlc_decoder_feed(&dec, 0x22, &out, &out_len), 0, "byte 2");
    CHECK_EQ_INT(hdlc_decoder_feed(&dec, HDLC_ESC_BYTE, &out, &out_len), 0, "dangling esc");
    rc = hdlc_decoder_feed(&dec, HDLC_FLAG_BYTE, &out, &out_len);
    CHECK_EQ_INT(rc, -1, "dangling 0x7D before 0x7E returns -1");
    for (size_t i = 0; i < n1; i++) {
        rc = hdlc_decoder_feed(&dec, f1[i], &out, &out_len);
    }
    CHECK_EQ_INT(rc, 1, "recovers cleanly after invalid escape");
    CHECK_EQ_INT(out_len, sizeof(p1), "recovered len after escape error");

    /* Case E: Buffer overflow (> HDLC_MAX_FRAME_BYTES) & recovery */
    hdlc_decoder_init(&dec);
    CHECK_EQ_INT(hdlc_decoder_feed(&dec, HDLC_FLAG_BYTE, &out, &out_len), 0, "overflow start");
    for (size_t i = 0; i < HDLC_MAX_FRAME_BYTES + 16U; i++) {
        rc = hdlc_decoder_feed(&dec, 0x42, &out, &out_len);
        CHECK_EQ_INT(rc, 0, "overflow accumulation does not report frame");
    }
    rc = hdlc_decoder_feed(&dec, HDLC_FLAG_BYTE, &out, &out_len);
    CHECK_EQ_INT(rc, -1, "closing flag after overflow returns -1");
    CHECK_EQ_INT(dec.overflow_errors, 1, "overflow_errors incremented to 1");

    for (size_t i = 0; i < n2; i++) {
        rc = hdlc_decoder_feed(&dec, f2[i], &out, &out_len);
    }
    CHECK_EQ_INT(rc, 1, "recovers cleanly after overflow");
    CHECK_EQ_INT(out_len, sizeof(p2), "recovered len after overflow");
}

static void test_motor_boot_and_agent_disconnect(void) {
    motor_safety_state_t st;
    motor_pwm_outputs_t out;
    motor_safety_init(&st, 1.0f, 1.0f);

    CHECK(!st.has_cmd, "boot has_cmd == false");
    CHECK(!st.estop_latched, "boot estop_latched == false");
    CHECK(!st.agent_connected, "boot agent_connected == false");

    /* Even with agent_connected=true, before /cmd_vel motors MUST stay disabled */
    motor_safety_set_agent_connected(&st, true);
    for (uint32_t t = 0; t <= 490; t += 10) {
        motor_safety_step(&st, t, 0.0f, true, &out);
        CHECK(!out.enable_pb5, "boot safety: PB5 remains LOW without /cmd_vel");
        CHECK_EQ_INT(out.signed_pwm_l, 0, "boot safety: signed_pwm_l == 0");
        CHECK_EQ_INT(out.signed_pwm_r, 0, "boot safety: signed_pwm_r == 0");
        assert_outputs_safe_and_exclusive(&out);
    }

    /* Drive, then disconnect agent */
    motor_safety_set_cmd_vel(&st, 0.35f, 0.0f, 500);
    motor_safety_step(&st, 510, 0.0f, true, &out);
    CHECK(out.enable_pb5, "active command enables PB5");
    CHECK(out.signed_pwm_l > 0 && out.signed_pwm_r > 0, "motors drive forward");

    motor_safety_set_agent_connected(&st, false);
    CHECK(!st.has_cmd, "agent disconnect clears has_cmd");
    motor_safety_step(&st, 520, 0.0f, true, &out);
    CHECK(!out.enable_pb5, "agent disconnect pulls PB5 LOW");
    CHECK_EQ_INT(out.l_rpwm_1000, 0, "agent disconnect zeroes L RPWM");
    CHECK_EQ_INT(out.l_lpwm_1000, 0, "agent disconnect zeroes L LPWM");
    CHECK_EQ_INT(out.r_rpwm_1000, 0, "agent disconnect zeroes R RPWM");
    CHECK_EQ_INT(out.r_lpwm_1000, 0, "agent disconnect zeroes R LPWM");

    /* Reconnecting must NOT replay stale velocity */
    motor_safety_set_agent_connected(&st, true);
    motor_safety_step(&st, 530, 0.0f, true, &out);
    CHECK(!out.enable_pb5, "reconnect does not replay stale command");
    CHECK_EQ_INT(out.signed_pwm_l, 0, "reconnect keeps L at 0");
    CHECK_EQ_INT(out.signed_pwm_r, 0, "reconnect keeps R at 0");
}

static void test_motor_pwm_cap_and_mutual_exclusion(void) {
    motor_safety_state_t st;
    motor_pwm_outputs_t out;
    /* Extreme trim > 1.5 should clamp to 1.5; still hard-capped at +/-650 */
    motor_safety_init(&st, 2.0f, 2.0f);
    motor_safety_set_agent_connected(&st, true);

    const float cmds[][2] = {
        { 10.0f,   0.0f},   /* extreme forward */
        {-10.0f,   0.0f},   /* extreme reverse */
        {  0.0f,  10.0f},   /* extreme CCW spin */
        {  0.0f, -10.0f},   /* extreme CW spin */
        {  0.55f,  1.35f},  /* forward + CCW */
        { -0.55f, -1.35f},  /* reverse + CW */
    };

    uint32_t t = 0;
    for (size_t c = 0; c < sizeof(cmds) / sizeof(cmds[0]); c++) {
        for (int step = 0; step < 30; step++) {
            motor_safety_set_cmd_vel(&st, cmds[c][0], cmds[c][1], t);
            float fake_gyro = (step % 2 == 0) ? -5.0f : 5.0f;
            motor_safety_step(&st, t, fake_gyro, true, &out);
            CHECK(out.enable_pb5, "PB5 enabled during valid drive");
            assert_outputs_safe_and_exclusive(&out);
            t += 10;
        }
    }
}

static void test_motor_watchdog_and_estop(void) {
    motor_safety_state_t st;
    motor_pwm_outputs_t out;
    motor_safety_init(&st, 1.0f, 1.0f);
    motor_safety_set_agent_connected(&st, true);

    /* 500 ms watchdog boundary */
    motor_safety_set_cmd_vel(&st, 0.40f, 0.0f, 1000U);
    for (uint32_t t = 1000U; t <= 1500U; t += 100U) {
        motor_safety_step(&st, t, 0.0f, true, &out);
        CHECK(out.enable_pb5, "watchdog keeps PB5 HIGH up to dt == 500 ms");
        assert_outputs_safe_and_exclusive(&out);
    }

    /* dt == 501 ms trips immediately */
    motor_safety_step(&st, 1501U, 0.0f, true, &out);
    CHECK(!out.enable_pb5, "watchdog trips PB5 LOW at dt == 501 ms");
    CHECK_EQ_INT(out.signed_pwm_l, 0, "watchdog zeroes L PWM");
    CHECK_EQ_INT(out.signed_pwm_r, 0, "watchdog zeroes R PWM");

    motor_safety_step(&st, 1510U, 0.0f, true, &out);
    CHECK(!out.enable_pb5, "watchdog stays tripped until new /cmd_vel");

    /* Wrap-around uint32 watchdog test */
    uint32_t base = 0xFFFFFF00U;
    motor_safety_set_cmd_vel(&st, 0.30f, 0.0f, base);
    motor_safety_step(&st, base + 500U, 0.0f, true, &out);
    CHECK(out.enable_pb5, "wrap-around watchdog OK at dt == 500 ms");
    motor_safety_step(&st, base + 501U, 0.0f, true, &out);
    CHECK(!out.enable_pb5, "wrap-around watchdog trips at dt == 501 ms");

    /* E-stop latch and clear without replaying stale command */
    motor_safety_set_cmd_vel(&st, 0.40f, 0.0f, 2000U);
    motor_safety_step(&st, 2010U, 0.0f, true, &out);
    CHECK(out.enable_pb5, "driving before E-stop");
    CHECK(out.signed_pwm_l > 0, "nonzero PWM before E-stop");

    motor_safety_set_estop(&st, true);
    motor_safety_step(&st, 2020U, 0.0f, true, &out);
    CHECK(!out.enable_pb5, "E-stop pulls PB5 LOW");
    CHECK_EQ_INT(out.l_rpwm_1000, 0, "E-stop zeroes L RPWM");
    CHECK_EQ_INT(out.l_lpwm_1000, 0, "E-stop zeroes L LPWM");
    CHECK_EQ_INT(out.r_rpwm_1000, 0, "E-stop zeroes R RPWM");
    CHECK_EQ_INT(out.r_lpwm_1000, 0, "E-stop zeroes R LPWM");

    /* Clear E-stop: must NOT replay stale velocity */
    motor_safety_set_estop(&st, false);
    motor_safety_step(&st, 2030U, 0.0f, true, &out);
    CHECK(!out.enable_pb5, "clearing E-stop does not replay stale velocity");
    CHECK_EQ_INT(out.signed_pwm_l, 0, "clearing E-stop keeps PWM L at 0");
    CHECK_EQ_INT(out.signed_pwm_r, 0, "clearing E-stop keeps PWM R at 0");

    /* Fresh /cmd_vel resumes cleanly */
    motor_safety_set_cmd_vel(&st, 0.25f, 0.0f, 2040U);
    motor_safety_step(&st, 2040U, 0.0f, true, &out);
    CHECK(out.enable_pb5, "fresh /cmd_vel after E-stop clear re-enables PB5");
    assert_outputs_safe_and_exclusive(&out);
}

static void test_motor_non_finite_inputs(void) {
    motor_safety_state_t st;
    motor_pwm_outputs_t out;
    motor_safety_init(&st, NAN, INFINITY);
    motor_safety_set_agent_connected(&st, true);

    /* Non-finite cmd_vel rejected safely to 0 */
    motor_safety_set_cmd_vel(&st, NAN, 0.5f, 100U);
    motor_safety_step(&st, 100U, 0.0f, true, &out);
    assert_outputs_safe_and_exclusive(&out);

    motor_safety_set_cmd_vel(&st, INFINITY, -INFINITY, 110U);
    motor_safety_step(&st, 110U, NAN, true, &out);
    assert_outputs_safe_and_exclusive(&out);

    /* Valid forward command with non-finite gyro */
    motor_safety_set_cmd_vel(&st, 0.55f, 0.0f, 120U);
    motor_safety_step(&st, 120U, NAN, true, &out);
    CHECK(out.enable_pb5, "valid command still runs with NaN gyro");
    assert_outputs_safe_and_exclusive(&out);
    CHECK(out.signed_pwm_l > 0 && out.signed_pwm_r > 0, "valid forward output despite NaN gyro");

    motor_safety_step(&st, 130U, -INFINITY, true, &out);
    assert_outputs_safe_and_exclusive(&out);
}

static void test_motor_slew_and_kickstart(void) {
    motor_safety_state_t st;
    motor_pwm_outputs_t out;
    motor_safety_init(&st, 1.0f, 1.0f);
    motor_safety_set_agent_connected(&st, true);

    /* Start from 0 -> full forward at t = 100 */
    motor_safety_set_cmd_vel(&st, 0.55f, 0.0f, 100U);
    motor_safety_step(&st, 100U, 0.0f, true, &out);
    CHECK_EQ_INT(st.cur_pwm_l, MOTOR_SLEW_STEP_MAX, "first slew step cur_pwm_l == 35");
    CHECK_EQ_INT(st.cur_pwm_r, MOTOR_SLEW_STEP_MAX, "first slew step cur_pwm_r == 35");
    CHECK_EQ_INT(out.signed_pwm_l, MOTOR_SLEW_STEP_MAX + MOTOR_KICKSTART_BOOST,
                 "kickstart adds +100 on 0 -> nonzero");
    CHECK_EQ_INT(out.signed_pwm_r, MOTOR_SLEW_STEP_MAX + MOTOR_KICKSTART_BOOST,
                 "kickstart adds +100 on right 0 -> nonzero");

    int16_t prev_cur_l = st.cur_pwm_l;
    for (uint32_t t = 110U; t < 100U + MOTOR_KICKSTART_MS; t += 10U) {
        motor_safety_set_cmd_vel(&st, 0.55f, 0.0f, t);
        motor_safety_step(&st, t, 0.0f, true, &out);
        CHECK(st.cur_pwm_l - prev_cur_l <= MOTOR_SLEW_STEP_MAX && st.cur_pwm_l > prev_cur_l,
              "slew step <= 35 while ramping");
        CHECK_EQ_INT(out.signed_pwm_l, st.cur_pwm_l + MOTOR_KICKSTART_BOOST,
                     "kickstart remains active before 80 ms expires");
        prev_cur_l = st.cur_pwm_l;
    }

    /* Once MOTOR_KICKSTART_MS has elapsed, the kick expires and does not retrigger while moving */
    uint32_t t_exp = 100U + MOTOR_KICKSTART_MS;
    motor_safety_set_cmd_vel(&st, 0.55f, 0.0f, t_exp);
    motor_safety_step(&st, t_exp, 0.0f, true, &out);
    CHECK(st.cur_pwm_l - prev_cur_l <= MOTOR_SLEW_STEP_MAX, "slew step <= max at kick expiry");
    CHECK_EQ_INT(out.signed_pwm_l, st.cur_pwm_l, "kickstart expires after MOTOR_KICKSTART_MS");

    /* Changing speed while moving must NOT retrigger kickstart */
    motor_safety_set_cmd_vel(&st, 0.30f, 0.0f, t_exp + 10U);
    motor_safety_step(&st, t_exp + 10U, 0.0f, true, &out);
    CHECK_EQ_INT(out.signed_pwm_l, st.cur_pwm_l, "no kickstart retrigger while already moving");
}

static void test_motor_fast_stop(void) {
    motor_safety_state_t st;
    motor_pwm_outputs_t out;
    motor_safety_init(&st, 1.0f, 1.0f);
    motor_safety_set_agent_connected(&st, true);

    /* Cruise forward until fully ramped, kick long expired */
    uint32_t t = 0U;
    for (int i = 0; i < 40; i++) {
        motor_safety_set_cmd_vel(&st, 0.55f, 0.0f, t);
        motor_safety_step(&st, t, 0.0f, true, &out);
        t += 10U;
    }
    int16_t pre_l = st.cur_pwm_l;
    CHECK(pre_l >= 900, "cruising near cap before stop");

    /* Stop command: must hit 0 in <= 4 steps (vs ~17 with the normal slew), never rise */
    int16_t prev_l = pre_l;
    int steps = 0;
    while ((st.cur_pwm_l != 0 || st.cur_pwm_r != 0) && steps < 10) {
        motor_safety_set_cmd_vel(&st, 0.0f, 0.0f, t);
        motor_safety_step(&st, t, 0.0f, true, &out);
        CHECK(st.cur_pwm_l <= prev_l, "stop never increases PWM");
        CHECK_EQ_INT(out.signed_pwm_l, st.cur_pwm_l, "no kickstart on stop (L)");
        CHECK_EQ_INT(out.signed_pwm_r, st.cur_pwm_r, "no kickstart on stop (R)");
        CHECK(out.enable_pb5, "PB5 stays enabled so the bridge brakes");
        prev_l = st.cur_pwm_l;
        t += 10U;
        steps++;
    }
    CHECK(steps <= 4, "stop reaches 0 in <= 4 steps");
    CHECK_EQ_INT(st.cur_pwm_l, 0, "stop ends at 0 (L)");
    CHECK_EQ_INT(st.cur_pwm_r, 0, "stop ends at 0 (R)");

    /* Stopping during the kick window must not leave a kick behind */
    motor_safety_set_cmd_vel(&st, 0.30f, 0.0f, t);
    motor_safety_step(&st, t, 0.0f, true, &out);
    t += 10U;
    motor_safety_set_cmd_vel(&st, 0.0f, 0.0f, t);
    motor_safety_step(&st, t, 0.0f, true, &out);
    CHECK_EQ_INT(out.signed_pwm_l, st.cur_pwm_l, "no kick residue when stopping inside kick window");

    /* Spin in place then stop: both sides ramp to 0 */
    for (int i = 0; i < 30; i++) {
        t += 10U;
        motor_safety_set_cmd_vel(&st, 0.0f, 0.8f, t);
        motor_safety_step(&st, t, 0.0f, true, &out);
    }
    CHECK(st.cur_pwm_l < 0 && st.cur_pwm_r > 0, "spin in place drives sides opposite");
    for (int i = 0; i < 4; i++) {
        t += 10U;
        motor_safety_set_cmd_vel(&st, 0.0f, 0.0f, t);
        motor_safety_step(&st, t, 0.0f, true, &out);
    }
    CHECK_EQ_INT(st.cur_pwm_l, 0, "spin stop ends at 0 (L)");
    CHECK_EQ_INT(st.cur_pwm_r, 0, "spin stop ends at 0 (R)");
}

static void test_encoder_blanking_and_coast_sign(void) {
    /* 2 ms DWT blanking filter: 360000 cycles @ 180 MHz */
    uint32_t last = 1000U;
    CHECK(!encoder_dwt_should_accept(1000U + 359999U, &last, ENC_BLIND_CYCLES),
          "359999 cycles rejected");
    CHECK_EQ_INT(last, 1000U, "rejected pulse does not update last_cyccnt");
    CHECK(encoder_dwt_should_accept(1000U + 360000U, &last, ENC_BLIND_CYCLES),
          "360000 cycles accepted");
    CHECK_EQ_INT(last, 361000U, "accepted pulse updates last_cyccnt");

    /* uint32 wrap-around safety */
    last = 0xFFFF0000U;
    uint32_t wrapped_reject = (uint32_t)(last + 359999U);
    uint32_t wrapped_accept = (uint32_t)(last + 360000U);
    CHECK(!encoder_dwt_should_accept(wrapped_reject, &last, ENC_BLIND_CYCLES),
          "wrap-around 359999 cycles rejected");
    CHECK(encoder_dwt_should_accept(wrapped_accept, &last, ENC_BLIND_CYCLES),
          "wrap-around 360000 cycles accepted");

    /* 200 ms coast-sign window */
    motor_safety_state_t st;
    motor_pwm_outputs_t out;
    motor_safety_init(&st, 1.0f, 1.0f);
    motor_safety_set_agent_connected(&st, true);

    /* Drive forward briefly, then command 0 and wait until cur_pwm returns to 0 */
    uint32_t t = 0;
    motor_safety_set_cmd_vel(&st, 0.20f, 0.0f, t);
    motor_safety_step(&st, t, 0.0f, true, &out);
    CHECK_EQ_INT(motor_safety_encoder_dir(&st, 0, t), 1, "active forward dir == +1");
    CHECK_EQ_INT(motor_safety_encoder_dir(&st, 1, t), 1, "active right forward dir == +1");

    uint32_t last_nonzero_t = t;
    for (int i = 0; i < 40; i++) {
        t += 10;
        motor_safety_set_cmd_vel(&st, 0.0f, 0.0f, t);
        motor_safety_step(&st, t, 0.0f, true, &out);
        if (out.signed_pwm_l != 0) {
            last_nonzero_t = t;
        }
        if (st.cur_pwm_l == 0 && st.cur_pwm_r == 0) {
            break;
        }
    }
    CHECK_EQ_INT(st.cur_pwm_l, 0, "motors ramped back to 0");
    CHECK_EQ_INT(motor_safety_encoder_dir(&st, 0, last_nonzero_t + 200U), 1,
                 "coast sign retained up to 200 ms");
    CHECK_EQ_INT(motor_safety_encoder_dir(&st, 0, last_nonzero_t + 201U), 0,
                 "coast sign suppressed (> 200 ms) to 0");
    CHECK_EQ_INT(motor_safety_encoder_dir(&st, 1, last_nonzero_t + 201U), 0,
                 "right coast sign suppressed (> 200 ms) to 0");
}

int main(void) {
    test_hdlc_crc_vectors();
    test_hdlc_roundtrips();
    test_hdlc_back_to_back_and_errors();
    test_motor_boot_and_agent_disconnect();
    test_motor_pwm_cap_and_mutual_exclusion();
    test_motor_watchdog_and_estop();
    test_motor_non_finite_inputs();
    test_motor_slew_and_kickstart();
    test_motor_fast_stop();
    test_encoder_blanking_and_coast_sign();

    if (g_failures == 0) {
        printf("ALL FIRMWARE UNIT TESTS PASSED\n");
        return 0;
    }
    fprintf(stderr, "%d FIRMWARE UNIT TEST(S) FAILED\n", g_failures);
    return 1;
}
