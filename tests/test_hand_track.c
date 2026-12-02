#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "hand_track.h"
#include "modules/kinematics.h"

static const track_cam_point_t none = { false, false, 0.0f, 0.0f };

static pixy_block_t block(uint16_t sig, uint16_t x, uint16_t y, uint16_t w, uint16_t h)
{
    pixy_block_t b = { sig, x, y, w, h, 0, 255 };
    return b;
}

/* Where each camera sees a ball at (x, y, z): y is the user's left. Written from
   the camera positions, independently of track_locate(). */
static track_cam_point_t cam_a(float x, float y, float z)
{
    float depth = TRACK_DIST_A_MM - x;      /* at +x, looking back at the user */
    track_cam_point_t p = { true, true,
        TRACK_A_CENTER_X_PX + TRACK_FOCAL_X_PX * y / depth,
        TRACK_A_CENTER_Y_PX - TRACK_FOCAL_Y_PX * z / depth };
    return p;
}

static track_cam_point_t cam_b(float x, float y, float z)
{
#if TRACK_CAM_B_ON_RIGHT
    float depth = TRACK_DIST_B_MM + y;      /* looking left: forward is image right */
    float right = x;
#else
    float depth = TRACK_DIST_B_MM - y;      /* looking right: forward is image left */
    float right = -x;
#endif
    track_cam_point_t p = { true, true,
        TRACK_B_CENTER_X_PX + TRACK_FOCAL_X_PX * right / depth,
        TRACK_B_CENTER_Y_PX - TRACK_FOCAL_Y_PX * z / depth };
    return p;
}

static track_event_t see(track_state_t *s, float x, float y, float z, track_position_t *p)
{
    return track_update(s, cam_a(x, y, z), cam_b(x, y, z), p);
}

static void set_origin_at(track_state_t *s, float x, float y, float z, track_position_t *p)
{
    track_set_origin(s);
    for (unsigned i = 1; i < TRACK_ORIGIN_SAMPLES; i++) {
        assert(see(s, x, y, z, p) == TRACK_EVENT_NONE);
        assert(!(p->flags & TRACK_POS_VALID));
    }
    assert(see(s, x, y, z, p) == TRACK_EVENT_ORIGIN_SET);
    assert(p->flags == (TRACK_POS_VALID | TRACK_POS_CAM_A | TRACK_POS_CAM_B));
    assert(p->x_mm == TRACK_HOME_X_MM && p->y_mm == TRACK_HOME_Y_MM && p->z_mm == TRACK_HOME_Z_MM);
}

static void settle(track_state_t *s, float x, float y, float z, track_position_t *p)
{
    for (int i = 0; i < 100; i++) {
        assert(see(s, x, y, z, p) == TRACK_EVENT_NONE);
        assert(p->flags & TRACK_POS_VALID);
        assert(track_in_range(p->x_mm, p->y_mm, p->z_mm));
    }
}

static float clamp(float v, float low, float high) { return fminf(fmaxf(v, low), high); }

static void assert_target(const track_position_t *p, float dx, float dy, float dz)
{
    float x = clamp(TRACK_HOME_X_MM + (float)(TRACK_SCALE_X) * dx, TRACK_X_MIN_MM, TRACK_X_MAX_MM);
    float y = clamp(TRACK_HOME_Y_MM + (float)(TRACK_SCALE_Y) * dy, TRACK_Y_MIN_MM, TRACK_Y_MAX_MM);
    float z = clamp(TRACK_HOME_Z_MM + (float)(TRACK_SCALE_Z) * dz, TRACK_Z_MIN_MM, TRACK_Z_MAX_MM);
    assert(fabsf(p->x_mm - x) <= 0.51f && fabsf(p->y_mm - y) <= 0.51f && fabsf(p->z_mm - z) <= 0.51f);
}

/* Reachable with the hand level in the one pose tracking uses: base facing the
   target, elbow bent down, hand forward. Any other pose would be a flip. */
static bool same_pose(float x, float y, float z)
{
    kin_joints_t joints;
    kin_units_t units;
    kin_hand_t hand;
    return kin_solve_level_preferred(kin_cartesian_to_polar(x, y, z), KIN_HAND_FORWARD,
                                     &joints, &units, &hand) == KIN_OK &&
           hand.orientation == KIN_HAND_FORWARD && joints.angle[KIN_ELBOW] <= 0.0f &&
           fabsf(joints.angle[KIN_BASE] - atan2f(y, x)) < 0.01f;
}

#define BAND_PX 61.0f
#define IMAGE_MS 50U

static uint32_t clock_ms = 0xFFFFF000U;     /* wraps during these tests */

/* One new image, made into one reading. */
static track_cam_point_t one_image(track_band_t *band, const pixy_block_t *blocks, uint8_t count)
{
    clock_ms += IMAGE_MS;
    track_add_image(band, BAND_PX, blocks, count, clock_ms);
    return track_read_band(band, clock_ms);
}

/* Listed signatures, lowest first. Returns how many there are. */
static unsigned listed(uint8_t sigs[TRACK_NUM_SIGS])
{
    unsigned n = 0;
    for (uint8_t sig = 1; sig <= TRACK_NUM_SIGS; sig++) {
        if (TRACK_SIGMAP & PIXY_SIG(sig)) { sigs[n++] = sig; }
    }
    return n;
}

static bool near_px(track_cam_point_t p, float x, float y, float tolerance)
{
    return p.seen && fabsf(p.x - x) <= tolerance && fabsf(p.y - y) <= tolerance;
}

static void test_one_color(void)
{
    uint8_t sigs[TRACK_NUM_SIGS];
    listed(sigs);
    const uint8_t sig = sigs[0];
    track_band_t band = { 0 };

    /* Largest object of the color, exactly, however far apart they are. */
    pixy_block_t blocks[] = {
        block(sig, 50, 60, 8, 8), block(sig, 200, 90, 12, 11), block(sig, 5, 5, 100, TRACK_MIN_SIZE_PX - 1)
    };
    track_cam_point_t p = one_image(&band, blocks, 3);
    assert(p.fresh && near_px(p, 200, 90, 0.0f) && band.colors == PIXY_SIG(sig));
    for (uint16_t x = 10; x <= 305; x++) {      /* stays exactly on the ball as it moves */
        blocks[1].x = x;
        assert(near_px(one_image(&band, blocks, 3), x, 90, 0.01f));
    }

    assert(!one_image(&band, &blocks[2], 1).seen);      /* too thin */
    assert(band.colors == 0 && !band.center.fresh);
    assert(!one_image(&band, blocks, 0).seen);

    /* Only listed colors count. */
    for (uint8_t other = 0; other <= TRACK_NUM_SIGS + 1U; other++) {
        pixy_block_t b = block(other, 100, 100, 20, 20);
        bool is_listed = other >= 1U && other <= TRACK_NUM_SIGS && (TRACK_SIGMAP & PIXY_SIG(other));
        track_band_t fresh_band = { 0 };
        assert(one_image(&fresh_band, &b, 1).seen == is_listed);
    }

    /* With no new image, the last reading is repeated but not fresh, then lost. */
    assert(one_image(&band, blocks, 3).fresh);
    for (uint32_t waited = 10; waited <= TRACK_STALE_MS; waited += 10) {
        p = track_read_band(&band, clock_ms + waited);
        assert(!p.fresh && near_px(p, 305, 90, 0.01f) && band.colors == PIXY_SIG(sig));
    }
    p = track_read_band(&band, clock_ms + TRACK_STALE_MS + 1U);
    assert(!p.seen && !p.fresh && band.colors == 0);
    clock_ms += 10000U;
    assert(one_image(&band, blocks, 3).fresh);

    /* If the last image did not show the band, it is not repeated. */
    assert(!one_image(&band, blocks, 0).seen && !track_read_band(&band, clock_ms + 10U).seen);

    /* A camera that never sends an image never sees the band. */
    track_band_t empty = { 0 };
    assert(!track_read_band(&empty, clock_ms).seen && !track_read_band(&empty, 0).seen);
}

/* Adds one image of one ball at (x, 100), or with no ball if x is negative. */
static void add_ball(track_band_t *band, uint8_t sig, int x, uint32_t t)
{
    pixy_block_t b = block(sig, (uint16_t)(x < 0 ? 0 : x), 100, 10, 10);
    assert(track_add_image(band, BAND_PX, &b, x < 0 ? 0 : 1, t) == (x >= 0));
}

static void test_several_images(void)
{
    uint8_t sigs[TRACK_NUM_SIGS];
    unsigned colors = listed(sigs);
    track_band_t band = { 0 };
    uint32_t t = clock_ms;

    /* Three images: the middle position, in any order. */
    add_ball(&band, sigs[0], 110, t += 17);
    add_ball(&band, sigs[0], 100, t += 17);
    add_ball(&band, sigs[0], 103, t += 17);
    assert(band.images == 3U && band.found == 3U);
    track_cam_point_t p = track_read_band(&band, t);
    assert(p.fresh && near_px(p, 103, 100, 0.01f) && band.images == 0U && band.found == 0U);

    /* One image of something else, anywhere in the three, does not move it. */
    for (int wrong = 0; wrong < 3; wrong++) {
        for (int i = 0; i < 3; i++) { add_ball(&band, sigs[0], i == wrong ? 300 : 100 + i, t += 17); }
        p = track_read_band(&band, t);
        assert(p.x >= 100.0f && p.x <= 102.0f);
    }

    /* Two or four images: the average of the middle two. */
    add_ball(&band, sigs[0], 100, t += 17);
    add_ball(&band, sigs[0], 104, t += 17);
    assert(near_px(track_read_band(&band, t), 102, 100, 0.01f));
    const int four[] = { 100, 300, 104, 102 };
    for (int i = 0; i < 4; i++) { add_ball(&band, sigs[0], four[i], t += 17); }
    assert(near_px(track_read_band(&band, t), 103, 100, 0.01f));

    /* Images without the band are skipped. If none shows it, it is not seen,
       even though the last reading saw it. */
    add_ball(&band, sigs[0], -1, t += 17);
    add_ball(&band, sigs[0], 120, t += 17);
    add_ball(&band, sigs[0], -1, t += 17);
    assert(band.images == 3U && band.found == 1U);
    p = track_read_band(&band, t);
    assert(p.fresh && near_px(p, 120, 100, 0.01f));
    for (int i = 0; i < 3; i++) { add_ball(&band, sigs[0], -1, t += 17); }
    p = track_read_band(&band, t);
    assert(!p.seen && !p.fresh && band.colors == 0);

    /* With more images than fit, only the newest are used. */
    for (unsigned i = 0; i < 100U; i++) { add_ball(&band, sigs[0], 10, t += 1); }
    for (unsigned i = 0; i < TRACK_READING_IMAGES; i++) { add_ball(&band, sigs[0], 200, t += 1); }
    assert(near_px(track_read_band(&band, t), 200, 100, 0.01f));

    if (colors < 2U) { return; }

    /* A reading lists every color used in its images. Seeing different balls
       in different images does not move the center. */
    track_band_t two = { 0 };
    pixy_block_t both[2] = { block(sigs[0], 90, 100, 10, 10), block(sigs[1], 110, 100, 10, 10) };
    track_add_image(&two, BAND_PX, both, 2, t += 17);
    assert(near_px(track_read_band(&two, t), 100, 100, 0.01f));
    track_add_image(&two, BAND_PX, &both[0], 1, t += 17);
    track_add_image(&two, BAND_PX, &both[1], 1, t += 17);
    track_add_image(&two, BAND_PX, &both[0], 1, t += 17);
    assert(near_px(track_read_band(&two, t), 100, 100, 0.01f));
    assert(two.colors == (PIXY_SIG(sigs[0]) | PIXY_SIG(sigs[1])));

    /* Learning depends on time, not on the number of images: after the second
       ball moves, 300 ms of fast or slow images gives about the same result. */
    float learned[2];
    for (unsigned fast = 0; fast < 2U; fast++) {
        uint32_t gap = fast ? 10U : 50U;
        track_band_t b = { 0 };
        t += 1000U;
        track_add_image(&b, BAND_PX, both, 2, t);
        pixy_block_t moved[2] = { both[0], block(sigs[1], 130, 100, 10, 10) };
        for (uint32_t spent = 0; spent < 300U; spent += gap) { track_add_image(&b, BAND_PX, moved, 2, t += gap); }
        learned[fast] = b.ball[sigs[1] - 1].x - b.ball[sigs[0] - 1].x;     /* from 20 toward 40 */
    }
    assert(learned[0] > 34.0f && learned[1] > 34.0f && fabsf(learned[0] - learned[1]) < 1.5f);
}

/* Four balls around (x, y), as seen by one camera. mask picks the visible ones. */
static const int ball_dx[4] = { 0, 16, 0, -16 }, ball_dy[4] = { -16, 0, 16, 0 };

static uint8_t band_blocks(const uint8_t sigs[], unsigned x, unsigned y, unsigned mask,
                           pixy_block_t out[4])
{
    uint8_t n = 0;
    for (unsigned k = 0; k < 4U; k++) {
        if (mask & (1U << k)) {
            out[n++] = block(sigs[k], (uint16_t)((int)x + ball_dx[k]), (uint16_t)((int)y + ball_dy[k]), 10, 10);
        }
    }
    return n;
}

static track_cam_point_t band_at(track_band_t *band, const uint8_t sigs[], unsigned x, unsigned y,
                                 unsigned mask)
{
    pixy_block_t blocks[4];
    uint8_t n = band_blocks(sigs, x, y, mask, blocks);
    return one_image(band, blocks, n);
}

static void test_edges(void)
{
    uint8_t sigs[TRACK_NUM_SIGS];
    listed(sigs);
    const uint8_t sig = sigs[0];

    /* Objects touching any edge are ignored; slightly inside, they are used. */
    const struct { uint16_t x, y; bool used; } cases[] = {
        { 5, 100, false }, { 6 + TRACK_EDGE_PX, 100, true },
        { 310, 100, false }, { 309 - TRACK_EDGE_PX, 100, true },
        { 150, 5, false }, { 150, 6 + TRACK_EDGE_PX, true },
        { 150, 202, false }, { 150, 201 - TRACK_EDGE_PX, true },
    };
    for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
        track_band_t band = { 0 };
        pixy_block_t b = block(sig, cases[i].x, cases[i].y, 10, 10);
        assert(one_image(&band, &b, 1).seen == (cases[i].used || TRACK_EDGE_PX == 0));
    }

    /* A band sliding out of the image: the right-hand ball is cut off by the edge,
       which moves its center inward, but the band center does not follow. */
    if (listed(sigs) < 4U || TRACK_EDGE_PX == 0) { return; }
    track_band_t band = { 0 };
    for (unsigned i = 0; i < 20U; i++) { band_at(&band, sigs, 270, 100, 0xF); }
    for (int center = 270; center <= 305; center++) {
        pixy_block_t blocks[4];
        uint8_t n = band_blocks(sigs, (unsigned)center, 100, 0xF, blocks);
        uint8_t kept = 0;
        for (uint8_t k = 0; k < n; k++) {
            int left = (int)blocks[k].x - 5, right = (int)blocks[k].x + 5;
            if (right > TRACK_IMAGE_RIGHT_PX) { right = TRACK_IMAGE_RIGHT_PX; }   /* cut off */
            if (right - left < 1) { continue; }
            blocks[kept] = blocks[k];
            blocks[kept].x = (uint16_t)((left + right) / 2);
            blocks[kept].w = (uint16_t)(right - left);
            kept++;
        }
        assert(near_px(one_image(&band, blocks, kept), (float)center, 100, 0.3f));
    }
}

static void test_band(void)
{
    uint8_t sigs[TRACK_NUM_SIGS];
    if (listed(sigs) < 4U) { return; }

    /* All four: the center is their average. */
    track_band_t band = { 0 };
    assert(near_px(band_at(&band, sigs, 150, 100, 0xF), 150, 100, 0.01f));
    assert(band.colors == (PIXY_SIG(sigs[0]) | PIXY_SIG(sigs[1]) | PIXY_SIG(sigs[2]) | PIXY_SIG(sigs[3])));

    /* Any visible balls then give the same center, even while the band moves. */
    for (unsigned i = 0; i < 300U; i++) {
        unsigned mask = 1U + (i * 7U) % 15U, x = 100U + i % 100U, y = 60U + i % 60U;
        assert(near_px(band_at(&band, sigs, x, y, mask), x, y, 0.01f));
    }

    /* If one ball disappears and another, not yet known, appears, the center only
       starts its slow move toward the middle (an average would jump 16 px in x and y). */
    track_band_t one = { 0 };
    track_cam_point_t before = band_at(&one, sigs, 150, 100, 0x1);
    for (unsigned i = 1; i < TRACK_BAND_RECENT_MS / IMAGE_MS; i++) { assert(!band_at(&one, sigs, 150, 100, 0).seen); }
    assert(near_px(band_at(&one, sigs, 150, 100, 0x2), before.x, before.y, 0.5f));

    /* After a longer gap, or if it is far from the old center, it starts again. */
    for (unsigned i = 0; i <= TRACK_BAND_MEMORY_MS / IMAGE_MS; i++) { assert(!band_at(&one, sigs, 150, 100, 0).seen); }
    assert(near_px(band_at(&one, sigs, 150, 100, 0x4), 150, 116, 0.01f));
    assert(near_px(band_at(&one, sigs, 260, 40, 0x8), 244, 40, 0.01f));

    /* Balls that appear later do not make the center jump. It moves smoothly to
       the middle of all the balls. */
    track_band_t late = { 0 };
    track_cam_point_t last = band_at(&late, sigs, 150, 100, 0x3);
    assert(near_px(last, 158, 92, 0.01f));
    for (unsigned i = 0; i < 400U; i++) {
        track_cam_point_t p = band_at(&late, sigs, 150, 100, 0xF);
        assert(near_px(p, last.x, last.y, 0.5f));
        last = p;
    }
    assert(near_px(last, 150, 100, 0.2f));

    /* Balls not seen for a while are forgotten. */
    for (unsigned i = 0; i <= TRACK_BAND_MEMORY_MS / IMAGE_MS; i++) { band_at(&late, sigs, 150, 100, 0x1); }
    assert(late.ball[sigs[0] - 1].known && !late.ball[sigs[1] - 1].known);

    /* Wrist roll: remembered positions follow the visible balls. */
    track_band_t roll = { 0 };
    band_at(&roll, sigs, 150, 100, 0xF);
    const uint8_t turned[4] = { sigs[1], sigs[2], sigs[3], sigs[0] };   /* a quarter turn */
    for (unsigned i = 0; i < 60U; i++) { band_at(&roll, turned, 150, 100, 0xF); }
    for (unsigned mask = 1; mask < 16U; mask++) {
        assert(near_px(band_at(&roll, turned, 150, 100, mask), 150, 100, 0.2f));
    }

    /* A band after many larger background objects of one color is still found,
       as long as the camera reports it. */
    pixy_block_t crowded[PIXY_MAX_BLOCKS];
    uint8_t crowd = 0;
    while (crowd < PIXY_MAX_BLOCKS - 4U) {
        crowded[crowd] = block(sigs[crowd % 2U], (uint16_t)(20U + 2U * crowd), 20, 40, 40);
        crowd++;
    }
    crowd = (uint8_t)(crowd + band_blocks(sigs, 220, 130, 0xF, &crowded[crowd]));
    track_band_t in_crowd = { 0 };
    assert(crowd == PIXY_MAX_BLOCKS && crowd > 7U);
    assert(near_px(one_image(&in_crowd, crowded, crowd), 220, 130, 0.01f));

    /* Larger background objects elsewhere do not matter: neither a listed color
       nor the same color as a ball on the band. */
    track_band_t busy = { 0 };
    for (unsigned order = 0; order < 2U; order++) {
        pixy_block_t blocks[6];
        uint8_t n = 0;
        pixy_block_t background = block(sigs[0], 20, 30, 60, 60), other = block(sigs[3], 290, 190, 40, 40);
        if (order == 0U) { blocks[n++] = background; blocks[n++] = other; }
        n = (uint8_t)(n + band_blocks(sigs, 150, 100, 0xF, &blocks[n]));
        if (order == 1U) { blocks[n++] = background; blocks[n++] = other; }
        assert(near_px(one_image(&busy, blocks, n), 150, 100, 0.01f));
    }

    /* The center is always finite and within the band's size of a visible ball. */
    unsigned random = 1U;
    track_band_t any = { 0 };
    for (unsigned i = 0; i < 20000U; i++) {
        pixy_block_t blocks[PIXY_MAX_BLOCKS];
        uint8_t n = 0, count = (uint8_t)((random >> 8) % (PIXY_MAX_BLOCKS + 1U));
        for (; n < count; n++) {
            random = random * 1103515245U + 12345U;
            blocks[n] = block((uint16_t)((random >> 8) % 9U), (uint16_t)((random >> 12) % 316U),
                              (uint16_t)((random >> 20) % 208U), (uint16_t)((random >> 16) % 20U),
                              (uint16_t)((random >> 24) % 20U));
        }
        random = random * 1103515245U + 12345U;
        clock_ms += (random >> 16) % 10U == 0U ? 400U : 17U;
        bool new_image = (random >> 20) % 10U != 0U;
        if (new_image) { track_add_image(&any, BAND_PX, blocks, n, clock_ms); }
        track_cam_point_t p = track_read_band(&any, clock_ms);
        assert(new_image || !p.fresh);
        assert(isfinite(p.x) && isfinite(p.y));
        if (!p.fresh) { continue; }
        bool close = false;
        for (uint8_t k = 0; k < n; k++) {
            close = close || hypotf(p.x - blocks[k].x, p.y - blocks[k].y) <= 2.0f * BAND_PX;
        }
        assert(close && any.colors != 0U);
    }
}

static void test_different_colors(void)
{
    /* Camera A and camera B can use different balls and still find the center. */
    uint8_t sigs[TRACK_NUM_SIGS];
    if (listed(sigs) < 4U) { return; }
    track_band_t a = { 0 }, b = { 0 };
    track_state_t s;
    track_position_t p = { 0 };
    track_init(&s);

    band_at(&a, sigs, 158, 104, 0xF);
    band_at(&b, sigs, 158, 104, 0xF);
    track_set_origin(&s);
    track_event_t event = TRACK_EVENT_NONE;
    for (unsigned i = 0; i < TRACK_ORIGIN_SAMPLES; i++) {
        assert(event == TRACK_EVENT_NONE);
        event = track_update(&s, band_at(&a, sigs, 158, 104, 0x1), band_at(&b, sigs, 158, 104, 0xC), &p);
    }
    assert(event == TRACK_EVENT_ORIGIN_SET);

    for (unsigned i = 0; i < 100U; i++) {
        track_update(&s, band_at(&a, sigs, 158, 104, 1U << (i % 4U)),
                     band_at(&b, sigs, 158, 104, 1U << ((i + 2U) % 4U)), &p);
        assert((p.flags & TRACK_POS_VALID) && !s.disagree);
        assert_target(&p, 0, 0, 0);
    }

    /* If one camera sees no color at all, hold. */
    track_update(&s, band_at(&a, sigs, 158, 104, 0), band_at(&b, sigs, 158, 104, 0xF), &p);
    assert(p.flags == TRACK_POS_CAM_B);
}

static void test_locate(void)
{
    for (float x = -150; x <= 150; x += 25) {
        for (float y = -180; y <= 180; y += 30) {
            for (float z = -100; z <= 100; z += 25) {
                track_hand_t h = track_locate(cam_a(x, y, z), cam_b(x, y, z));
                assert(fabsf(h.x - x) < 0.05f && fabsf(h.y - y) < 0.05f);
                assert(fabsf(h.z - z) < 0.05f && fabsf(h.z_gap) < 0.05f);
            }
        }
    }
}

static void test_origin(void)
{
    track_state_t s;
    track_position_t p = { 0 };
    track_init(&s);

    /* Nothing is valid before the origin is set. */
    for (int i = 0; i < 50; i++) {
        assert(see(&s, 10, 20, 30, &p) == TRACK_EVENT_NONE && !(p.flags & TRACK_POS_VALID));
    }

    /* Missed readings, even the first, are skipped instead of cancelling. */
    track_set_origin(&s);
    track_event_t event = TRACK_EVENT_NONE;
    for (unsigned i = 0; i < TRACK_ORIGIN_SAMPLES; i++) {
        assert(event == TRACK_EVENT_NONE);
        assert(track_update(&s, cam_a(90, 90, 90), none, &p) == TRACK_EVENT_NONE);
        assert(p.flags == TRACK_POS_CAM_A && s.mode == TRACK_CAPTURING && s.samples == i);
        assert(track_update(&s, none, none, &p) == TRACK_EVENT_NONE && s.samples == i);
        event = see(&s, 10, 20, 30, &p);
    }
    assert(event == TRACK_EVENT_ORIGIN_SET && (p.flags & TRACK_POS_VALID));
    assert(fabsf(s.origin.x - 10) < 0.1f && fabsf(s.origin.y - 20) < 0.1f && fabsf(s.origin.z - 30) < 0.1f);
    assert(s.spread.x < 0.1f && s.spread.y < 0.1f && s.spread.z < 0.1f);

    /* Readings that vary by more than 15 mm are averaged, not rejected. */
    track_set_origin(&s);
    event = TRACK_EVENT_NONE;
    const float step_mm = 4.0f, last = step_mm * (TRACK_ORIGIN_SAMPLES - 1);
    for (unsigned i = 0; i < TRACK_ORIGIN_SAMPLES; i++) {
        assert(event == TRACK_EVENT_NONE);
        assert(i == 0U || !(p.flags & TRACK_POS_VALID));
        /* Not in order: 0, 7, 14, ... modulo the count, when that visits each one. */
        unsigned n = TRACK_ORIGIN_SAMPLES % 7 == 0 ? i : (i * 7U) % TRACK_ORIGIN_SAMPLES;
        event = see(&s, 0, n * step_mm, 0, &p);
    }
    assert(event == TRACK_EVENT_ORIGIN_SET);
    assert(fabsf(s.origin.y - last / 2.0f) < 0.1f && fabsf(s.spread.y - last) < 0.1f);

    /* A few readings of something else do not shift the origin. */
    track_set_origin(&s);
    const unsigned wrong = TRACK_ORIGIN_SAMPLES / 4U;
    for (unsigned i = 0; i < TRACK_ORIGIN_SAMPLES; i++) {
        event = i < wrong ? see(&s, 120, -150, 90, &p) : see(&s, 10, 20, 30, &p);
    }
    assert(event == TRACK_EVENT_ORIGIN_SET);
    assert(fabsf(s.origin.x - 10) < 0.1f && fabsf(s.origin.y - 20) < 0.1f && fabsf(s.origin.z - 30) < 0.1f);
    assert(wrong == 0U || fabsf(s.spread.y - 170) < 0.1f);

    /* It gives up if there are never enough good readings. */
    track_set_origin(&s);
    const unsigned good = TRACK_ORIGIN_SAMPLES - 1U;    /* one too few */
    for (unsigned i = 0; i < good; i++) { assert(see(&s, 0, 0, 0, &p) == TRACK_EVENT_NONE); }
    for (unsigned i = good + 1U; i < TRACK_ORIGIN_MAX_POLLS; i++) {
        assert(track_update(&s, none, cam_b(0, 0, 0), &p) == TRACK_EVENT_NONE);
        assert(!(p.flags & TRACK_POS_VALID));
    }
    assert(track_update(&s, none, cam_b(0, 0, 0), &p) == TRACK_EVENT_ORIGIN_NOT_SEEN);
    assert(s.mode == TRACK_WAITING && s.samples == good && p.flags == TRACK_POS_CAM_B);

    /* Repeated frames are not averaged, and waiting for new ones ends. */
    track_cam_point_t a = cam_a(0, 0, 0), b = cam_b(0, 0, 0);
    b.fresh = false;
    track_set_origin(&s);
    for (unsigned i = 1; i < TRACK_ORIGIN_MAX_POLLS; i++) {
        assert(track_update(&s, a, b, &p) == TRACK_EVENT_NONE && s.samples == 0U);
    }
    assert(track_update(&s, a, b, &p) == TRACK_EVENT_ORIGIN_NOT_SEEN);

    set_origin_at(&s, 30, -40, 20, &p);
    track_stop(&s);
    see(&s, 30, -40, 20, &p);
    assert(!(p.flags & TRACK_POS_VALID));
}

static void test_follow(void)
{
    track_state_t s;
    track_position_t p = { 0 };
    track_init(&s);

    /* Absolute: the same ball position always gives the same arm target. */
    set_origin_at(&s, 30, -40, 20, &p);
    settle(&s, 30 + 30, -40 + 100, 20 + 60, &p);
    assert_target(&p, 30, 100, 60);
    settle(&s, 30 - 20, -40 - 80, 20 - 40, &p);
    assert_target(&p, -20, -80, -40);
    settle(&s, 30 + 30, -40 + 100, 20 + 60, &p);
    assert_target(&p, 30, 100, 60);
    settle(&s, 30, -40, 20, &p);
    assert_target(&p, 0, 0, 0);

    /* Beyond the range it stops at the limit, then comes straight back. */
    settle(&s, 230, 200, 160, &p);
    assert_target(&p, 200, 240, 140);
    settle(&s, -170, -240, -120, &p);
    assert_target(&p, -200, -200, -140);
    settle(&s, 30, -40, 20, &p);
    assert_target(&p, 0, 0, 0);

    /* EMA: the first step covers alpha of the distance. */
    float before = s.y;
    see(&s, 30, 60, 20, &p);
    assert(fabsf((s.y - before) - (float)(TRACK_EMA_ALPHA) * (float)(TRACK_SCALE_Y) * 100.0f) < 0.1f);

    /* A repeated pair of frames does not move the target. */
    track_cam_point_t a = cam_a(30, 60, 20), b = cam_b(30, 60, 20);
    a.fresh = b.fresh = false;
    before = s.y;
    track_update(&s, a, b, &p);
    assert(s.y == before && (p.flags & TRACK_POS_VALID));

    /* If either camera loses the ball, the arm holds and the target stays put.
       When the ball returns elsewhere, the target eases toward it. */
    settle(&s, 30, -40, 20, &p);
    assert(track_update(&s, cam_a(30, 60, 20), none, &p) == TRACK_EVENT_NONE);
    assert(p.flags == TRACK_POS_CAM_A);
    track_update(&s, none, cam_b(30, 60, 20), &p);
    assert(p.flags == TRACK_POS_CAM_B);
    track_update(&s, none, none, &p);
    assert(p.flags == 0);
    assert_target(&p, 0, 0, 0);
    see(&s, 30, 60, 20, &p);
    assert(p.flags & TRACK_POS_VALID);
    assert_target(&p, 0, 100.0f * (float)(TRACK_EMA_ALPHA), 0);

    /* Heights that no longer match: use the average, or hold if a limit is set. */
    settle(&s, 30, -40, 20, &p);
    for (int i = 0; i < 100; i++) {
        track_update(&s, cam_a(30, -40, 20), cam_b(30, -40, 130), &p);
        assert(fabsf(s.z_gap_change - 110.0f) < 0.1f && s.z_gap_change > TRACK_Z_GAP_WARN_MM);
        assert(s.disagree == (TRACK_MAX_Z_GAP_MM > 0));
        assert(((p.flags & TRACK_POS_VALID) != 0) == (TRACK_MAX_Z_GAP_MM == 0));
    }
    assert_target(&p, 0, 0, TRACK_MAX_Z_GAP_MM > 0 ? 0 : 55);
    track_update(&s, cam_a(30, -40, 20), cam_b(30, -40, 80), &p);     /* 60 mm: under the limit */
    assert(!s.disagree && (p.flags & TRACK_POS_VALID));
    settle(&s, 30, -40, 20, &p);
    assert(s.z_gap_change < 0.1f);
}

static void test_constant_height_error(void)
{
    /* A fixed height mismatch between the cameras is fine: it is part of the origin. */
    track_state_t s;
    track_position_t p = { 0 };
    track_init(&s);
    track_set_origin(&s);
    track_event_t event = TRACK_EVENT_NONE;
    for (unsigned i = 0; i < TRACK_ORIGIN_SAMPLES; i++) {
        event = track_update(&s, cam_a(0, 0, 0), cam_b(0, 0, 60), &p);
    }
    assert(event == TRACK_EVENT_ORIGIN_SET && fabsf(s.origin.z_gap + 60.0f) < 0.1f);
    for (int i = 0; i < 100; i++) {
        track_update(&s, cam_a(0, 0, 40), cam_b(0, 0, 100), &p);
        assert(p.flags & TRACK_POS_VALID);
    }
    assert_target(&p, 0, 0, 40);
}

int main(void)
{
    test_one_color();
    test_several_images();
    test_edges();
    test_band();
    test_different_colors();
    test_locate();
    test_origin();
    test_follow();
    test_constant_height_error();

    /* No flips: every whole-mm target in the range uses the same pose. */
    for (int x = TRACK_X_MIN_MM; x <= TRACK_X_MAX_MM; x++) {
        for (int y = TRACK_Y_MIN_MM; y <= TRACK_Y_MAX_MM; y++) {
            for (int z = TRACK_Z_MIN_MM; z <= TRACK_Z_MAX_MM; z++) {
                assert(same_pose((float)x, (float)y, (float)z));
            }
        }
    }
    assert(!same_pose((float)(TRACK_X_MIN_MM - 1), 0.0f, 0.0f));   /* elbow limit */

    uint8_t sigs[TRACK_NUM_SIGS];
    unsigned colors = listed(sigs);
    printf("PASS: band center, several images per reading, image edges, 3D position, origin, absolute following, limits, EMA, lost ball, "
           "no flips (camera B on the %s, %u color%s)\n",
           TRACK_CAM_B_ON_RIGHT ? "right" : "left", colors, colors == 1U ? "" : "s");
    return 0;
}
