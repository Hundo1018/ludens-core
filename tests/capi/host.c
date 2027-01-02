/* C host for tests/test_capi.mojo (ROADMAP 12.1).
 *
 * Drives build/libludens.so only through embed/ludens.h and prints
 * "key value" lines that the test compares with a native Mojo run of the
 * same scenario (tests/test_capi.mojo: `scenario`). Keep the two in step.
 */
#include <math.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "ludens.h"

typedef struct {
    ld_body player;
    int64_t pre_calls;
    int64_t post_calls;
    int64_t began;
    int64_t ended;
} host_state;

/* Moves the player around a square: 1 s per side at 3 m/s. */
static int32_t drive_player(ld_world* w, double dt, int64_t tick, void* user) {
    (void)dt;
    host_state* s = (host_state*)user;
    static const float vx[4] = {3.0f, 0.0f, -3.0f, 0.0f};
    static const float vz[4] = {0.0f, 3.0f, 0.0f, -3.0f};
    float st[13];
    if (ld_body_get_state(w, s->player, st) != LD_OK) return 1;
    int k = (int)((tick / 60) % 4);
    s->pre_calls++;
    return ld_body_set_velocity(w, s->player, vx[k], st[8], vz[k], 0.0f, 0.0f, 0.0f) == LD_OK ? 0 : 2;
}

static int32_t count_post(ld_world* w, double dt, int64_t tick, void* user) {
    (void)w; (void)dt; (void)tick;
    ((host_state*)user)->post_calls++;
    return 0;
}

static int32_t on_contact(ld_world* w, const ld_contact_event* ev, void* user) {
    (void)w;
    host_state* s = (host_state*)user;
    if (ev->kind == LD_EVENT_BEGAN) s->began++;
    if (ev->kind == LD_EVENT_ENDED) s->ended++;
    return 0;
}

static int32_t destroy_inside(ld_world* w, double dt, int64_t tick, void* user) {
    (void)dt; (void)tick;
    *(int32_t*)user = ld_world_destroy(w);
    return 0;
}

/* Fails on its third call. */
static int32_t fail_third(ld_world* w, double dt, int64_t tick, void* user) {
    (void)w; (void)dt; (void)tick;
    return ++*(int*)user == 3 ? 7 : 0;
}

/* ABI 0.6 (17.90): the same events as ld_contact_event_ex records. */
static int64_t ex_total, ex_impulse, ex_mat7, ex_flag_ok, ex_mismatch, ex_tangent;
static int check_events_ex(ld_world* w, const ld_contact_event* evs, int64_t n) {
    ld_contact_event_ex* ex = (ld_contact_event_ex*)malloc(sizeof(ld_contact_event_ex) * (size_t)(n + 1));
    if (n > 0 && ld_world_get_events_ex(w, ex, n - 1) != LD_ERR_BUFFER) { printf("ex short buffer accepted\n"); return 1; }
    if (ld_world_get_events_ex(w, ex, n) != n) { printf("get_events_ex mismatch\n"); return 1; }
    for (int64_t i = 0; i < n; i++) {
        ex_total++;
        ex_mismatch += !(ex[i].tick == evs[i].tick && ex[i].a == evs[i].a && ex[i].b == evs[i].b &&
                         ex[i].kind == evs[i].kind && ex[i].feature == evs[i].feature);
        ex_impulse += ex[i].normal_impulse > 0.0f;
        ex_mat7 += ex[i].material_a == 7u || ex[i].material_b == 7u;
        ex_flag_ok += (ex[i].flags == (uint32_t)LD_EVENT_FLAG_PERSISTENT) == (ex[i].kind == LD_EVENT_STAY);
        ex_tangent += ex[i].tangent_vel_x != 0.0f || ex[i].tangent_vel_y != 0.0f || ex[i].tangent_vel_z != 0.0f;
    }
    free(ex);
    return 0;
}

/* Reads the last step's event buffer; checks a short buffer is refused. */
static int drain_events(ld_world* w, int64_t* total, int64_t* began) {
    int64_t n = ld_world_event_count(w);
    ld_contact_event* evs = (ld_contact_event*)malloc(sizeof(ld_contact_event) * (size_t)(n + 1));
    if (n > 0 && ld_world_get_events(w, evs, n - 1) != LD_ERR_BUFFER) { printf("short buffer accepted\n"); return 1; }
    if (ld_world_get_events(w, evs, n) != n) { printf("get_events mismatch\n"); return 1; }
    for (int64_t i = 0; i < n; i++) *began += evs[i].kind == LD_EVENT_BEGAN;
    *total += n;
    if (check_events_ex(w, evs, n) != 0) return 1;
    free(evs);
    return 0;
}

/* ABI 0.4 (17.78): worlds on threads */
typedef struct {
    ld_world* w;
    int32_t ticks;
    int32_t rc;
    uint64_t hash;
} job;

static void* run_job(void* p) {
    job* j = (job*)p;
    j->rc = ld_world_step_ticks(j->w, j->ticks);
    ld_world_hash(j->w, &j->hash);
    return NULL;
}

static void* poke(void* p) {
    job* j = (job*)p;
    j->rc = (int32_t)ld_world_tick(j->w);
    return NULL;
}

static ld_world* build(host_state* s) {
    ld_world* w = NULL;
    if (ld_world_create(1.0 / 60.0, 0.0f, -9.8f, 0.0f, &w) != LD_OK) return NULL;
    ld_body_add_box(w, 0.0f, -0.5f, 0.0f, 20.0f, 0.5f, 20.0f, 0.0f, 1);
    for (int i = 0; i < 4; i++)
        for (int k = 0; k < 2; k++)
            ld_body_add_box(w, -3.0f + 2.0f * (float)i, 0.25f + 0.51f * (float)k, 2.0f, 0.25f, 0.25f, 0.25f, 1.0f, 0);
    for (int i = 0; i < 3; i++)
        ld_body_add_sphere(w, -2.0f + 2.0f * (float)i, 1.0f + 0.5f * (float)i, -2.0f, 0.3f, 0.5f, 0);
    s->player = ld_body_add_box(w, 0.0f, 0.4f, 0.0f, 0.4f, 0.4f, 0.4f, 2.0f, 0);
    ld_body_set_material(w, s->player, 7u);
    ld_world_add_system(w, LD_PHASE_PRE, drive_player, s);
    ld_world_add_system(w, LD_PHASE_POST, count_post, s);
    ld_world_subscribe_contacts(w, (1 << LD_EVENT_BEGAN) | (1 << LD_EVENT_ENDED), on_contact, s);
    return w;
}

/* 0.10 entity events: what each subscriber got, in order */
typedef struct ent_log {
    char text[512];
    int n;
    ld_entity stop_at;
    int64_t stop_code;
    ld_entity send_to;
} ent_log;
static ent_log elog;

static int32_t on_entity(ld_world* w, const ld_entity_event* ev, void* user) {
    if (ev->kind != LD_EVENT_SENT) return 0;
    elog.n += snprintf(elog.text + elog.n, sizeof(elog.text) - (size_t)elog.n, "%s%lld", (const char*)user, (long long)ev->code);
    if (ev->code == 1 && ev->at == ev->target) ld_entity_send_event(w, elog.send_to, 9, 0);
    if (ev->code == 5) return -3;
    return ev->at == elog.stop_at && ev->code == elog.stop_code ? LD_EVENT_STOP : 0;
}

static int32_t on_landing(ld_world* w, const ld_entity_event* ev, void* user) {
    ld_contact_event c[64];
    int64_t n = ld_world_get_events(w, c, 64);
    int32_t* hits = (int32_t*)user;
    if (ev->kind == LD_EVENT_BEGAN && ev->value < n && c[ev->value].kind == LD_EVENT_BEGAN && c[ev->value].tick == ev->tick)
        hits[ev->at == LD_NO_ENTITY ? 1 : 0]++;
    return 0;
}

int main(void) {
    printf("abi %u\n", ld_abi_version());

    /* -- scenario: 120 frames through the accumulator, then 120 fixed ticks */
    host_state s = {0};
    ld_world* w = build(&s);
    if (!w) { printf("create failed\n"); return 1; }
    int64_t frame_events = 0;
    int64_t buffered_began = 0;
    for (int f = 0; f < 120; f++) {
        if (ld_world_step(w, 1.0 / 60.0) < 0) { printf("step failed\n"); return 1; }
        if (drain_events(w, &frame_events, &buffered_began) != 0) return 1;
    }
    int32_t ran = ld_world_step_ticks(w, 120);
    if (drain_events(w, &frame_events, &buffered_began) != 0) return 1;
    uint64_t h = 0;
    ld_world_hash(w, &h);
    printf("ran %d\n", ran);
    printf("evex %lld %lld %lld %lld %lld %lld %zu\n", (long long)ex_total, (long long)ex_mismatch, (long long)ex_impulse,
           (long long)ex_mat7, (long long)ex_flag_ok, (long long)ex_tangent, sizeof(ld_contact_event_ex));
    printf("tick %lld\n", (long long)ld_world_tick(w));
    printf("hash %016llx\n", (unsigned long long)h);
    printf("pre %lld post %lld\n", (long long)s.pre_calls, (long long)s.post_calls);
    printf("began %lld ended %lld buffered_began %lld events %lld\n", (long long)s.began, (long long)s.ended,
           (long long)buffered_began, (long long)frame_events);
    float st[13];
    ld_body_get_state(w, s.player, st);
    printf("player %.6f %.6f %.6f\n", st[0], st[1], st[2]);
    printf("bodies %lld\n", (long long)ld_world_body_count(w));

    /* -- queries */
    ld_body hit_body = -1;
    float hit[7];
    int32_t r = ld_world_raycast(w, 0.0f, 5.0f, -2.0f, 0.0f, -1.0f, 0.0f, 20.0f, &hit_body, hit);
    printf("ray %d body %lld t %.4f\n", r, (long long)hit_body, hit[0]);
    printf("ray_miss %d\n", ld_world_raycast(w, 0.0f, 5.0f, 0.0f, 0.0f, 1.0f, 0.0f, 20.0f, &hit_body, hit));
    int64_t nb = ld_world_body_count(w);
    ld_body* hs = (ld_body*)malloc(sizeof(ld_body) * (size_t)nb);
    float* ps = (float*)malloc(sizeof(float) * 7 * (size_t)nb);
    int64_t small_rc = ld_world_get_bodies(w, hs, ps, nb - 1);
    int64_t got = ld_world_get_bodies(w, hs, ps, nb);
    printf("get_bodies %lld small %lld\n", (long long)got, (long long)small_rc);
    printf("last_pose_is_player %d\n", hs[nb - 1] == s.player && ps[7 * (nb - 1)] == st[0]);
    free(hs);
    free(ps);

    /* -- save / continue / load / continue: same world */
    int64_t sz = ld_world_save_size(w);
    uint8_t* blob = (uint8_t*)malloc((size_t)sz);
    int64_t save_small = ld_world_save(w, blob, sz - 1);
    int64_t saved = ld_world_save(w, blob, sz);
    printf("save %lld of %lld small %lld\n", (long long)saved, (long long)sz, (long long)save_small);
    ld_world_step_ticks(w, 60);
    uint64_t ha = 0, hb = 0;
    ld_world_hash(w, &ha);
    printf("load %d\n", ld_world_load(w, blob, sz));
    ld_world_step_ticks(w, 60);
    ld_world_hash(w, &hb);
    printf("replay_equal %d\n", ha == hb);
    blob[0] ^= 0xFF;
    printf("load_garbage %d\n", ld_world_load(w, blob, sz));
    printf("load_short %d\n", ld_world_load(w, blob, 5));
    free(blob);

    /* -- 0.7 module-swap transfer: same world, registered names must match */
    int64_t tsz = ld_world_transfer_size(w, (const uint8_t*)"zone\nsensor");
    uint8_t* tb = (uint8_t*)malloc((size_t)tsz);
    int64_t tsaved = ld_world_transfer_save(w, (const uint8_t*)"zone\nsensor", tb, tsz);
    int64_t tsmall = ld_world_transfer_save(w, (const uint8_t*)"zone\nsensor", tb, tsz - 1);
    ld_world_step_ticks(w, 60);
    uint64_t ta = 0, tc = 0;
    ld_world_hash(w, &ta);
    int32_t t_ok = ld_world_transfer_load(w, (const uint8_t*)"sensor\nzone", tb, tsz);
    ld_world_step_ticks(w, 60);
    ld_world_hash(w, &tc);
    int32_t t_reg = ld_world_transfer_load(w, (const uint8_t*)"zone", tb, tsz);
    int32_t t_none = ld_world_transfer_load(w, NULL, tb, tsz);
    int32_t t_trunc = ld_world_transfer_load(w, (const uint8_t*)"zone\nsensor", tb, tsz - 1);
    tb[8] = 99;
    int32_t t_ver = ld_world_transfer_load(w, (const uint8_t*)"zone\nsensor", tb, tsz);
    tb[8] = 1;
    tb[0] ^= 0xFF;
    int32_t t_magic = ld_world_transfer_load(w, (const uint8_t*)"zone\nsensor", tb, tsz);
    printf("xfer saved_eq_size %d small %lld ok %d replay_equal %d reg %d none %d trunc %d ver %d magic %d\n",
           (int)(tsaved == tsz), (long long)tsmall, t_ok, (int)(ta == tc), t_reg, t_none, t_trunc, t_ver, t_magic);
    tb[0] ^= 0xFF;
    ld_world_transfer_load(w, (const uint8_t*)"zone\nsensor", tb, tsz); /* rewind: the rest of the host continues from here */
    free(tb);

    /* -- error paths */
    char msg[256];
    printf("null_world %d\n", ld_world_step(NULL, 0.1));
    ld_body victim = ld_body_add_sphere(w, 5.0f, 3.0f, 5.0f, 0.2f, 1.0f, 0);
    int32_t rm1 = ld_body_remove(w, victim);
    int32_t rm2 = ld_body_remove(w, victim);
    printf("remove %d again %d\n", rm1, rm2);
    ld_body reuse = ld_body_add_sphere(w, 5.0f, 3.0f, 5.0f, 0.2f, 1.0f, 0);
    printf("slot_reused %d stale_alive %d new_alive %d\n", (int)((reuse & 0xFFFFFFFF) == (victim & 0xFFFFFFFF)),
           ld_body_alive(w, victim), ld_body_alive(w, reuse));
    printf("stale_velocity %d\n", ld_body_set_velocity(w, victim, 1, 0, 0, 0, 0, 0));
    printf("nan_box %lld\n", (long long)ld_body_add_box(w, NAN, 0, 0, 1, 1, 1, 1, 0));
    int64_t len = ld_world_last_error(w, msg, sizeof msg);
    printf("msg_len_ok %d\n", len > 0 && (int64_t)strlen(msg) == (len < 255 ? len : 255));
    printf("zero_mass %lld\n", (long long)ld_body_add_sphere(w, 0, 0, 0, 1, 0, 0));
    printf("bad_phase %lld\n", (long long)ld_world_add_system(w, 9, count_post, NULL));
    printf("null_out %d\n", ld_body_get_state(w, s.player, NULL));
    /* ABI 0.6 (17.90): frame export vs the pose query */
    {
        int64_t fsz = ld_world_frame_size(w);
        uint64_t* fbuf = (uint64_t*)malloc((size_t)fsz);
        int64_t fw = ld_world_export_frame(w, (uint8_t*)fbuf, fsz);
        int64_t nb2 = ld_world_body_count(w);
        ld_body* h2 = (ld_body*)malloc(sizeof(ld_body) * (size_t)nb2);
        float* p2 = (float*)malloc(sizeof(float) * 7 * (size_t)nb2);
        ld_world_get_bodies(w, h2, p2, nb2);
        int64_t same = 1;
        const uint8_t* rec = (const uint8_t*)fbuf + 24;
        for (int64_t i = 0; i < nb2; i++) {
            const int64_t* rh = (const int64_t*)(rec + 72 * i);
            const float* rf = (const float*)(rec + 72 * i + 8);
            same &= *rh == h2[i];
            for (int k = 0; k < 3; k++) same &= rf[k] == p2[7 * i + k];
            for (int k = 0; k < 4; k++) same &= rf[3 + k] == p2[7 * i + 3 + k];
        }
        printf("frame %lld %lld %lld %u %lld %lld %d\n", (long long)fsz, (long long)fw, (long long)(24 + 72 * nb2),
               ((const uint32_t*)fbuf)[0], (long long)(((const int64_t*)fbuf)[1] == nb2), (long long)same,
               ld_world_export_frame(w, (uint8_t*)fbuf, fsz - 1) == LD_ERR_BUFFER);
        free(fbuf); free(h2); free(p2);
    }
    /* ABI 0.6 (17.90): a destructible box thrown at the ground; its welds break and report events */
    {
        ld_world* fw = NULL;
        ld_world_create(1.0 / 60.0, 0.0f, -9.81f, 0.0f, &fw);
        ld_body_add_box(fw, 0.0f, -1.0f, 0.0f, 20.0f, 1.0f, 20.0f, 0.0f, 1);
        ld_body first = -1;
        int64_t nfrag = ld_world_add_fracture_box(fw, 0.0f, 4.0f, 0.0f, 0.5f, 0.5f, 0.5f, 12, 3, 2.0e3f, 1000.0f, &first);
        ld_body* fh = (ld_body*)malloc(sizeof(ld_body) * (size_t)(nfrag + 1));
        int64_t got = ld_world_get_fragments(fw, fh, nfrag);
        int64_t broken = 0, valid = 1;
        for (int f = 0; f < 120; f++) {
            ld_world_step_ticks(fw, 1);
            int64_t n = ld_world_fracture_event_count(fw);
            ld_fracture_event* fe = (ld_fracture_event*)malloc(sizeof(ld_fracture_event) * (size_t)(n + 1));
            if (ld_world_get_fracture_events(fw, fe, n) != n) { printf("fracture events mismatch\n"); return 1; }
            for (int64_t i = 0; i < n; i++) {
                broken += fe[i].kind == LD_FRACTURE_BOND_BROKEN;
                valid &= ld_body_alive(fw, fe[i].a) == 1;
            }
            free(fe);
        }
        uint8_t tiny[8];
        printf("fracture %lld %lld %d %lld %lld %d\n", (long long)nfrag, (long long)got, first == fh[0], (long long)broken,
               (long long)valid, (int)ld_world_save(fw, tiny, 8));
        printf("fracture_second %lld\n", (long long)ld_world_add_fracture_box(fw, 0, 9, 0, 0.5f, 0.5f, 0.5f, 4, 1, 2.0e3f, 1000.0f, NULL));
        free(fh);
        ld_world_destroy(fw);
    }
    /* ABI 0.6 (17.90): a dam break in a 2D FLIP tank; particles turning into bubbles are events */
    {
        ld_world* ww = NULL;
        ld_world_create(1.0 / 60.0, 0.0f, -9.81f, 0.0f, &ww);
        int64_t np = ld_world_add_water(ww, 80, 24, 0.025f, 0.0f, 0.0f, 0.25f, 0.5f, 5);
        int64_t total = 0, finite = 1, ordered = 1, last_tick = -1;
        for (int f = 0; f < 90; f++) {
            ld_world_step_ticks(ww, 1);
            int64_t n = ld_world_bubble_event_count(ww);
            ld_bubble_event* be = (ld_bubble_event*)malloc(sizeof(ld_bubble_event) * (size_t)(n + 1));
            if (ld_world_get_bubble_events(ww, be, n) != n) { printf("bubble events mismatch\n"); return 1; }
            for (int64_t i = 0; i < n; i++) {
                finite &= be[i].x == be[i].x && be[i].y == be[i].y && be[i].x >= 0.0f && be[i].x <= 2.0f && be[i].y >= 0.0f && be[i].y <= 0.6f;
                ordered &= be[i].tick >= last_tick;
                last_tick = be[i].tick;
            }
            total += n;
            free(be);
        }
        uint8_t tiny[8];
        printf("water %lld %lld %lld %lld\n", (long long)np, (long long)(total > 0), (long long)(finite && ordered), (long long)ld_world_save(ww, tiny, 8));
        printf("water_second %lld\n", (long long)ld_world_add_water(ww, 8, 8, 0.1f, 0, 0, 0.5f, 0.5f, 1));
        printf("water_bad %lld\n", (long long)ld_world_add_water(ww, 1, 8, 0.1f, 0, 0, 0.5f, 0.5f, 1));
        ld_world_destroy(ww);
    }
    /* ABI 0.3: physics capture */
    printf("capture_bad %d\n", ld_world_capture_begin(w, 0));
    ld_world_capture_begin(w, 10);
    ld_world_step_ticks(w, 25);
    ld_world_capture_end(w);
    ld_world_step_ticks(w, 5);
    int64_t csize = ld_world_capture_size(w);
    uint8_t* cbuf = (uint8_t*)malloc((size_t)csize);
    int64_t cread = ld_world_capture_read(w, cbuf, csize);
    int64_t cframes = 0;
    memcpy(&cframes, cbuf + 24, 8);
    printf("capture_read_all %d\n", csize > 32 && cread == csize);
    printf("capture_frames %lld\n", (long long)cframes);
    printf("capture_small %lld\n", (long long)ld_world_capture_read(w, cbuf, 8));
    free(cbuf);
    printf("bad_dt %d\n", ld_world_create(0.0, 0, 0, 0, &w) == LD_ERR_ARG);
    int calls = 0;
    int64_t t0 = ld_world_tick(w);
    int64_t fid = ld_world_add_system(w, LD_PHASE_PRE, fail_third, &calls);
    int32_t frc = ld_world_step_ticks(w, 10);
    printf("callback_fail %d ticks_done %lld\n", frc, (long long)(ld_world_tick(w) - t0));
    ld_world_remove_system(w, fid);
    int32_t inner = 0;
    ld_world_add_system(w, LD_PHASE_POST, destroy_inside, &inner);
    ld_world_step_ticks(w, 1);
    printf("destroy_inside %d\n", inner);
    printf("destroy %d\n", ld_world_destroy(w));

    /* -- ABI 0.4: two worlds stepped at once on two threads == one alone */
    host_state s1 = {0}, s2 = {0}, s3 = {0};
    ld_world* w1 = build(&s1);
    ld_world* w2 = build(&s2);
    ld_world* w3 = build(&s3);
    uint64_t h3 = 0;
    ld_world_step_ticks(w3, 120);
    ld_world_hash(w3, &h3);
    job j1 = {w1, 120, 0, 0}, j2 = {w2, 120, 0, 0};
    pthread_t t1, t2;
    pthread_create(&t1, NULL, run_job, &j1);
    pthread_create(&t2, NULL, run_job, &j2);
    pthread_join(t1, NULL);
    pthread_join(t2, NULL);
    printf("two_worlds_parallel %d\n", j1.rc == 120 && j2.rc == 120 && j1.hash == h3 && j2.hash == h3);
    /* thread binding */
    ld_world_bind_thread(w1, 1);
    job pk = {w1, 0, 0, 0};
    pthread_create(&t1, NULL, poke, &pk);
    pthread_join(t1, NULL);
    int32_t refused = pk.rc;
    int32_t own = (int32_t)ld_world_tick(w1);
    ld_world_bind_thread(w1, 0);
    pthread_create(&t1, NULL, poke, &pk);
    pthread_join(t1, NULL);
    printf("thread_refused %d own_tick %d after_unbind %d bad_flag %d\n", refused, own, pk.rc, ld_world_bind_thread(w1, 7));
    /* layers and user values */
    ld_body lay_a = ld_body_add_box(w3, 2.0f, 10.0f, 0.0f, 0.5f, 0.5f, 0.5f, 0.0f, 1);
    ld_body lay_b = ld_body_add_box(w3, 4.0f, 10.0f, 0.0f, 0.5f, 0.5f, 0.5f, 0.0f, 1);
    ld_body_set_layer(w3, lay_a, 1u, 0xFFFFFFFFu);
    ld_body_set_layer(w3, lay_b, 2u, 0xFFFFFFFFu);
    ld_body ray_b = -1;
    float rhit[7];
    int32_t ra = ld_world_raycast_mask(w3, 0.0f, 10.0f, 0.0f, 1.0f, 0.0f, 0.0f, 10.0f, 0xFFFFFFFFu, &ray_b, rhit);
    int all_near = ra == 1 && ray_b == lay_a;
    int32_t rb = ld_world_raycast_mask(w3, 0.0f, 10.0f, 0.0f, 1.0f, 0.0f, 0.0f, 10.0f, 2u, &ray_b, rhit);
    int only_far = rb == 1 && ray_b == lay_b;
    printf("mask_ray %d %d none %d\n", all_near, only_far, ld_world_raycast_mask(w3, 0.0f, 10.0f, 0.0f, 1.0f, 0.0f, 0.0f, 10.0f, 4u, &ray_b, rhit));
    ld_body_set_user(w3, s3.player, 0xABCDEF0123ull);
    uint64_t uv = 0;
    ld_body_get_user(w3, s3.player, &uv);
    printf("user %d find %d missing %lld\n", uv == 0xABCDEF0123ull, ld_world_find_user(w3, 0xABCDEF0123ull) == s3.player,
           (long long)ld_world_find_user(w3, 42));
    ld_world_destroy(w1);
    ld_world_destroy(w2);
    ld_world_destroy(w3);

    /* -- 0.8 (17.97): capsule, kinematic body, surface materials, the four joint kinds (test_capi's native_abi8) */
    {
        ld_world* j8 = NULL;
        ld_world_create(1.0 / 60.0, 0.0f, -9.8f, 0.0f, &j8);
        ld_body_add_box(j8, 0.0f, -0.5f, 0.0f, 20.0f, 0.5f, 20.0f, 0.0f, 1);
        int32_t mf = ld_material_set_friction(j8, 0, 0.25f);
        int32_t ms = ld_material_set_softness(j8, 0, 30.0f, 0.5f);
        ld_body cap = ld_body_add_capsule(j8, 0.0f, 2.0f, 0.0f, 0.25f, 0.5f, 1.0f, 0);
        ld_body kin = ld_body_add_box(j8, 3.0f, 0.5f, 0.0f, 0.5f, 0.5f, 0.5f, 1.0f, 0);
        int32_t kr = ld_body_set_kinematic(j8, kin);
        ld_body_set_velocity(j8, kin, -1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
        ld_body ja = ld_body_add_box(j8, -2.0f, 3.0f, 0.0f, 0.25f, 0.25f, 0.25f, 0.0f, 1);
        ld_body jb = ld_body_add_box(j8, -2.0f, 2.0f, 0.0f, 0.25f, 0.25f, 0.25f, 1.0f, 0);
        ld_body jc = ld_body_add_box(j8, -2.0f, 1.0f, 0.0f, 0.25f, 0.25f, 0.25f, 1.0f, 0);
        ld_body jd = ld_body_add_box(j8, -1.0f, 1.0f, 0.0f, 0.25f, 0.25f, 0.25f, 1.0f, 0);
        ld_body je = ld_body_add_box(j8, -1.0f, 2.0f, 0.0f, 0.25f, 0.25f, 0.25f, 1.0f, 0);
        int64_t j_ball = ld_joint_add_ball(j8, ja, jb, 0.0f, -0.5f, 0.0f, 0.0f, 0.5f, 0.0f);
        int64_t j_dist = ld_joint_add_distance(j8, jb, jc, 0.0f, -0.25f, 0.0f, 0.0f, 0.25f, 0.0f, 0.5f);
        int64_t j_hinge = ld_joint_add_hinge(j8, jc, jd, 0.5f, 0.0f, 0.0f, -0.5f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f);
        int64_t j_weld = ld_joint_add_weld(j8, jd, je, 0.0f, 0.5f, 0.0f, 0.0f, -0.5f, 0.0f);
        ld_world_step_ticks(j8, 120);
        int32_t jr = ld_joint_remove(j8, j_weld);
        ld_world_step_ticks(j8, 60);
        uint64_t h8 = 0;
        ld_world_hash(j8, &h8);
        printf("abi8 %llx joints %lld %lld %lld %lld count %lld ok %d %d %d %d cap %d\n", (unsigned long long)h8,
               (long long)j_ball, (long long)j_dist, (long long)j_hinge, (long long)j_weld,
               (long long)ld_world_joint_count(j8), mf, ms, kr, jr, cap >= 0);
        ld_body_remove(j8, je);
        printf("abi8_err %lld %lld %lld %d %d %d %d\n",
               (long long)ld_joint_add_ball(j8, je, ja, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f),
               (long long)ld_joint_add_distance(j8, ja, jb, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, -1.0f),
               (long long)ld_body_add_capsule(j8, 0.0f, 5.0f, 0.0f, -1.0f, 0.5f, 1.0f, 0),
               ld_joint_remove(j8, 99), ld_body_set_kinematic(j8, je), ld_material_set_friction(j8, 70000, 0.5f),
               ld_material_set_softness(j8, 0, -1.0f, 0.5f));
        /* ld_world_set_poses says why it refused: the reason is typed, not read from the text (17.110) */
        float flat[9] = {0};
        ld_body field = ld_body_add_heightfield(j8, flat, 3, 3, 1.0f, 50.0f, 50.0f);
        ld_body gone[2] = {ja, je}, live[2] = {ja, jb}, turned[1] = {field};
        float up[14] = {0, 9, 0, 0, 0, 0, 1, 0, 12, 0, 0, 0, 0, 1};
        float nan_pose[14] = {0, 9, 0, 0, 0, 0, 1, 0, NAN, 0, 0, 0, 0, 1};
        float no_quat[14] = {0, 9, 0, 0, 0, 0, 1, 0, 12, 0, 0, 0, 0, 0};
        float turn[7] = {50, 0, 50, 0, 0.70710678f, 0, 0.70710678f};
        printf("poses_err %lld %lld %lld %lld %lld\n", (long long)ld_world_set_poses(j8, gone, up, 2),
               (long long)ld_world_set_poses(j8, live, nan_pose, 2), (long long)ld_world_set_poses(j8, live, no_quat, 2),
               (long long)ld_world_set_poses(j8, turned, turn, 1), (long long)ld_world_set_poses(j8, live, up, 2));
        ld_world_destroy(j8);
    }

    /* -- 0.9 (17.97): queries, hull, triangle mesh, heightfield, joint limits / motor / spring / break (native_abi9) */
    {
        ld_world* q9 = NULL;
        ld_world_create(1.0 / 60.0, 0.0f, -9.8f, 0.0f, &q9);
        ld_body_add_box(q9, 0.0f, -0.5f, 0.0f, 20.0f, 0.5f, 20.0f, 0.0f, 1);
        float cube[24];
        for (int i = 0; i < 8; i++) {
            cube[3 * i] = -0.5f + (float)(i & 1);
            cube[3 * i + 1] = -0.5f + (float)((i >> 1) & 1);
            cube[3 * i + 2] = -0.5f + (float)((i >> 2) & 1);
        }
        ld_body hull = ld_body_add_hull(q9, 0.0f, 2.0f, 0.0f, cube, 8, 1.0f, 0);
        float ramp[12] = {-1.0f, 0.0f, -1.0f, 1.0f, 0.5f, -1.0f, 1.0f, 0.5f, 1.0f, -1.0f, 0.0f, 1.0f};
        int32_t rtris[6] = {0, 2, 1, 0, 3, 2};
        ld_body mesh = ld_body_add_trimesh(q9, 4.0f, 0.01f, 0.0f, ramp, 4, rtris, 6);
        float bump[9] = {0.0f, 0.25f, 0.0f, 0.25f, 0.5f, 0.25f, 0.0f, 0.25f, 0.0f};
        ld_body hf = ld_body_add_heightfield(q9, bump, 3, 3, 1.0f, -6.0f, -1.0f);
        ld_body rider = ld_body_add_sphere(q9, 4.0f, 2.0f, 0.0f, 0.25f, 1.0f, 0);
        ld_body pivot = ld_body_add_box(q9, -3.0f, 5.0f, 0.0f, 0.1f, 0.1f, 0.1f, 0.0f, 1);
        ld_body arm = ld_body_add_box(q9, -2.0f, 5.0f, 0.0f, 0.5f, 0.1f, 0.1f, 1.0f, 0);
        int64_t hj = ld_joint_add_hinge(q9, pivot, arm, 0.0f, 0.0f, 0.0f, -1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f);
        int32_t lim = ld_joint_set_limits(q9, hj, -0.25f, 0.25f);
        int32_t spr = ld_joint_set_spring(q9, hj, 2.0f, 0.5f, 0.0f);
        ld_body axle = ld_body_add_box(q9, 6.0f, 3.0f, -1.0f, 0.1f, 0.1f, 0.1f, 0.0f, 1);
        ld_body wheel = ld_body_add_box(q9, 6.0f, 3.0f, 0.0f, 0.5f, 0.5f, 0.1f, 1.0f, 0);
        int64_t mj = ld_joint_add_hinge(q9, axle, wheel, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f);
        int32_t mot = ld_joint_set_motor(q9, mj, 1, 2.0f, 100.0f, 5.0f, 1.0f);
        ld_body hook = ld_body_add_box(q9, 8.0f, 5.0f, 0.0f, 0.1f, 0.1f, 0.1f, 0.0f, 1);
        ld_body load = ld_body_add_box(q9, 8.0f, 4.0f, 0.0f, 0.25f, 0.25f, 0.25f, 50.0f, 0);
        int64_t bj = ld_joint_add_ball(q9, hook, load, 0.0f, -0.5f, 0.0f, 0.0f, 0.5f, 0.0f);
        int32_t brk = ld_joint_set_break(q9, bj, 100.0f, 100.0f);
        ld_world_step_ticks(q9, 120);
        uint64_t h9 = 0;
        ld_world_hash(q9, &h9);
        int64_t nfound = ld_world_overlap_sphere(q9, 0.0f, 0.5f, 0.0f, 0.75f, 0xFFFFFFFFu, NULL, 0);
        ld_body found[8];
        int64_t got = ld_world_overlap_sphere(q9, 0.0f, 0.5f, 0.0f, 0.75f, 0xFFFFFFFFu, found, 8);
        int has_hull = 0;
        for (int64_t i = 0; i < got; i++) has_hull |= found[i] == hull;
        int64_t small = ld_world_overlap_sphere(q9, 0.0f, 0.5f, 0.0f, 0.75f, 0xFFFFFFFFu, found, 0);
        ld_body sb = -1;
        float hit8[8];
        int32_t sw = ld_world_sweep_sphere(q9, -10.0f, 5.0f, 0.0f, 0.5f, 0.0f, -1.0f, 0.0f, 10.0f, 0xFFFFFFFFu, &sb, hit8);
        float qid[4] = {0.0f, 0.0f, 0.0f, 1.0f};
        int64_t ob = ld_world_overlap_box(q9, 4.0f, 0.3f, 0.0f, 1.0f, 0.3f, 1.0f, qid[0], qid[1], qid[2], qid[3], 0xFFFFFFFFu, found, 8);
        int has_mesh = 0;
        for (int64_t i = 0; i < ob; i++) has_mesh |= found[i] == mesh;
        printf("abi9 %llx set %d %d %d %d count %lld %lld %d small %lld sweep %d %.4f mesh %d hf %d\n", (unsigned long long)h9,
               lim, spr, mot, brk, (long long)nfound, (long long)got, has_hull, (long long)small, sw, hit8[0], has_mesh, hf >= 0);
        float flat4[12] = {0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 1.0f, 1.0f, 0.0f};
        int32_t badtri[3] = {0, 1, 9};
        printf("abi9_err %lld %lld %lld %d %d %lld\n",
               (long long)ld_body_add_hull(q9, 0.0f, 9.0f, 0.0f, flat4, 4, 1.0f, 0),
               (long long)ld_body_add_trimesh(q9, 0.0f, 0.0f, 0.0f, ramp, 4, badtri, 3),
               (long long)ld_body_add_heightfield(q9, bump, 1, 3, 1.0f, 0.0f, 0.0f),
               ld_joint_set_limits(q9, 99, 0.0f, 1.0f),
               ld_world_sweep_box(q9, 0.0f, 9.0f, 0.0f, 0.5f, 0.5f, 0.5f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 1.0f, 0xFFFFFFFFu, NULL, NULL),
               (long long)ld_world_overlap_sphere(q9, 0.0f, 0.0f, 0.0f, -1.0f, 0xFFFFFFFFu, NULL, 0));
        (void)rider;
        ld_world_destroy(q9);
    }

    /* -- 0.10 (17.97): entities: a cart with a mount and a turret, a level root, dimension, errors (native_abi10) */
    {
        ld_world* e10 = NULL;
        ld_world_create(1.0 / 60.0, 0.0f, -9.8f, 0.0f, &e10);
        ld_body_add_box(e10, 0.0f, -0.5f, 0.0f, 20.0f, 0.5f, 20.0f, 0.0f, 1);
        ld_body cart = ld_body_add_box(e10, 0.0f, 0.5f, 0.0f, 1.0f, 0.25f, 0.5f, 5.0f, 0);
        ld_body crate = ld_body_add_box(e10, 4.0f, 0.5f, 0.0f, 0.5f, 0.5f, 0.5f, 1.0f, 0);
        ld_entity ce = ld_body_entity(e10, cart), xe = ld_body_entity(e10, crate);
        float s45 = 0.70710678f;
        ld_entity level = ld_entity_spawn(e10, LD_NO_ENTITY, 10.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 3, -1);
        ld_entity mount = ld_entity_spawn(e10, ce, 0.0f, 0.5f, 0.0f, 0.0f, s45, 0.0f, s45, 3, -1);
        ld_entity turret = ld_entity_spawn(e10, mount, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 3, -1);
        int32_t sp1 = ld_entity_set_parent(e10, xe, level);
        ld_body_set_velocity(e10, cart, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
        ld_world_step_ticks(e10, 60);
        uint64_t h10 = 0;
        ld_world_hash(e10, &h10);
        float cp[13], wp[7], lp[7];
        ld_body_get_state(e10, cart, cp);
        int32_t gw = ld_entity_get_pose(e10, turret, LD_SPACE_WORLD, wp);
        int32_t gl = ld_entity_get_pose(e10, turret, LD_SPACE_LOCAL, lp);
        /* the mount turns +x into -z: the turret is 1 m along -z from the mount */
        printf("abi10 %llx %d get %d %d turret %.4f %.4f %.4f local %.4f\n", (unsigned long long)h10, sp1, gw, gl,
               wp[0] - cp[0], wp[1] - cp[1], wp[2] - cp[2], lp[0]);
        ld_entity up = 0, kids[8], all[8];
        ld_body eb = 0;
        int32_t dim = 0, plane = 0;
        ld_entity_get_parent(e10, turret, &up);
        int parent_ok = up == mount;
        ld_entity_get_parent(e10, level, &up);
        parent_ok += up == LD_NO_ENTITY;
        int64_t nk = ld_entity_children(e10, level, NULL, 0);
        int64_t nk2 = ld_entity_children(e10, level, kids, 8);
        int64_t nks = ld_entity_children(e10, level, kids + 1, 0);
        int kid_ok = kids[0] == xe;
        ld_entity_get_body(e10, xe, &eb);
        int body_ok = eb == crate;
        ld_entity_get_body(e10, mount, &eb);
        body_ok += eb == -1;
        ld_entity_get_dim(e10, ce, &dim, &plane);
        int64_t cnt = ld_world_entity_count(e10);
        int64_t nall = ld_world_get_entities(e10, all, 8);
        printf("abi10_tree parent %d kids %lld %lld %lld %d body %d dim %d %d count %lld %lld lower %d raise %d\n", parent_ok,
               (long long)nk, (long long)nk2, (long long)nks, kid_ok, body_ok, dim, plane, (long long)cnt, (long long)nall,
               ld_entity_request_lower(e10, ce, -1), ld_entity_request_raise(e10, ce));
        /* save, load into another world: the handles still name the same things */
        int64_t sz = ld_world_save_size(e10);
        uint8_t* blob = (uint8_t*)malloc((size_t)sz);
        ld_world_save(e10, blob, sz);
        ld_world* l10 = NULL;
        ld_world_create(1.0 / 60.0, 0.0f, -9.8f, 0.0f, &l10);
        int32_t ldr = ld_world_load(l10, blob, sz);
        free(blob);
        uint64_t h10b = 0;
        ld_world_hash(l10, &h10b);
        up = 0;
        ld_entity_get_parent(l10, turret, &up);
        printf("abi10_load %d same %d parent %d\n", ldr, h10b == h10, up == mount);
        /* errors change nothing; despawning the cart takes the mount, the turret and the body */
        printf("abi10_err %d %lld %lld %lld %d %d %d %d\n", ld_entity_set_parent(e10, ce, turret),
               (long long)ld_entity_spawn(e10, LD_NO_ENTITY, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 2, 0),
               (long long)ld_entity_spawn(e10, 12345, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 3, -1),
               (long long)ld_entity_spawn(e10, LD_NO_ENTITY, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 3, -1),
               ld_entity_set_local_pose(e10, ce, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f),
               ld_entity_get_pose(e10, turret, 7, wp), ld_entity_get_pose(e10, 12345, LD_SPACE_WORLD, wp),
               ld_entity_get_pose(e10, turret, LD_SPACE_WORLD, NULL));
        uint64_t h10c = 0;
        ld_world_hash(e10, &h10c);
        /* a static deck on a kinematic post follows it, and goes with the level when that is teleported */
        {
            ld_body post = ld_body_add_box(l10, 0.0f, 5.0f, 5.0f, 0.2f, 0.2f, 0.2f, 0.0f, 1);
            ld_body deck = ld_body_add_box(l10, 2.0f, 5.0f, 5.0f, 0.5f, 0.1f, 0.5f, 0.0f, 1);
            ld_body_set_kinematic(l10, post);
            ld_entity pe = ld_body_entity(l10, post), de = ld_body_entity(l10, deck);
            int32_t r1 = ld_entity_set_parent(l10, de, pe), r2 = ld_entity_set_parent(l10, pe, level);
            float a[13], b[13];
            ld_entity_set_local_pose(l10, pe, -10.0f, 6.0f, 5.0f, 0.0f, 0.0f, 0.0f, 1.0f);
            ld_world_step_ticks(l10, 1);
            ld_body_get_state(l10, deck, a);
            int32_t r3 = ld_entity_teleport(l10, level, 10.0f, 0.0f, -40.0f, 0.0f, 0.0f, 0.0f, 1.0f);
            ld_body_get_state(l10, deck, b);
            printf("abi10_follow %d %d %d moved %.4f %.4f teleported %.4f stale %d\n", r1, r2, r3, a[1], a[8], b[2],
                   ld_entity_teleport(l10, 12345, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f));
        }
        {
            ld_world* v = NULL;
            ld_world_create(1.0 / 60.0, 0.0f, -9.81f, 0.0f, &v);
            ld_body_add_box(v, 0.0f, -0.5f, 0.0f, 5.0f, 0.5f, 5.0f, 0.0f, 1);
            ld_entity root = ld_entity_spawn(v, LD_NO_ENTITY, 0, 0, 0, 0, 0, 0, 1, 3, -1);
            ld_entity mid = ld_entity_spawn(v, root, 0, 0, 0, 0, 0, 0, 1, 3, -1);
            ld_entity ball = ld_body_entity(v, ld_body_add_sphere(v, 0.0f, 0.55f, 0.0f, 0.5f, 1.0f, 0));
            ld_entity_set_parent(v, ball, mid);
            const int32_t sent = 1 << LD_EVENT_SENT;
            int32_t hits[2] = {0, 0};
            elog.stop_at = mid;
            elog.stop_code = 2;
            elog.send_to = root;
            ld_world_subscribe_entity(v, ball, sent, on_entity, "b");
            int64_t m1 = ld_world_subscribe_entity(v, mid, sent, on_entity, "m");
            ld_world_subscribe_entity(v, mid, sent, on_entity, "n");
            ld_world_subscribe_entity(v, root, sent | 1 << LD_EVENT_BEGAN, on_landing, hits);
            ld_world_subscribe_entity(v, root, sent, on_entity, "r");
            ld_world_subscribe_entity(v, LD_NO_ENTITY, sent | 1 << LD_EVENT_BEGAN, on_landing, hits);
            ld_world_subscribe_entity(v, LD_NO_ENTITY, sent, on_entity, "w");
            ld_entity_send_event(v, ball, 1, 0);
            ld_entity_send_event(v, ball, 2, 0);
            ld_world_step_ticks(v, 1);
            elog.n += snprintf(elog.text + elog.n, sizeof(elog.text) - (size_t)elog.n, "|");
            ld_world_step_ticks(v, 1);
            int32_t un = ld_world_unsubscribe_entity(v, m1);
            elog.n += snprintf(elog.text + elog.n, sizeof(elog.text) - (size_t)elog.n, "|");
            ld_entity_send_event(v, mid, 3, 0);
            ld_world_step_ticks(v, 60);
            printf("abi10_events %s hits %d %d un %d again %d\n", elog.text, hits[0], hits[1], un, ld_world_unsubscribe_entity(v, m1));
            ld_entity_send_event(v, ball, 5, 0);
            int32_t failed = ld_world_step_ticks(v, 1);
            printf("abi10_events_err %d %lld %lld %lld %d\n", failed,
                   (long long)ld_world_subscribe_entity(v, 12345, sent, on_entity, NULL),
                   (long long)ld_world_subscribe_entity(v, root, 0, on_entity, NULL),
                   (long long)ld_world_subscribe_entity(v, root, 16, on_entity, NULL), ld_entity_send_event(v, 12345, 1, 0));

            ld_entity got[4];
            uint64_t bits = 0;
            int32_t t1 = ld_entity_set_tags(v, ball, 0x8000000000000001ull), t2 = ld_entity_get_tags(v, ball, &bits);
            ld_entity_set_tags(v, mid, 1);
            int64_t both = ld_world_entities_tagged(v, 1, got, 4);
            int in_order = both == 2 && got[0] == mid && got[1] == ball;
            printf("abi10_tags %d %d %d order %d top %lld none %lld short %lld %d\n", t1, t2, bits == 0x8000000000000001ull, in_order,
                   (long long)ld_world_entities_tagged(v, 0x8000000000000000ull, NULL, 0),
                   (long long)ld_world_entities_tagged(v, 0, NULL, 0), (long long)ld_world_entities_tagged(v, 1, got, 1),
                   ld_entity_get_tags(v, 12345, &bits));
            int32_t j1 = ld_entity_join(v, ball, root), j2 = ld_entity_join(v, mid, root), j3 = ld_entity_join(v, root, root);
            int64_t mem = ld_entity_members(v, root, got, 4);
            int joined = mem == 2 && got[0] == ball && got[1] == mid;
            int64_t of = ld_entity_groups(v, ball, got, 4);
            joined = joined && of == 1 && got[0] == root;
            int32_t lv = ld_entity_leave(v, ball, root);
            printf("abi10_groups %d %d %d in %d leave %d left %lld stale %d %lld\n", j1, j2, j3, joined, lv,
                   (long long)ld_entity_members(v, root, NULL, 0), ld_entity_join(v, ball, 12345), (long long)ld_entity_members(v, 12345, NULL, 0));
            ld_world_destroy(v);
        }
        int32_t dsp = ld_entity_despawn(e10, ce);
        printf("abi10_despawn same %d rc %d alive %d %d %d body %d again %d null %d\n", h10c == h10, dsp,
               ld_entity_alive(e10, mount), ld_entity_alive(e10, turret), ld_entity_alive(e10, xe), ld_body_alive(e10, cart),
               ld_entity_despawn(e10, ce), ld_entity_alive(NULL, ce));
        ld_world_destroy(l10);
        ld_world_destroy(e10);
    }

    /* 0.10 levels: a persistent player with a ball on a joint and a mount goes A -> B */
    {
        ld_world *la = NULL, *lw = NULL;
        ld_world_create(1.0 / 60.0, 0, -9.8f, 0, &la);
        ld_body_add_box(la, 0, -0.5f, 0, 20, 0.5f, 20, 0, 1);
        ld_body lb = ld_body_add_box(la, 3, 0.5f, 0, 0.5f, 0.5f, 0.5f, 1, 0);
        ld_entity lr = ld_entity_spawn(la, LD_NO_ENTITY, 1, 0, 0, 0, 0, 0, 1, 3, -1);
        ld_entity_set_parent(la, ld_body_entity(la, lb), lr);
        ld_entity_set_tags(la, lr, 6);
        static char rows[65536];
        int64_t rn = ld_world_scene_size(la);
        int64_t rshort = ld_world_export_scene(la, rows, rn - 1);
        int64_t rw = ld_world_export_scene(la, rows, sizeof rows);
        ld_world_create(1.0 / 60.0, 0, -9.8f, 0, &lw);
        ld_entity sp[8];
        int64_t ni = ld_world_instantiate(lw, rows, rn, LD_NO_ENTITY, sp, 8);
        ld_body me = ld_body_add_box(lw, 0, 0.9f, 0, 0.4f, 0.4f, 0.4f, 2, 0);
        ld_body tail = ld_body_add_sphere(lw, 0, 0.5f, 1, 0.2f, 1, 0);
        ld_entity mee = ld_body_entity(lw, me);
        ld_entity_set_parent(lw, ld_body_entity(lw, tail), mee);
        int64_t jt = ld_joint_add_ball(lw, me, tail, 0, 0, 0.5f, 0, 0.4f, -0.5f);
        ld_entity mnt = ld_entity_spawn(lw, mee, 0, 1, 0, 0, 0, 0, 1, 3, -1);
        int32_t p0 = ld_entity_get_persistent(lw, mee), ps = ld_entity_set_persistent(lw, mee, 1), p1 = ld_entity_get_persistent(lw, mee);
        memset(&elog, 0, sizeof elog);
        ld_world_subscribe_entity(lw, mnt, 1 << LD_EVENT_SENT, on_entity, (void*)"m");
        ld_world_subscribe_entity(lw, sp[0], 1 << LD_EVENT_SENT, on_entity, (void*)"old");
        ld_world_step_ticks(lw, 30);
        uint64_t before = 0, after = 0;
        ld_world_hash(lw, &before);
        int64_t e1 = ld_world_change_level(lw, rows, rn - 1, NULL, NULL, 0);
        int64_t e2 = ld_world_change_level(lw, rows, rn, NULL, sp, 1);
        int64_t e3 = ld_world_instantiate(lw, rows, rn, 12345, NULL, 0);
        ld_world_hash(lw, &after);
        /* names and scene rows that are not UTF-8 (#498) */
        int64_t u1 = ld_world_transfer_size(lw, (const uint8_t*)"zo\xffne");
        uint8_t none8[8] = {0};
        int32_t u2 = ld_world_transfer_load(lw, (const uint8_t*)"zo\xffne", none8, 8);
        char row0 = rows[0];
        rows[0] = (char)0xFF;
        int64_t u3 = ld_world_change_level(lw, rows, rn, NULL, sp, 8);
        rows[0] = row0;
        uint64_t uh = 0;
        ld_world_hash(lw, &uh);
        printf("not_utf8 size %lld load %d level %lld same %d\n", (long long)u1, u2, (long long)u3, uh == before);
        ld_entity lroot = 0, oldsp = sp[1];
        int64_t nc = ld_world_change_level(lw, rows, rn, &lroot, sp, 8);
        ld_entity mnt2 = ld_world_kept_entity(lw, mnt);
        ld_entity up = 0;
        ld_entity_get_parent(lw, mnt2, &up);
        ld_entity_send_event(lw, mnt2, 7, 0);
        ld_world_step_ticks(lw, 60);
        uint64_t lh = 0;
        ld_world_hash(lw, &lh);
        printf("abi10_level %016llx n %lld %lld short %lld wrote %d persist %d %d %d same %d err %lld %lld %lld\n", (unsigned long long)lh,
               (long long)ni, (long long)nc, (long long)rshort, rw == rn, p0, ps, p1, before == after, (long long)e1, (long long)e2, (long long)e3);
        printf("abi10_kept parent %d body %d joint %lld gone %lld %lld old %d %d tags %d events %s\n",
               up == ld_world_kept_entity(lw, mee), ld_body_alive(lw, ld_world_kept_body(lw, me)), (long long)ld_world_kept_joint(lw, jt),
               (long long)ld_world_kept_entity(lw, oldsp), (long long)ld_world_kept_joint(lw, 99), ld_body_alive(lw, me), ld_entity_alive(lw, mee),
               (int)ld_world_entities_tagged(lw, 6, NULL, 0), elog.text);
        int32_t cl = ld_world_clear_level(lw);
        printf("abi10_clear %d left %lld root %d\n", cl, (long long)ld_world_body_count(lw), ld_entity_alive(lw, lroot));
        ld_world_destroy(la);
        ld_world_destroy(lw);
    }

    /* 0.11 (17.97 slice 6): shape assets, through a scene (native_assets) */
    {
        float cv[24], ground[25];
        int32_t mt[] = {0, 2, 1, 0, 3, 2};
        float mv[] = {-2, 0, -2, 2, 0.5f, -2, 2, 0.5f, 2, -2, 0, 2};
        for (int i = 0; i < 8; i++) { cv[3 * i] = (i & 1) ? 0.7f : -0.3f; cv[3 * i + 1] = (i & 2) ? 0.4f : -0.4f; cv[3 * i + 2] = (i & 4) ? 0.25f : -0.25f; }
        for (int i = 0; i < 25; i++) ground[i] = 0.125f * (float)(i % 3);
        ld_world *aw = NULL, *bw = NULL, *nw = NULL;
        ld_world_create(1.0 / 60.0, 0, -9.8f, 0, &aw);
        ld_world_create(1.0 / 60.0, 0, -9.8f, 0, &bw);
        ld_world_create(1.0 / 60.0, 0, -9.8f, 0, &nw);
        ld_world* both[] = {aw, bw};
        int32_t d = 0;
        for (int k = 0; k < 2; k++)
            d |= ld_asset_define_hull(both[k], 0x9c1d22aa5e0b7f31ull, cv, 8) | ld_asset_define_trimesh(both[k], 2, mv, 4, mt, 6)
                 | ld_asset_define_heightfield(both[k], 3, ground, 5, 5, 2, -4, -4);
        ld_body f = ld_body_add_asset(aw, 3, 0, 0, 0, 0, 0, 0, 1, 0, 1);
        ld_body_add_asset(aw, 2, 1, 1, 0, 0, 0, 0, 1, 0, 1);
        ld_body c = 0;
        for (int i = 0; i < 4; i++) c = ld_body_add_asset(aw, 0x9c1d22aa5e0b7f31ull, 0.25f * (float)i, 2.5f + (float)i, 0, 0, 0.6f, 0, 0.8f, 1.5f, 0);
        uint64_t id = 0, fid = 0, h1 = 0, h2 = 0, n0 = 0, n1 = 0;
        int32_t g = ld_body_get_asset(aw, c, &id) | ld_body_get_asset(aw, f, &fid);
        static char ar[65536];
        int64_t an = ld_world_export_scene(aw, ar, sizeof ar);
        ld_world_hash(nw, &n0);
        int64_t none = ld_world_instantiate(nw, ar, an, LD_NO_ENTITY, NULL, 0);
        int64_t none2 = ld_world_change_level(nw, ar, an, NULL, NULL, 0);
        ld_world_hash(nw, &n1);
        int64_t in = ld_world_instantiate(bw, ar, an, LD_NO_ENTITY, NULL, 0);
        ld_world_step_ticks(aw, 120);
        ld_world_hash(aw, &h1);
        ld_world_step_ticks(bw, 120);
        for (int k = 0; k < 2; k++) ld_world_entity_count(both[k]);
        ld_world_hash(bw, &h2);
        printf("abi11 %016llx same %d define %d ids %d %d in %lld none %lld %lld %d\n", (unsigned long long)h1, h1 == h2, d, g,
               id == 0x9c1d22aa5e0b7f31ull && fid == 3, (long long)in, (long long)none, (long long)none2, n0 == n1);
        cv[0] = -0.5f;
        int32_t used = ld_asset_define_hull(aw, 0x9c1d22aa5e0b7f31ull, cv, 8), fresh = ld_asset_define_hull(nw, 0x9c1d22aa5e0b7f31ull, cv, 8);
        ld_body_remove(aw, c);
        printf("abi11_err used %d fresh %d zero %d null %d undefined %lld dynamic %lld turned %lld stale %d out %d\n", used, fresh,
               ld_asset_define_hull(aw, 0, cv, 8), ld_asset_define_hull(aw, 9, NULL, 8),
               (long long)ld_body_add_asset(aw, 9, 0, 0, 0, 0, 0, 0, 1, 1, 0), (long long)ld_body_add_asset(aw, 2, 0, 0, 0, 0, 0, 0, 1, 1, 0),
               (long long)ld_body_add_asset(aw, 3, 0, 0, 0, 0, 0.6f, 0, 0.8f, 0, 1), ld_body_get_asset(aw, c, &id), ld_body_get_asset(aw, f, NULL));
        ld_world_destroy(aw);
        ld_world_destroy(bw);
        ld_world_destroy(nw);
    }

    /* 0.12 (17.97 slice 7): ropes (native_ropes) */
    {
        ld_world *rw = NULL, *sw = NULL;
        ld_world_create(1.0 / 60.0, 0, -9.8f, 0, &rw);
        ld_world_create(1.0 / 60.0, 0, -9.8f, 0, &sw);
        ld_body beam = ld_body_add_box(rw, 0, 5, 0, 0.5f, 0.1f, 0.5f, 0, 1);
        ld_body crate = ld_body_add_box(rw, 1, 4, 0, 0.25f, 0.25f, 0.25f, 2, 0);
        ld_body heavy = ld_body_add_box(rw, -1, 4, 0, 0.25f, 0.25f, 0.25f, 2, 0);
        int64_t r0 = ld_rope_add(rw, LD_ROPE_BODY, beam, 0, -0.1f, 0, LD_ROPE_BODY, crate, 0, 0.25f, 0, 2, 10, 0.25f, 0, 0, 0);
        int64_t r1 = ld_rope_add(rw, LD_ROPE_BODY, beam, 0, -0.1f, 0, LD_ROPE_BODY, heavy, 0, 0.25f, 0, 2, 10, 0.25f, 0, 0, 5);
        int64_t r2 = ld_rope_add(rw, LD_ROPE_POINT, 0, 3, 3, 0, LD_ROPE_FREE, 0, 4, 3, 0, 1.5f, 6, 0.25f, 0.0625f, 1e-6f, 0);
        static char rr[65536];
        int64_t rn = ld_world_export_scene(rw, rr, sizeof rr);
        ld_world_instantiate(sw, rr, rn, LD_NO_ENTITY, NULL, 0);
        ld_world* both[] = {rw, sw};
        int32_t c0 = 0, c1 = 0;
        uint64_t rh[2] = {0, 0}, was = 0, now = 0;
        for (int k = 0; k < 2; k++) {
            ld_world_step_ticks(both[k], 60);
            c0 = ld_rope_is_cut(both[k], 0);
            c1 = ld_rope_is_cut(both[k], 1);
            ld_rope_cut(both[k], 0, 3);
            ld_world_step_ticks(both[k], 30);
            ld_world_entity_count(both[k]);
            ld_world_hash(both[k], &rh[k]);
        }
        float rp[33];
        printf("abi12 %016llx add %lld %lld %lld cut %d %d points %lld %lld count %lld same %d\n", (unsigned long long)rh[0], (long long)r0,
               (long long)r1, (long long)r2, c0, c1, (long long)ld_rope_get_points(rw, r0, NULL, 0), (long long)ld_rope_get_points(rw, r0, rp, 11),
               (long long)ld_world_rope_count(rw), rh[0] == rh[1]);
        ld_body_remove(rw, heavy);
        ld_world_hash(rw, &was);
        int64_t e0 = ld_rope_add(rw, LD_ROPE_POINT, 0, 0, 0, 0, LD_ROPE_FREE, 0, 1, 0, 0, 0, 4, 1, 0, 0, 0);
        int64_t e1 = ld_rope_add(rw, 7, 0, 0, 0, 0, LD_ROPE_FREE, 0, 1, 0, 0, 1, 4, 1, 0, 0, 0);
        int64_t e2 = ld_rope_add(rw, LD_ROPE_POINT, 0, 0, 0, 0, LD_ROPE_BODY, crate, 0, 0, 0, 1, 4, 1, 0, 0, 0);
        int64_t e3 = ld_rope_add(rw, LD_ROPE_BODY, heavy, 0, 0, 0, LD_ROPE_FREE, 0, 1, 0, 0, 1, 4, 1, 0, 0, 0);
        int64_t e4 = ld_rope_get_points(rw, r0, rp, 10);
        int32_t e5 = ld_rope_cut(rw, r0, 10);
        ld_world_hash(rw, &now);
        int32_t gone = ld_rope_remove(rw, r2), gone2 = ld_rope_remove(rw, r2), gone3 = ld_rope_is_cut(rw, 99);
        printf("abi12_err arg %lld %lld %lld stale %lld buffer %lld segment %d remove %d %d %d same %d\n", (long long)e0, (long long)e1,
               (long long)e2, (long long)e3, (long long)e4, e5, gone, gone2, gone3, was == now);
        ld_entity_set_persistent(sw, ld_body_entity(sw, beam), 1);
        ld_entity_set_persistent(sw, ld_body_entity(sw, crate), 1);
        ld_world_clear_level(sw);
        int64_t k0 = ld_world_kept_rope(sw, 0), k1 = ld_world_kept_rope(sw, 1);
        printf("abi12_kept %lld %lld %lld\n", (long long)k0, (long long)k1, (long long)ld_world_rope_count(sw));
        ld_world_destroy(rw);
        ld_world_destroy(sw);
    }

    /* 0.13 (17.97 slice 8): cloths (native_cloths) */
    {
        ld_world *cw = NULL, *sw = NULL;
        ld_world_create(1.0 / 60.0, 0, -9.8f, 0, &cw);
        ld_world_create(1.0 / 60.0, 0, -9.8f, 0, &sw);
        static float cv[49 * 3], at[49 * 3], cp[49 * 3];
        static int32_t ct[36 * 6];
        int nt = 0;
        for (int j = 0; j < 7; j++)
            for (int i = 0; i < 7; i++) {
                int a = 7 * j + i;
                cv[3 * a] = 0.25f * i - 0.75f;
                cv[3 * a + 1] = 0;
                cv[3 * a + 2] = 0.25f * j - 0.75f;
                at[3 * a] = cv[3 * a] + 4;
                at[3 * a + 1] = 2;
                at[3 * a + 2] = cv[3 * a + 2];
                if (i < 6 && j < 6) {
                    int32_t q[] = {a, a + 7, a + 1, a + 1, a + 7, a + 8};
                    for (int k = 0; k < 6; k++) ct[nt++] = q[k];
                }
            }
        ld_asset_define_trimesh(cw, 5, cv, 49, ct, nt);
        ld_asset_define_trimesh(sw, 5, cv, 49, ct, nt);
        ld_body pole = ld_body_add_box(cw, 0, 3, -0.75f, 1, 0.1f, 0.1f, 0, 1);
        ld_body ball = ld_body_add_sphere(cw, 0, 1, 0, 0.25f, 1, 0);
        ld_cloth_spec hang = {.density = 0.25f, .thickness = 0.0625f, .friction = 0.3f, .bend = 1e-3f, .drag = 0.5f, .wind_z = 3};
        ld_cloth_spec weak = {.density = 0.25f, .thickness = 0.0625f, .friction = 0.5f, .stretch = 1e-6f, .bend = 1e-3f,
                              .max_stretch = 1.5f, .break_force = 4, .pushes = 1};
        ld_cloth_spec loose = {.density = 0.5f, .thickness = 0.03125f, .friction = 0.3f, .bend = 1e-3f};
        int32_t top[] = {0, 6}, low[] = {42, 48}, past[] = {49};
        ld_body poles[] = {pole, pole};
        int64_t c0 = ld_cloth_add_asset(cw, 5, 0, 2.75f, 0, 0, 0, 0, 1, top, poles, 2, &hang);
        int64_t c1 = ld_cloth_add_asset(cw, 5, 0, 2, 0, 0, 0, 0, 1, low, NULL, 2, &weak);
        int64_t c2 = ld_cloth_add(cw, at, 49, ct, nt, NULL, NULL, 0, &loose);
        static char cr[65536];
        int64_t no = ld_world_export_scene(cw, cr, sizeof cr);
        ld_world_step_ticks(cw, 60);
        int64_t t0 = ld_cloth_torn_count(cw, c0), t1 = ld_cloth_torn_count(cw, c1);
        ld_cloth_release(cw, c0, 6);
        ld_cloth_set_wind(cw, c0, 2, 0, 0);
        ld_cloth_remove(cw, c2);
        ld_world_step_ticks(cw, 30);
        ld_world_entity_count(cw);
        uint64_t ch = 0, was = 0, now = 0;
        ld_world_hash(cw, &ch);
        printf("abi13 %016llx add %lld %lld %lld torn %lld %lld points %lld %lld count %lld\n", (unsigned long long)ch, (long long)c0,
               (long long)c1, (long long)c2, (long long)t0, (long long)t1, (long long)ld_cloth_get_points(cw, c0, NULL, 0),
               (long long)ld_cloth_get_points(cw, c0, cp, 49), (long long)ld_world_cloth_count(cw));

        /* the two of assets, made afresh, through a scene */
        ld_world* fw = NULL;
        ld_world_create(1.0 / 60.0, 0, -9.8f, 0, &fw);
        ld_asset_define_trimesh(fw, 5, cv, 49, ct, nt);
        ld_body fp = ld_body_add_box(fw, 0, 3, -0.75f, 1, 0.1f, 0.1f, 0, 1);
        ld_body_add_sphere(fw, 0, 1, 0, 0.25f, 1, 0);
        ld_body fps[] = {fp, fp};
        ld_cloth_add_asset(fw, 5, 0, 2.75f, 0, 0, 0, 0, 1, top, fps, 2, &hang);
        ld_cloth_add_asset(fw, 5, 0, 2, 0, 0, 0, 0, 1, low, NULL, 2, &weak);
        int64_t rn = ld_world_export_scene(fw, cr, sizeof cr);
        int32_t rc = ld_world_instantiate(sw, cr, rn, LD_NO_ENTITY, NULL, 0) < 0;
        ld_world* both[] = {fw, sw};
        uint64_t sh[2] = {0, 0};
        for (int k = 0; k < 2; k++) {
            ld_world_step_ticks(both[k], 60);
            ld_world_entity_count(both[k]);
            ld_world_hash(both[k], &sh[k]);
        }
        printf("abi13_scene refused %lld in %d same %d\n", (long long)no, rc, sh[0] == sh[1]);

        ld_body gone = ld_body_add_sphere(cw, 9, 9, 9, 0.25f, 1, 0);
        ld_body_remove(cw, gone);
        ld_world_hash(cw, &was);
        ld_cloth_spec thin = loose;
        thin.thickness = 0;
        int32_t bad[] = {0, 1, 49};
        int64_t e0 = ld_cloth_add(cw, at, 49, ct, nt, NULL, NULL, 0, NULL);
        int64_t e1 = ld_cloth_add(cw, at, 49, ct, nt, NULL, NULL, 0, &thin);
        int64_t e2 = ld_cloth_add(cw, at, 49, bad, 3, NULL, NULL, 0, &loose);
        int64_t e3 = ld_cloth_add(cw, at, 49, ct, nt, past, NULL, 1, &loose);
        int64_t e4 = ld_cloth_add_asset(cw, 77, 0, 0, 0, 0, 0, 0, 1, NULL, NULL, 0, &loose);
        int64_t e5 = ld_cloth_add_asset(cw, 5, 0, 0, 0, 0, 0, 0, 2, NULL, NULL, 0, &loose);
        int64_t e6 = ld_cloth_add(cw, at, 49, ct, nt, NULL, NULL, 1, &loose);
        int64_t e7 = ld_cloth_add(cw, at, 49, ct, nt, past, &gone, 1, &loose);
        int64_t e8 = ld_cloth_get_points(cw, c0, cp, 48);
        int32_t e9 = ld_cloth_release(cw, c0, 6), e10 = ld_cloth_set_wind(cw, c0, NAN, 0, 0);
        int32_t e11 = ld_cloth_remove(cw, c2);
        int64_t e12 = ld_cloth_torn_count(cw, 99);
        ld_world_hash(cw, &now);
        printf("abi13_err arg %lld %lld %lld %lld %lld %lld %lld stale %lld buffer %lld state %d %d gone %d %lld same %d\n", (long long)e0, (long long)e1,
               (long long)e2, (long long)e3, (long long)e4, (long long)e5, (long long)e6, (long long)e7, (long long)e8, e9, e10, e11, (long long)e12,
               was == now);
        ld_entity_set_persistent(sw, ld_body_entity(sw, pole), 1);
        ld_world_clear_level(sw);
        int64_t k0 = ld_world_kept_cloth(sw, 0), k1 = ld_world_kept_cloth(sw, 1);
        printf("abi13_kept %lld %lld %lld\n", (long long)k0, (long long)k1, (long long)ld_world_cloth_count(sw));
        (void)ball;
        ld_world_destroy(cw);
        ld_world_destroy(sw);
        ld_world_destroy(fw);
    }

    /* 0.14 (17.97 slice 9): characters (native_characters) */
    {
        ld_world *cw = NULL, *fw = NULL, *sw = NULL;
        ld_world_create(1.0 / 60.0, 0, -9.8f, 0, &cw);
        ld_world_create(1.0 / 60.0, 0, -9.8f, 0, &fw);
        ld_world_create(1.0 / 60.0, 0, -9.8f, 0, &sw);
        ld_body floor = ld_body_add_box(cw, 0, -0.5f, 0, 20, 0.5f, 20, 0, 1);
        ld_body_add_box(cw, 2, 0.125f, 0, 1, 0.125f, 1, 0, 1);
        ld_body car = ld_body_add_box(cw, -3, 0.5f, 0, 1, 0.5f, 1, 2, 0);
        ld_character_spec sp;
        ld_character_spec_default(&sp);
        ld_body a = ld_character_add(cw, 0, 1, 0, NULL);
        ld_character_spec sb = sp;
        sb.radius = 0.25f;
        sb.half_height = 0.5f;
        sb.move_model = 1;
        sb.jump_speed = 4;
        sb.max_jumps = 2;
        ld_body b = ld_character_add(cw, 0, 1, 3, &sb);
        ld_character_set_input(cw, a, 3, 0, 0, 0);
        ld_character_set_input(cw, b, 0, 0, -2, 1);
        ld_world_step_ticks(cw, 40);
        int32_t m0 = -1, g0 = -1, m1 = -1, g1 = -1;
        ld_body under = -1, none = 0;
        ld_character_get_state(cw, a, &m0, &g0, &under);
        int32_t low = ld_character_crouch(cw, a, 0.25f);
        ld_world_step_ticks(cw, 20);
        ld_character_ride(cw, b, car, 0, 1.25f, 0);
        ld_body_set_velocity(cw, car, 2, 0, 0, 0, 0, 0);
        ld_world_step_ticks(cw, 30);
        ld_character_get_state(cw, b, &m1, &g1, &none);
        static char cr[65536];
        int64_t no = ld_world_export_scene(cw, cr, sizeof cr);
        ld_character_get_off(cw, b, 0, 1, 2);
        ld_world_step_ticks(cw, 30);
        uint64_t ch = 0, was = 0, now = 0;
        ld_world_hash(cw, &ch);
        printf("abi14 %016llx mode %d %d crouch %d ride %d %d %d count %lld\n", (unsigned long long)ch, m0, g0 && under != -1, low, m1, g1,
               none == -1, (long long)ld_world_character_count(cw));

        ld_body_add_box(fw, 0, -0.5f, 0, 20, 0.5f, 20, 0, 1);
        ld_character_add(fw, 0, 2, 0, &sp);
        ld_character_add(fw, 3, 2, 0, &sb);
        int64_t rn = ld_world_export_scene(fw, cr, sizeof cr);
        int32_t rc = ld_world_instantiate(sw, cr, rn, LD_NO_ENTITY, NULL, 0) < 0;
        ld_world* both[] = {fw, sw};
        uint64_t sh[2] = {0, 0};
        for (int k = 0; k < 2; k++) {
            ld_world_step_ticks(both[k], 60);
            ld_world_entity_count(both[k]);
            ld_world_hash(both[k], &sh[k]);
        }
        printf("abi14_scene refused %lld in %d same %d\n", (long long)no, rc, sh[0] == sh[1] && ld_world_character_count(sw) == 2);

        ld_body gone = ld_character_add(cw, 9, 3, 9, NULL);
        ld_body_remove(cw, gone);
        ld_world_hash(cw, &was);
        ld_character_spec thin = sp, odd = sp;
        thin.radius = 0;
        odd.move_model = 3;
        int64_t e0 = ld_character_add(cw, 0, 5, 0, &thin), e1 = ld_character_add(cw, 0, 5, 0, &odd);
        int32_t e2 = ld_character_set_input(cw, a, NAN, 0, 0, 0), e3 = ld_character_set_input(cw, car, 1, 0, 0, 0);
        int32_t e4 = ld_character_get_state(cw, floor, NULL, NULL, NULL), e5 = ld_character_get_off(cw, a, 0, 0, 0);
        int32_t e6 = ld_character_set_input(cw, gone, 1, 0, 0, 0), e7 = ld_character_ride(cw, a, gone, 0, 0, 0);
        ld_world_hash(cw, &now);
        printf("abi14_err arg %lld %lld %d %d %d %d stale %d %d same %d\n", (long long)e0, (long long)e1, e2, e3, e4, e5, e6, e7, was == now);
        ld_entity_set_persistent(cw, ld_body_entity(cw, a), 1);
        ld_world_clear_level(cw);
        printf("abi14_kept %lld %d\n", (long long)ld_world_character_count(cw), ld_body_alive(cw, a) == 0);
        ld_world_destroy(cw);
        ld_world_destroy(fw);
        ld_world_destroy(sw);
    }

    /* 0.15 (17.97 slice 10): origin and partition (native_stream) */
    {
        ld_world *pw = NULL, *part = NULL;
        ld_world_create(1.0 / 60.0, 0, -9.8f, 0, &pw);
        ld_world_create(1.0 / 60.0, 0, -9.8f, 0, &part);
        ld_body_add_box(part, 0, -0.5f, 0, 4, 0.5f, 4, 0, 1);
        ld_body_add_box(part, 0, 0.5f, 0, 0.5f, 0.5f, 0.5f, 1, 0);
        static char pr[65536];
        int64_t pn = ld_world_export_scene(part, pr, sizeof pr);
        ld_body crate[10];
        for (int i = 0; i < 10; i++) {
            ld_body_add_box(pw, (float)(8 * i), -0.5f, 0, 4, 0.5f, 4, 0, 1);
            crate[i] = ld_body_add_box(pw, (float)(8 * i), 0.5f, 0, 0.5f, 0.5f, 0.5f, 1, 0);
        }
        ld_body top = ld_body_add_box(pw, 64, 1.5f, 0, 0.5f, 0.5f, 0.5f, 1, 0);
        ld_joint_add_ball(pw, crate[8], top, 0, 0.5f, 0, 0, -0.5f, 0);
        double at[3] = {200, 0, 0}, eye[6] = {0, 0, 0, 0, 0, 0}, og[3] = {0, 0, 0}, wp[3] = {0, 0, 0};
        int64_t early = ld_world_stream(pw, eye, 1), early2 = ld_world_store_scene(pw, pr, pn, at, NULL);
        ld_stream_spec sp = {10, 14, 6, 0, 0};
        ld_world_set_streaming(pw, &sp);
        int64_t stored = ld_world_store_scene(pw, pr, pn, at, NULL);
        int64_t size[64], went = 0, came = 0, list[16], parcel = -1;
        int32_t in = -1, right = 1;
        for (int i = 0; i < 64; i++) size[i] = -1;
        for (int t = 0; t < 200; t++) {
            eye[0] = t * 0.5;
            int64_t n = ld_world_stream(pw, eye, 1);
            for (int64_t i = 0; i < n; i++) {
                ld_stream_event_get(pw, i, &parcel, &in);
                int64_t ents = ld_stream_event_list(pw, i, LD_STREAM_ENTITIES, list, 16);
                int64_t what = 100 * ents + ld_stream_event_list(pw, i, LD_STREAM_JOINTS, NULL, 0);
                for (int64_t k = 0; k < ents; k++) right &= ld_entity_alive(pw, list[k]) == in;
                if (in == 0) {
                    size[parcel] = what;
                } else if (size[parcel] >= 0) { /* not one of the stored scene */
                    went += size[parcel];
                    came += what;
                    size[parcel] = -1;
                } else {
                    right = 0;
                }
            }
            ld_world_step_ticks(pw, 1);
            if (t == 60) ld_world_shift_origin(pw, 32, 0, 0);
        }
        eye[0] = 200;
        ld_world_stream(pw, eye, 2);
        ld_world_step_ticks(pw, 30);
        uint64_t ph = 0, was = 0, now = 0;
        ld_world_hash(pw, &ph);
        ld_world_get_origin(pw, og);
        ld_body bs[64];
        int64_t nb = ld_world_get_bodies(pw, bs, NULL, 64);
        int found = 0;
        for (int64_t i = 0; i < nb; i++) {
            ld_body_get_world_position(pw, bs[i], wp);
            found |= wp[0] == 200;
        }
        printf("abi15 %016llx origin %g place %d stored %d\n", (unsigned long long)ph, og[0], found, stored == 2);
        printf("abi15_events went %lld came %lld right %d\n", (long long)went, (long long)came, right);
        ld_world_hash(pw, &was);
        ld_stream_spec narrow = {10, 10, 0, 0, 0};
        double nowhere[3] = {NAN, 0, 0};
        float flat[4] = {0, 0, 0, 0};
        int32_t e0 = ld_world_set_streaming(pw, &narrow), e2 = ld_world_shift_origin(pw, INFINITY, 0, 0);
        int64_t e1 = ld_world_stream(pw, nowhere, 1), e3 = ld_stream_event_get(pw, 99, NULL, NULL);
        int64_t e4 = ld_stream_event_list(pw, 0, 4, NULL, 0), e5 = ld_world_store_scene(pw, pr, pn, at, flat);
        ld_world_hash(pw, &now);
        printf("abi15_err arg %d %lld %d %lld %lld %lld state %lld %lld same %d\n", e0, (long long)e1, e2, (long long)e3, (long long)e4,
               (long long)e5, (long long)early, (long long)early2, was == now);
        ld_world_destroy(pw);
        ld_world_destroy(part);
    }

    /* 0.16 (17.97 slice 11): 3-D water (native_water) */
    {
        ld_world *ww = NULL, *sw = NULL;
        ld_world_create(1.0 / 60.0, 0, -9.8f, 0, &ww);
        ld_world_create(1.0 / 60.0, 0, -9.8f, 0, &sw);
        ld_body_add_box(ww, 0.75f, -0.25f, 0.75f, 2, 0.25f, 2, 0, 1);
        ld_body box = ld_body_add_box(ww, 0.5f, 1, 0.75f, 0.1875f, 0.125f, 0.25f, 12, 0);
        ld_body ball = ld_body_add_sphere(ww, 1.125f, 0.75f, 0.75f, 0.1875f, 60, 0);
        ld_water_tank_spec pool = {.cell = 0.125f, .density = 1000, .nx = 12, .ny = 12, .nz = 12};
        ld_water_tank_spec oil = {.lo_x = 8, .cell = 0.25f, .density = 800, .nx = 4, .ny = 4, .nz = 4};
        int32_t full[6] = {0, 0, 0, 12, 5, 12}, two[12] = {0, 0, 0, 2, 4, 4, 2, 0, 0, 4, 1, 4};
        int64_t t0 = ld_water_tank_add(ww, &pool, full, 1), t1 = ld_water_tank_add(ww, &oil, two, 2);
        ld_world_step_ticks(ww, 30);
        ld_water_tank_remove(ww, t1);
        ld_world_step_ticks(ww, 60);
        uint64_t wh = 0, was = 0, now = 0;
        ld_world_hash(ww, &wh);
        int64_t np3 = ld_water_tank_get_points(ww, t0, NULL, 0), in = 0;
        float* xyz = malloc(3 * sizeof(float) * (size_t)np3);
        int64_t got = ld_water_tank_get_points(ww, t0, xyz, np3);
        for (int64_t i = 0; i < got; i++) {
            const float* x = xyz + 3 * i;
            in += x[0] >= 0 && x[0] <= 1.5f && x[1] >= 0 && x[2] >= 0 && x[2] <= 1.5f;
        }
        float bp[13], sp[13];
        ld_body_get_state(ww, box, bp);
        ld_body_get_state(ww, ball, sp);
        printf("abi16 %016llx numbers %lld %lld count %lld points %lld %lld floats %d sinks %d\n", (unsigned long long)wh, (long long)t0,
               (long long)t1, (long long)ld_world_water_tank_count(ww), (long long)np3, (long long)in, bp[1] > 0.5f, sp[1] < 0.3f);
        int64_t rn = ld_world_scene_size(ww);
        char* rows = malloc((size_t)rn);
        ld_world_export_scene(ww, rows, rn);
        ld_world_instantiate(sw, rows, rn, -1, NULL, 0);
        printf("abi16_scene %lld %lld\n", (long long)ld_world_water_tank_count(sw), (long long)ld_water_tank_get_points(sw, 0, NULL, 0));
        ld_world_hash(ww, &was);
        ld_water_tank_spec flat = pool, odd = pool;
        flat.cell = 0;
        odd.lo_y = NAN;
        int32_t over[12] = {0, 0, 0, 2, 2, 2, 1, 1, 1, 3, 3, 3}, past[6] = {0, 0, 0, 13, 1, 1};
        int64_t e0 = ld_water_tank_add(ww, NULL, full, 1), e1 = ld_water_tank_add(ww, &pool, NULL, 1);
        int64_t e2 = ld_water_tank_add(ww, &flat, full, 1), e3 = ld_water_tank_add(ww, &odd, full, 1);
        int64_t e4 = ld_water_tank_add(ww, &pool, over, 2), e5 = ld_water_tank_add(ww, &pool, past, 1);
        int64_t e6 = ld_water_tank_get_points(ww, t0, xyz, np3 - 1), e7 = ld_water_tank_get_points(ww, t1, NULL, 0);
        int32_t e8 = ld_water_tank_remove(ww, t1);
        ld_world_hash(ww, &now);
        printf("abi16_err arg %lld %lld %lld %lld %lld %lld buffer %lld stale %lld %d same %d\n", (long long)e0, (long long)e1, (long long)e2,
               (long long)e3, (long long)e4, (long long)e5, (long long)e6, (long long)e7, e8, was == now);
        free(rows);
        free(xyz);
        ld_world_destroy(ww);
        ld_world_destroy(sw);
    }

    /* -- navigation: 10 x 10 m floor, wall across x = 0 from z = -5 to z = 3 */
    float verts[] = {-5, 0, -5, 5, 0, -5, 5, 0, 5, -5, 0, 5,
                     -0.2f, 0, -5, 0.2f, 0, -5, 0.2f, 0, 3, -0.2f, 0, 3,
                     -0.2f, 2, -5, 0.2f, 2, -5, 0.2f, 2, 3, -0.2f, 2, 3};
    int32_t tris[] = {0, 2, 1, 0, 3, 2,
                      8, 10, 9, 8, 11, 10,
                      4, 5, 9, 4, 9, 8, 6, 7, 11, 6, 11, 10,
                      5, 6, 10, 5, 10, 9, 7, 4, 8, 7, 8, 11};
    ld_nav* nav = NULL;
    int32_t baked = ld_nav_bake(verts, 12, tris, 36, NULL, &nav);
    printf("nav_bake %d polys_positive %d\n", baked, ld_nav_poly_count(nav) > 0);
    float pts[3 * 64];
    int64_t np = ld_nav_find_path(nav, -3, 0, -3, 3, 0, -3, pts, 64);
    double plen = 0;
    for (int64_t i = 1; i < np; i++) {
        double dx = pts[3 * i] - pts[3 * i - 3], dz = pts[3 * i + 2] - pts[3 * i - 1];
        plen += sqrt(dx * dx + dz * dz);
    }
    printf("nav_points %lld len %.3f\n", (long long)np, plen);
    for (int64_t i = 0; i < np; i++) printf("nav_pt %.3f %.3f %.3f\n", pts[3 * i], pts[3 * i + 1], pts[3 * i + 2]);
    printf("nav_small %lld\n", (long long)ld_nav_find_path(nav, -3, 0, -3, 3, 0, -3, pts, 1));
    int32_t bad_tris[] = {0, 1, 99};
    ld_nav* bad = NULL;
    printf("nav_bad_index %d\n", ld_nav_bake(verts, 12, bad_tris, 3, NULL, &bad));
    printf("nav_destroy %d\n", ld_nav_destroy(nav));
    return 0;
}
