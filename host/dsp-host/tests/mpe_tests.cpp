// mpe_tests.cpp -- API v9: the MIDI/MPE translator (dsp/mpe/amyx_mpe.c) and modal_res's per-voice
// expression (1.3).
//   translator: the default zone (lower, 15 members) before any MCM, master vs member channels,
//     MCM (RPN 6) for the lower and upper zone, RPN 0 on a member, poly aftertouch, a member
//     channel's state as a new note's initial expression, release velocity, CC 120/123, mpe off
//   modal_res: neutral expression == none (bit-exact), split == serial with expressions (also
//     with the parts on two threads: run this under TSan for the race check), tuning, pressure,
//     brightness, stealing (oldest released, then oldest held), unknown ids ignored
// SPDX-License-Identifier: MIT
#include "amyx_dsp.h"
#include "amyx_mpe.h"
#include "slot_host.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

using namespace amyx_dsp;

static int g_fail = 0;
static void check(bool ok, const std::string &what)
{
    printf("  %s  %s\n", ok ? "ok  " : "FAIL", what.c_str());
    if (!ok)
        g_fail = 1;
}

// ---------------------------------------------------------------- translator
struct Rec {
    struct E {
        char kind;   // n note on, f note off, x expr, b bend, a all off, m midi
        int32_t id;
        int key, ch, k;
        float v;
    };
    std::vector<E> ev;
    amyx_mpe_out_t out()
    {
        amyx_mpe_out_t o{};
        o.ctx = this;
        o.note_on = [](void *c, const amyx_dsp_note_t *n) {
            static_cast<Rec *>(c)->ev.push_back({'n', n->note_id, n->key, n->channel, 0, n->velocity});
        };
        o.note_off = [](void *c, const amyx_dsp_note_t *n) {
            static_cast<Rec *>(c)->ev.push_back({'f', n->note_id, n->key, n->channel, 0, n->velocity});
        };
        o.expr = [](void *c, int32_t id, uint32_t k, float v) {
            static_cast<Rec *>(c)->ev.push_back({'x', id, 0, 0, (int)k, v});
        };
        o.bend = [](void *c, float b) { static_cast<Rec *>(c)->ev.push_back({'b', 0, 0, 0, 0, b}); };
        o.all_off = [](void *c) { static_cast<Rec *>(c)->ev.push_back({'a', 0, 0, 0, 0, 0}); };
        o.midi = [](void *c, const uint8_t *m, uint32_t) {
            static_cast<Rec *>(c)->ev.push_back({'m', 0, m[0], m[1], 0, 0});
        };
        return o;
    }
};

static void send(amyx_mpe_t *m, Rec &r, std::initializer_list<int> b)
{
    uint8_t msg[3];
    uint32_t n = 0;
    for (int x : b)
        msg[n++] = (uint8_t)x;
    amyx_mpe_out_t o = r.out();
    amyx_mpe_midi(m, msg, n, &o);
}

static void bend(amyx_mpe_t *m, Rec &r, int ch, int v14) { send(m, r, {0xE0 | ch, v14 & 127, v14 >> 7}); }
static void rpn(amyx_mpe_t *m, Rec &r, int ch, int msb, int lsb, int data)
{
    send(m, r, {0xB0 | ch, 101, msb});
    send(m, r, {0xB0 | ch, 100, lsb});
    send(m, r, {0xB0 | ch, 6, data});
}

static bool near(float a, float b) { return std::fabs(a - b) < 1e-4f; }

static void test_translator()
{
    printf("translator\n");
    amyx_mpe_t m;
    Rec r;
    amyx_mpe_init(&m, 1);
    // default zone: lower, 15 members (channels 2..16)
    check(m.lower == 15 && m.upper == 0 && !amyx_mpe_is_member(&m, 0) && amyx_mpe_is_member(&m, 1) &&
              amyx_mpe_is_member(&m, 15),
          "default before any MCM: lower zone, master ch 1, members 2..16");
    send(&m, r, {0x91, 60, 100});   // member ch 2
    check(r.ev.size() == 1 && r.ev[0].kind == 'n' && r.ev[0].id == 0 && r.ev[0].key == 60 && r.ev[0].ch == 1 &&
              near(r.ev[0].v, 100 / 127.0f),
          "member note -> note_on_ex (id 0, key, channel, velocity)");
    r.ev.clear();
    bend(&m, r, 1, 16383);
    check(r.ev.size() == 1 && r.ev[0].kind == 'x' && r.ev[0].id == 0 && r.ev[0].k == AMYX_DSP_NOTE_EXPR_TUNING &&
              near(r.ev[0].v, 48.0f * 8191.0f / 8192.0f),
          "member bend -> TUNING of its note (+-48 by default)");
    r.ev.clear();
    send(&m, r, {0xD1, 64});
    send(&m, r, {0xB1, 74, 127});
    check(r.ev.size() == 2 && r.ev[0].k == AMYX_DSP_NOTE_EXPR_PRESSURE && near(r.ev[0].v, 64 / 127.0f) &&
              r.ev[1].k == AMYX_DSP_NOTE_EXPR_BRIGHTNESS && near(r.ev[1].v, 1.0f) && r.ev[1].id == 0,
          "member pressure -> PRESSURE, CC 74 -> BRIGHTNESS (per note)");
    r.ev.clear();
    // master channel: an ordinary voice, global expression
    send(&m, r, {0x90, 64, 90});
    bend(&m, r, 0, 0);
    send(&m, r, {0xD0, 100});
    send(&m, r, {0xB0, 7, 33});
    check(r.ev.size() == 4 && r.ev[0].kind == 'n' && r.ev[0].id == 1 && r.ev[1].kind == 'b' && near(r.ev[1].v, -1.0f) &&
              r.ev[2].kind == 'x' && r.ev[2].id == -1 && r.ev[2].k == AMYX_DSP_NOTE_EXPR_PRESSURE &&
              r.ev[3].kind == 'm' && r.ev[3].key == 0xB0,
          "master: note plays, bend -> global bend, pressure -> PRESSURE of every voice (-1), CC -> midi");
    r.ev.clear();
    // poly aftertouch -> that key's note
    send(&m, r, {0xA0, 64, 50});
    check(r.ev.size() == 1 && r.ev[0].id == 1 && r.ev[0].k == AMYX_DSP_NOTE_EXPR_PRESSURE && near(r.ev[0].v, 50 / 127.0f),
          "poly aftertouch -> PRESSURE of that key's note");
    r.ev.clear();
    // release velocity
    send(&m, r, {0x81, 60, 100});
    send(&m, r, {0x90, 64, 0});
    check(r.ev.size() == 2 && r.ev[0].kind == 'f' && r.ev[0].id == 0 && near(r.ev[0].v, 100 / 127.0f) &&
              r.ev[1].kind == 'f' && r.ev[1].id == 1 && near(r.ev[1].v, 0.5f),
          "note off: the release velocity (0x80), 0.5 for note-on velocity 0");
    r.ev.clear();
    // a member channel's state is a new note's initial expression
    bend(&m, r, 2, 8192 + 4096);
    send(&m, r, {0xD2, 10});
    r.ev.clear();
    send(&m, r, {0x92, 50, 80});
    check(r.ev.size() == 3 && r.ev[0].kind == 'n' && r.ev[1].k == AMYX_DSP_NOTE_EXPR_TUNING && near(r.ev[1].v, 24.0f) &&
              r.ev[2].k == AMYX_DSP_NOTE_EXPR_PRESSURE,
          "a member's bend/pressure before the note: its initial TUNING/PRESSURE");
    r.ev.clear();
    // RPN 0 on a member: the zone's bend range
    rpn(&m, r, 3, 0, 0, 12);
    bend(&m, r, 2, 16383);
    check(!r.ev.empty() && r.ev.back().k == AMYX_DSP_NOTE_EXPR_TUNING && near(r.ev.back().v, 12.0f * 8191.0f / 8192.0f),
          "RPN 0 on a member channel: +-12 for the zone's members");
    r.ev.clear();
    // CC 123: all notes off
    send(&m, r, {0xB0, 123, 0});
    check(r.ev.size() == 1 && r.ev[0].kind == 'a', "CC 123 -> all notes off");
    r.ev.clear();
    // MCM: lower zone 7 members (channels 2..8); channel 10 is ordinary
    rpn(&m, r, 0, 0, 6, 7);
    check(m.lower == 7 && amyx_mpe_is_member(&m, 7) && !amyx_mpe_is_member(&m, 8), "MCM ch 1: lower zone, 7 members");
    r.ev.clear();
    send(&m, r, {0x99, 60, 100});
    bend(&m, r, 9, 0);
    check(r.ev.size() == 2 && r.ev[1].kind == 'b', "outside the zone: bend -> global bend");
    r.ev.clear();
    bend(&m, r, 1, 0);
    check(r.ev.empty(), "member ch 2 (no notes): bend has nothing to address");
    // MCM upper zone 10 members: the lower zone shrinks to 4
    rpn(&m, r, 15, 0, 6, 10);
    check(m.upper == 10 && m.lower == 4 && amyx_mpe_is_member(&m, 5) && amyx_mpe_is_member(&m, 14) &&
              !amyx_mpe_is_member(&m, 15) && amyx_mpe_is_member(&m, 4) && !amyx_mpe_is_member(&m, 0),
          "MCM ch 16: upper zone 10 members (ch 6..15), lower zone shrinks to 4 (ch 2..5)");
    rpn(&m, r, 15, 0, 6, 0);
    check(m.upper == 0 && !amyx_mpe_is_member(&m, 10), "MCM 0 members: no upper zone");
    // per-note CCs (note_cc: plugins with AMYX_DSP_FLAG_NOTE_CC)
    {
        amyx_mpe_t q;
        Rec rr;
        amyx_mpe_init(&q, 1);
        q.note_cc = 1;
        send(&q, rr, {0x91, 60, 100});                    // member ch 2, id 0
        rr.ev.clear();
        send(&q, rr, {0xB1, 85, 127});                    // member CC 85 -> that note
        send(&q, rr, {0xB0, 85, 64});                     // master CC 85 -> every voice
        send(&q, rr, {0xB1, 64, 127});                    // sustain: kept (plain)
        send(&q, rr, {0xB1, 1, 10});                      // mod wheel on a member: per note
        check(rr.ev.size() == 4 && rr.ev[0].kind == 'x' && rr.ev[0].id == 0 &&
                  rr.ev[0].k == (int)(AMYX_DSP_NOTE_EXPR_CC_BASE + 85) && near(rr.ev[0].v, 1.0f) &&
                  rr.ev[1].kind == 'x' && rr.ev[1].id == -1 && rr.ev[1].k == (int)(AMYX_DSP_NOTE_EXPR_CC_BASE + 85) &&
                  rr.ev[2].kind == 'm' && rr.ev[3].kind == 'x' && rr.ev[3].k == (int)(AMYX_DSP_NOTE_EXPR_CC_BASE + 1),
              "note_cc: member CC -> its note's CC kind, master CC -> note_id -1, sustain stays a plain CC");
        // a member CC before the note-on: the note's initial value (MPE), only on that channel
        send(&q, rr, {0xB2, 86, 100});    // ch 3, no note yet
        send(&q, rr, {0xB4, 87, 50});     // ch 5
        rr.ev.clear();
        send(&q, rr, {0x92, 62, 90});     // note on ch 3
        bool got = false, other = false;
        for (auto &e : rr.ev) {
            if (e.kind == 'x' && e.k == (int)(AMYX_DSP_NOTE_EXPR_CC_BASE + 86) && near(e.v, 100 / 127.0f))
                got = true;
            if (e.kind == 'x' && e.k == (int)(AMYX_DSP_NOTE_EXPR_CC_BASE + 87))
                other = true;
        }
        check(got && !other, "note_cc: a member CC before the note-on is the note's initial value; another channel's isn't");
        send(&q, rr, {0xB2, 121, 0});     // reset all controllers
        rr.ev.clear();
        send(&q, rr, {0x92, 64, 90});
        got = false;
        for (auto &e : rr.ev)
            got |= e.kind == 'x' && e.k == (int)(AMYX_DSP_NOTE_EXPR_CC_BASE + 86);
        check(!got, "CC 121 forgets the channel's per-note CCs");
        send(&q, rr, {0xB4, 87, 50});
        rpn(&q, rr, 0, 0, 6, 15);         // MCM: forgets them too
        rr.ev.clear();
        send(&q, rr, {0x94, 64, 90});
        got = false;
        for (auto &e : rr.ev)
            got |= e.kind == 'x' && e.k == (int)(AMYX_DSP_NOTE_EXPR_CC_BASE + 87);
        check(!got, "an MCM forgets them");
        rr.ev.clear();
        q.note_cc = 0;
        send(&q, rr, {0xB1, 85, 127});
        check(rr.ev.size() == 1 && rr.ev[0].kind == 'm', "no note_cc: CCs stay plain (midi), as before");
        // the host's member bend range, and an RPN 0 over it
        amyx_mpe_set_bend_range(&q, 24.0f);
        rr.ev.clear();
        bend(&q, rr, 1, 16383);
        check(!rr.ev.empty() && near(rr.ev.back().v, 24.0f * 8191.0f / 8192.0f), "the host's member bend range (24)");
        rpn(&q, rr, 1, 0, 0, 2);
        rr.ev.clear();
        bend(&q, rr, 1, 16383);
        check(!rr.ev.empty() && near(rr.ev.back().v, 2.0f * 8191.0f / 8192.0f), "an RPN 0 overrides it (2)");
        amyx_mpe_set_bend_range(&q, 12.0f);
        rr.ev.clear();
        bend(&q, rr, 1, 16383);
        check(!rr.ev.empty() && near(rr.ev.back().v, 12.0f * 8191.0f / 8192.0f), "until the host's range changes (12)");
    }
    // mpe off: plain MIDI with ids
    amyx_mpe_init(&m, 0);
    r.ev.clear();
    send(&m, r, {0x91, 60, 100});
    bend(&m, r, 1, 0);
    rpn(&m, r, 0, 0, 6, 15);
    check(r.ev.size() >= 2 && r.ev[0].kind == 'n' && r.ev[1].kind == 'b' && m.lower == 0,
          "mpe off: any channel's bend is global, the MCM is ignored");
}

// ---------------------------------------------------------------- modal_res
static const amyx_dsp_plugin_t *find(const char *name)
{
    for (auto *p : registry())
        if (!strcmp(p->name, name))
            return p;
    return nullptr;
}

static const float kSr = 48000.0f;
static const uint32_t kN = 32;

struct Inst {
    const amyx_dsp_plugin_t *P;
    std::vector<uint8_t> raw;
    void *mem;
    float in[AMYX_DSP_NUM_IN][kN] = {}, out[AMYX_DSP_NUM_OUT][kN] = {};
    float cvin[2] = {0.0f, 0.0f};   // io->cv_in (volts)
    uint64_t frame = 0;
    std::vector<std::vector<std::vector<float>>> scr;
    explicit Inst(const amyx_dsp_plugin_t *p) : P(p)
    {
        amyx_dsp_mem_req_t r = P->mem_req(kSr, kN);
        raw.assign(r.mem + 64, 0);
        mem = (void *)(((uintptr_t)raw.data() + 63) & ~(uintptr_t)63);
        P->init(mem, nullptr, kSr, kN);
        for (uint32_t k = 0; k < P->num_params; k++)
            if (!(P->params[k].flags & AMYX_DSP_PARAM_OUTPUT))
                P->set_param(mem, k, P->params[k].def);
        scr.assign(P->max_parts, std::vector<std::vector<float>>(P->part_channels,
                                                                 std::vector<float>(kN + P->part_extra_frames)));
    }
    void set(const char *n, float v)
    {
        for (uint32_t k = 0; k < P->num_params; k++)
            if (!strcmp(P->params[k].name, n))
                P->set_param(mem, k, v);
    }
    // mode 0 serial, 1 split (parts in order), 2 split, the parts on two threads
    void block(int mode, std::vector<float> *trace)
    {
        amyx_dsp_io_t io{};
        for (int k = 0; k < AMYX_DSP_NUM_IN; k++)
            io.in[k] = in[k];
        for (int k = 0; k < AMYX_DSP_NUM_OUT; k++) {
            memset(out[k], 0, sizeof out[k]);
            io.out[k] = out[k];
        }
        io.n = kN;
        io.frame = frame;
        io.cv_out[0] = io.cv_out[1] = NAN;
        io.cv_in[0] = cvin[0];
        io.cv_in[1] = cvin[1];
        for (int g = 0; g < 1000 && P->background(mem); g++) {
        }
        if (mode == 0) {
            P->process(mem, &io);
        } else {
            uint32_t np = P->num_parts(mem, &io);
            std::vector<std::vector<float *>> ptrs(np);
            std::vector<float *const *> pp(np);
            uint8_t done[AMYX_DSP_MAX_PARTS];
            for (uint32_t p = 0; p < np; p++) {
                for (auto &c : scr[p])
                    ptrs[p].push_back(c.data());
                pp[p] = ptrs[p].data();
                done[p] = 1;
            }
            if (mode == 1) {
                for (uint32_t p = 0; p < np; p++)
                    P->process_part(mem, &io, p, pp[p]);
            } else {
                std::thread t([&] {
                    for (uint32_t p = 1; p < np; p += 2)
                        P->process_part(mem, &io, p, pp[p]);
                });
                for (uint32_t p = 0; p < np; p += 2)
                    P->process_part(mem, &io, p, pp[p]);
                t.join();
            }
            P->process_mix(mem, &io, pp.data(), done, np);
        }
        frame += kN;
        if (trace) {
            trace->insert(trace->end(), out[0], out[0] + kN);
            trace->insert(trace->end(), out[1], out[1] + kN);
        }
    }
    void run(int blocks, int mode = 0, std::vector<float> *trace = nullptr)
    {
        for (int b = 0; b < blocks; b++)
            block(mode, trace);
    }
};

static amyx_dsp_note_t note(int32_t id, int key, float vel = 0.8f) { return {id, (uint8_t)key, 1, vel}; }

// a poly, internal-exciter setup (polyphony 4, note_mode poly)
static void poly_setup(Inst &x, int model = 0, int level = 2)
{
    x.set("exciter", 2);
    x.set("model", (float)model);
    x.set("polyphony", (float)level);   // 2: 4 voices (3: 8, 4: 16 in the 16-voice builds)
    x.set("note_mode", 1);
    x.set("damping", 0.8f);
    x.run(200);   // the swap to the configuration
}

// an MPE-ish performance: 3 notes with per-note tuning/pressure/brightness/volume, releases
static void perform(Inst &x, int mode, std::vector<float> *tr, bool neutral_expr, int extra_notes = 0,
                    bool routed = false)
{
    if (routed) {   // 1.5: every route somewhere, with CC expressions
        x.set("mpe_pressure_dest", 4);
        x.set("mpe_pressure_amount", -0.7f);
        x.set("mpe_timbre_dest", 2);
        x.set("mpe_cc1_dest", 5);
        x.set("mpe_cc1_amount", 0.8f);
        x.set("mpe_cc2_dest", 1);
        x.set("mpe_cc2_amount", -0.5f);
        x.set("mpe_cc3_dest", 3);
    }
    auto on = [&](int32_t id, int key) {
        amyx_dsp_note_t n = note(id, key);
        x.P->note_on_ex(x.mem, &n);
    };
    auto off = [&](int32_t id, int key, float v) {
        amyx_dsp_note_t n = note(id, key, v);
        x.P->note_off_ex(x.mem, &n);
    };
    auto ex = [&](int32_t id, uint32_t k, float v) { x.P->note_expr(x.mem, id, k, v); };
    on(10, 48);
    x.run(20, mode, tr);
    on(11, 55);
    on(12, 60);
    for (int k = 0; k < extra_notes; k++) {   // (many voices: more notes, each with its own tuning)
        on(20 + k, 40 + 3 * k);
        x.P->note_expr(x.mem, 20 + k, AMYX_DSP_NOTE_EXPR_TUNING, 0.1f * (float)k);
        x.run(1, mode, tr);
    }
    for (int b = 0; b < 60; b++) {
        if (neutral_expr) {
            ex(10, AMYX_DSP_NOTE_EXPR_TUNING, 0.0f);
            ex(11, AMYX_DSP_NOTE_EXPR_BRIGHTNESS, 0.5f);
            ex(12, AMYX_DSP_NOTE_EXPR_PRESSURE, 0.0f);
            ex(-1, AMYX_DSP_NOTE_EXPR_VOLUME, 1.0f);
        } else {
            ex(10, AMYX_DSP_NOTE_EXPR_TUNING, 0.05f * (float)b);
            ex(11, AMYX_DSP_NOTE_EXPR_BRIGHTNESS, (float)b / 60.0f);
            ex(12, AMYX_DSP_NOTE_EXPR_PRESSURE, 1.0f - (float)b / 60.0f);
            ex(12, AMYX_DSP_NOTE_EXPR_VOLUME, 0.5f);
            ex(-1, AMYX_DSP_NOTE_EXPR_PRESSURE, 0.2f);
            if (routed) {
                ex(10, AMYX_DSP_NOTE_EXPR_CC_BASE + 85, (float)b / 60.0f);
                ex(11, AMYX_DSP_NOTE_EXPR_CC_BASE + 86, 1.0f - (float)b / 60.0f);
                ex(-1, AMYX_DSP_NOTE_EXPR_CC_BASE + 87, 0.5f);
            }
        }
        x.run(1, mode, tr);
    }
    off(10, 48, neutral_expr ? 0.5f : 1.0f);
    off(11, 55, 0.5f);
    x.run(40, mode, tr);
    on(13, 52);
    x.run(80, mode, tr);
}

static double energy(const std::vector<float> &t, size_t from = 0)
{
    double e = 0;
    for (size_t i = from; i < t.size(); i++)
        e += (double)t[i] * t[i];
    return e;
}

static void test_modal_res(const amyx_dsp_plugin_t *P)
{
    printf("modal_res (%s, API %u, version 0x%06x)\n", P->name, P->api_version, P->version);
    check(P->note_on_ex && P->note_off_ex && P->note_expr, "API v9 per-note events");
    // neutral expression == none
    {
        std::vector<float> a, b;
        Inst x(P), y(P);
        poly_setup(x);
        poly_setup(y);
        perform(x, 0, &a, true);
        // the same notes, no note_expr at all
        auto on = [&](int32_t id, int key) {
            amyx_dsp_note_t n = note(id, key);
            P->note_on_ex(y.mem, &n);
        };
        auto off = [&](int32_t id, int key) {
            amyx_dsp_note_t n = note(id, key, 0.5f);
            P->note_off_ex(y.mem, &n);
        };
        on(10, 48);
        y.run(20, 0, &b);
        on(11, 55);
        on(12, 60);
        y.run(60, 0, &b);
        off(10, 48);
        off(11, 55);
        y.run(40, 0, &b);
        on(13, 52);
        y.run(80, 0, &b);
        check(a == b && energy(a) > 0, "neutral expressions (and release velocity 0.5) == no expression, bit-exact");
    }
    // plain note_on == note_on_ex (a synthesized id), no expression
    {
        std::vector<float> a, b;
        Inst x(P), y(P);
        poly_setup(x);
        poly_setup(y);
        P->note_on(x.mem, 48, 0.8f);
        amyx_dsp_note_t n = note(99, 48);
        P->note_on_ex(y.mem, &n);
        x.run(100, 0, &a);
        y.run(100, 0, &b);
        check(a == b, "plain note_on == note_on_ex, bit-exact");
    }
    // split == serial, with expressions (and the parts on two threads: the TSan case)
    for (int routed : {0, 1})
        for (int model : {0, 2, 3}) {
            std::vector<float> a, b, c;
            Inst x(P), y(P), z(P);
            poly_setup(x, model);
            poly_setup(y, model);
            poly_setup(z, model);
            perform(x, 0, &a, false, 0, routed != 0);
            perform(y, 1, &b, false, 0, routed != 0);
            perform(z, 2, &c, false, 0, routed != 0);
            char d[140];
            snprintf(d, sizeof d, "model %d with expressions%s: serial == split == split on 2 threads, bit-exact", model,
                     routed ? " (routed, CCs)" : "");
            check(a == b && a == c && energy(a) > 0, d);
        }
    // 8 and 16 voices (the host/LV2 builds): serial == split (8/16 parts) == split on 2 threads
    float pmax = 0;
    for (uint32_t i = 0; i < P->num_params; i++)
        if (!strcmp(P->params[i].name, "polyphony"))
            pmax = P->params[i].max;
    for (int level = 3; level <= (int)pmax; level++)
        for (int model : {0, 2, 1}) {
            std::vector<float> a, b, c;
            Inst x(P), y(P), z(P);
            poly_setup(x, model, level);
            poly_setup(y, model, level);
            poly_setup(z, model, level);
            perform(x, 0, &a, false, 14, true);
            perform(y, 1, &b, false, 14, true);
            perform(z, 2, &c, false, 14, true);
            char d[140];
            snprintf(d, sizeof d, "%d voices, model %d, 17 notes, routed expressions + CCs: serial == split == 2 threads",
                     1 << level, model);
            check(a == b && a == c && energy(a) > 0, d);
        }
    // 1.5 MPE routing: every destination does something (pressure 1 on a held note routed there),
    // a route Off does nothing, a CC routed per note
    {
        auto render = [&](float dest, float amount, uint32_t kind, float value, std::vector<float> &tr) {
            Inst x(P);
            poly_setup(x);
            x.set("damping", 0.5f);
            x.set("mpe_pressure_dest", 0.0f);
            x.set("mpe_timbre_dest", 0.0f);
            x.set("mpe_cc1_dest", dest);
            x.set("mpe_cc1_amount", amount);
            x.set("mpe_pressure_dest", kind == AMYX_DSP_NOTE_EXPR_PRESSURE ? dest : 0.0f);
            x.set("mpe_pressure_amount", amount);
            amyx_dsp_note_t a = note(1, 48), b = note(2, 55);
            P->note_on_ex(x.mem, &a);
            P->note_on_ex(x.mem, &b);
            x.run(10);
            P->note_expr(x.mem, 1, kind, value);   // note 1 only
            x.run(200, 0, &tr);
        };
        std::vector<float> none;
        render(0.0f, 1.0f, AMYX_DSP_NOTE_EXPR_PRESSURE, 0.0f, none);
        const char *names[7] = {"Off", "Damping", "Brightness", "Position", "Structure", "Volume", "Bright+Pos"};
        for (int dest = 0; dest < 7; dest++) {
            std::vector<float> a, c;
            render((float)dest, dest == 5 ? -1.0f : 1.0f, AMYX_DSP_NOTE_EXPR_PRESSURE, 1.0f, a);
            render((float)dest, dest == 5 ? -1.0f : 1.0f, AMYX_DSP_NOTE_EXPR_CC_BASE + 85, 1.0f, c);   // mpe_cc1 (85)
            char d[120];
            snprintf(d, sizeof d, "route to %s: pressure %s, per-note CC 85 %s", names[dest],
                     (a != none) == (dest != 0) ? "ok" : "WRONG", (c != none) == (dest != 0) ? "ok" : "WRONG");
            check((a != none) == (dest != 0) && (c != none) == (dest != 0), d);
        }
        std::vector<float> o;
        render(2.0f, 1.0f, AMYX_DSP_NOTE_EXPR_CC_BASE + 90, 1.0f, o);   // a CC nobody listens to
        check(o == none, "a CC that no mpe_cc<n>_number names: ignored");
    }
    // 1.6 CV routing: every destination does something, Off nothing; the strum trigger with its
    // hysteresis; split == serial with CV; bus_in_now's CV bits
    {
        auto render = [&](float dest, float volts, std::vector<float> &tr, int mode = 0) {
            Inst x(P);
            poly_setup(x);
            x.set("damping", 0.5f);
            x.set("cv_in2_dest", dest);
            x.set("cv_in2_amount", dest == 5 ? -1.0f : 1.0f);
            amyx_dsp_note_t a = note(1, 48), b = note(2, 55);
            P->note_on_ex(x.mem, &a);
            P->note_on_ex(x.mem, &b);
            x.run(10, mode);
            x.cvin[1] = volts;
            x.run(200, mode, &tr);
        };
        std::vector<float> none;
        render(0.0f, 0.0f, none);
        const char *names[7] = {"Off", "Damping", "Brightness", "Position", "Structure", "Volume", "Bright+Pos"};
        bool all = true;
        std::string why;
        for (int dest = 0; dest < 7; dest++) {
            std::vector<float> a;
            render((float)dest, 2.5f, a);
            if ((a != none) != (dest != 0)) {
                all = false;
                why += std::string(" ") + names[dest];
            }
        }
        check(all, "CV in 2 (+2.5 V) to every destination changes the output, Off doesn't" + why);
        std::vector<float> s0, s1, s2;
        render(3.0f, 4.0f, s0, 0);
        render(3.0f, 4.0f, s1, 1);
        render(3.0f, 4.0f, s2, 2);
        check(s0 == s1 && s0 == s2, "CV to Position: serial == split == split on 2 threads");
        // strum: a rising edge across 1.5 V (0.3) strums; back to 1 V (above 0.75 V) and up again doesn't
        auto strum = [&](std::initializer_list<float> volts, std::vector<float> &tr) {
            Inst x(P);
            poly_setup(x);
            x.set("cv_strum", 1);
            amyx_dsp_note_t a = note(1, 48);
            P->note_on_ex(x.mem, &a);
            x.run(10);
            P->note_off_ex(x.mem, &a);
            for (float v : volts) {
                x.cvin[0] = v;
                x.run(40, 0, &tr);
            }
        };
        std::vector<float> t0, t1, t2, t3;
        strum({0.0f, 0.0f, 0.0f}, t0);
        strum({3.0f, 3.0f, 3.0f}, t1);   // one strum
        strum({3.0f, 1.0f, 3.0f}, t2);   // 1 V: not below 0.75 V, still one strum
        strum({3.0f, 0.5f, 3.0f}, t3);   // 0.5 V: re-armed, a second strum
        check(t1 != t0 && t2 == t1 && t3 != t1, "cv_strum: a rising edge strums, the hysteresis (1.5 V up, 0.75 V down) holds");
        Inst x(P);
        uint32_t m0 = P->bus_in_now(x.mem);
        x.set("cv_in1_dest", 2);
        uint32_t m1 = P->bus_in_now(x.mem);
        x.set("cv_in1_dest", 0);
        x.set("cv_strum", 2);
        uint32_t m2 = P->bus_in_now(x.mem);
        check(!(m0 & (AMYX_DSP_BUS_CV_IN(0) | AMYX_DSP_BUS_CV_IN(1))) && (m1 & AMYX_DSP_BUS_CV_IN(0)) &&
                  !(m1 & AMYX_DSP_BUS_CV_IN(1)) && (m2 & AMYX_DSP_BUS_CV_IN(1)) && !(m2 & AMYX_DSP_BUS_CV_IN(0)),
              "bus_in_now: the CV inputs only while used (a dest or the strum)");
    }
    // the expressions do something
    {
        std::vector<float> a, b;
        Inst x(P), y(P);
        poly_setup(x);
        poly_setup(y);
        perform(x, 0, &a, true);
        perform(y, 0, &b, false);
        check(a != b, "non-neutral expressions change the output");
    }
    // tuning: +12 before the strum -> the note an octave up (snapped, no glide)
    {
        std::vector<float> a, b;
        Inst x(P), y(P);
        poly_setup(x);
        poly_setup(y);
        amyx_dsp_note_t n = note(1, 48);
        P->note_on_ex(x.mem, &n);
        P->note_expr(x.mem, 1, AMYX_DSP_NOTE_EXPR_TUNING, 12.0f);
        amyx_dsp_note_t m = note(1, 60);
        P->note_on_ex(y.mem, &m);
        x.run(60, 0, &a);
        y.run(60, 0, &b);
        double diff = 0, e = energy(b);
        for (size_t i = 0; i < a.size(); i++)
            diff += ((double)a[i] - b[i]) * ((double)a[i] - b[i]);
        char d[120];
        snprintf(d, sizeof d, "TUNING +12 on key 48 == key 60 (residual %.2e of %.2e)", diff, e);
        check(diff < 1e-3 * e, d);
    }
    // pressure: longer sustain; brightness: more high end
    {
        std::vector<float> a, b;
        Inst x(P), y(P);
        poly_setup(x);
        poly_setup(y);
        x.set("damping", 0.4f);
        y.set("damping", 0.4f);
        amyx_dsp_note_t n = note(1, 48);
        P->note_on_ex(x.mem, &n);
        P->note_on_ex(y.mem, &n);
        P->note_expr(y.mem, 1, AMYX_DSP_NOTE_EXPR_PRESSURE, 1.0f);
        x.run(1500, 0, &a);
        y.run(1500, 0, &b);
        size_t late = a.size() / 2;
        char d[120];
        snprintf(d, sizeof d, "PRESSURE 1: more energy after 0.5 s (%.3g vs %.3g)", energy(b, late), energy(a, late));
        check(energy(b, late) > 2.0 * energy(a, late), d);
    }
    {
        auto hf = [](const std::vector<float> &t) {   // first difference energy / energy
            double e = 0, h = 0;
            for (size_t i = 1; i < t.size(); i++) {
                e += (double)t[i] * t[i];
                h += ((double)t[i] - t[i - 1]) * ((double)t[i] - t[i - 1]);
            }
            return h / (e + 1e-30);
        };
        std::vector<float> a, b;
        Inst x(P), y(P);
        poly_setup(x);
        poly_setup(y);
        amyx_dsp_note_t n = note(1, 48);
        P->note_expr(x.mem, -1, AMYX_DSP_NOTE_EXPR_BRIGHTNESS, 0.1f);
        P->note_expr(y.mem, -1, AMYX_DSP_NOTE_EXPR_BRIGHTNESS, 0.9f);
        P->note_on_ex(x.mem, &n);
        P->note_on_ex(y.mem, &n);
        x.run(200, 0, &a);
        y.run(200, 0, &b);
        char d[120];
        snprintf(d, sizeof d, "BRIGHTNESS (global -1, before the note): 0.9 brighter than 0.1 (%.3g vs %.3g)", hf(b), hf(a));
        check(hf(b) > 1.5 * hf(a), d);
    }
    // stealing (polyphony 2): with A held and B released, C takes B's voice (A keeps its voice: an
    // expression to A still sounds); with A, B held, C takes the oldest held (A: then it doesn't)
    for (int released : {1, 0}) {
        auto scenario = [&](bool tune_a, std::vector<float> *tr) {
            Inst x(P);
            x.set("exciter", 2);
            x.set("polyphony", 1);   // 2 voices
            x.set("note_mode", 1);
            x.set("damping", 0.9f);
            x.run(200);
            amyx_dsp_note_t a = note(1, 48), b = note(2, 55), c = note(3, 60);
            P->note_on_ex(x.mem, &a);
            x.run(10);
            P->note_on_ex(x.mem, &b);
            x.run(10);
            if (released)
                P->note_off_ex(x.mem, &b);
            x.run(10);
            P->note_on_ex(x.mem, &c);
            x.run(10);
            if (tune_a)
                P->note_expr(x.mem, 1, AMYX_DSP_NOTE_EXPR_TUNING, 7.0f);
            x.run(100, 0, tr);
        };
        std::vector<float> plain, tuned;
        scenario(false, &plain);
        scenario(true, &tuned);
        bool a_has_voice = plain != tuned;
        check(released ? a_has_voice : !a_has_voice,
              released ? "stealing: C takes the released B's voice; held A keeps its voice"
                       : "stealing: all held -> C takes the oldest held (A's voice: A's expression has no voice)");
    }
    // note_mode poly: the global bend (pitch_bend: the master channel, plain MIDI) moves every
    // sounding voice, not only the newest (1.3.1). C3 and G3 held, +12: no C3 left, C4 there
    {
        auto render = [&](float bend, std::vector<float> &l) {
            Inst x(P);
            poly_setup(x);
            x.set("damping", 0.95f);
            amyx_dsp_note_t c3 = note(1, 48), g3 = note(2, 55);
            P->note_on_ex(x.mem, &c3);
            x.run(10);
            P->note_on_ex(x.mem, &g3);
            x.run(10);
            P->pitch_bend(x.mem, bend);
            x.run(100);
            std::vector<float> tr;
            x.run(256, 0, &tr);
            for (size_t b = 0; b < tr.size(); b += 2 * kN)   // left channel only
                l.insert(l.end(), tr.begin() + (long)b, tr.begin() + (long)(b + kN));
        };
        std::vector<float> a, b;
        render(0.0f, a);
        render(12.0f, b);
        auto g = [&](const std::vector<float> &l, double hz) {
            double w = 2.0 * M_PI * hz / kSr, c = 2.0 * std::cos(w), s1 = 0, s2 = 0;
            for (float v : l) {
                double s0 = v + c * s1 - s2;
                s2 = s1;
                s1 = s0;
            }
            return s1 * s1 + s2 * s2 - c * s1 * s2;
        };
        double c3a = g(a, 130.81), c3b = g(b, 130.81), c4b = g(b, 261.63);
        char d[160];
        snprintf(d, sizeof d, "poly: a global bend of +12 moves both held voices (C3 energy %.3g -> %.3g, C4 %.3g)", c3a,
                 c3b, c4b);
        check(c3b < 0.01 * c3a && c4b > 0.1 * c3a, d);
    }
    // unknown ids and kinds are ignored
    {
        std::vector<float> a, b;
        Inst x(P), y(P);
        poly_setup(x);
        poly_setup(y);
        amyx_dsp_note_t n = note(1, 48);
        P->note_on_ex(x.mem, &n);
        P->note_on_ex(y.mem, &n);
        P->note_expr(y.mem, 777, AMYX_DSP_NOTE_EXPR_TUNING, 5.0f);
        P->note_expr(y.mem, 1, AMYX_DSP_NOTE_EXPR_VIBRATO, 1.0f);
        P->note_expr(y.mem, 1, 99, 1.0f);
        amyx_dsp_note_t o = note(778, 50);
        P->note_off_ex(y.mem, &o);
        x.run(100, 0, &a);
        y.run(100, 0, &b);
        check(a == b, "an unknown note id, VIBRATO and an unknown kind: ignored");
    }
}

// ---------------------------------------------------------------- through the slot host (MPE MIDI)
static void test_host(const amyx_dsp_plugin_t *P)
{
    printf("slot host: MPE MIDI -> modal_res\n");
    // member-channel bend on one note retunes only that note; plain MIDI on ch 1 is unchanged
    auto render = [&](int mpe, std::initializer_list<std::vector<uint8_t>> mid, std::vector<float> &tr) {
        SlotHost h(kSr, kN);
        h.mpe = mpe;
        int s = h.add(P);
        h.set_param_now(s, (uint32_t)h.find_param(s, "exciter"), 2);
        h.set_param_now(s, (uint32_t)h.find_param(s, "polyphony"), 2);
        h.set_param_now(s, (uint32_t)h.find_param(s, "note_mode"), 1);
        std::vector<float> o[AMYX_DSP_NUM_OUT];
        for (auto &v : o)
            v.assign(kN, 0);
        float *op[AMYX_DSP_NUM_OUT] = {o[0].data(), o[1].data(), o[2].data(), o[3].data()};
        const float *ip[AMYX_DSP_NUM_IN] = {};
        for (int b = 0; b < 200; b++)
            h.process_block(ip, op, kN);
        for (auto &m : mid) {
            h.post_midi(m.data(), m.size());
            h.process_block(ip, op, kN);
            tr.insert(tr.end(), o[0].begin(), o[0].end());
        }
        for (int b = 0; b < 100; b++) {
            h.process_block(ip, op, kN);
            tr.insert(tr.end(), o[0].begin(), o[0].end());
        }
    };
    std::vector<float> a, b, c, d;
    render(1, {{0x91, 48, 100}, {0x92, 55, 100}, {0xE1, 0, 0x50}}, a);   // member bend on ch 2's note
    render(1, {{0x91, 48, 100}, {0x92, 55, 100}, {0xE3, 0, 0x50}}, b);   // ch 4: no note there
    render(1, {{0x91, 48, 100}, {0x92, 55, 100}, {0xB0, 0, 0}}, c);      // (a harmless CC instead)
    check(a != c && b == c, "member bend: only the channel's own note is retuned");
    std::vector<float> e, f;
    render(1, {{0x90, 48, 100}, {0x90, 55, 100}}, e);
    render(0, {{0x90, 48, 100}, {0x90, 55, 100}}, f);
    check(e == f && energy(e) > 0, "plain keyboard on ch 1: MPE on == MPE off");
    // per-note CCs through the MIDI path: mpe_cc1 (CC 85) -> Brightness
    auto render_cc = [&](std::vector<uint8_t> cc, std::vector<float> &tr) {
        SlotHost h(kSr, kN);
        int s = h.add(P);
        for (auto kv : {std::make_pair("exciter", 2.0f), {"polyphony", 2.0f}, {"note_mode", 1.0f}, {"mpe_cc1_dest", 2.0f}})
            h.set_param_now(s, (uint32_t)h.find_param(s, kv.first), kv.second);
        std::vector<float> o[AMYX_DSP_NUM_OUT];
        for (auto &v : o)
            v.assign(kN, 0);
        float *op[AMYX_DSP_NUM_OUT] = {o[0].data(), o[1].data(), o[2].data(), o[3].data()};
        const float *ip[AMYX_DSP_NUM_IN] = {};
        for (int b = 0; b < 200; b++)
            h.process_block(ip, op, kN);
        for (auto m : std::vector<std::vector<uint8_t>>{{0x91, 48, 100}, {0x92, 55, 100}, cc}) {
            h.post_midi(m.data(), m.size());
            h.process_block(ip, op, kN);
        }
        for (int b = 0; b < 150; b++) {
            h.process_block(ip, op, kN);
            tr.insert(tr.end(), o[0].begin(), o[0].end());   // (voices alternate L/R: both)
            tr.insert(tr.end(), o[1].begin(), o[1].end());
        }
    };
    std::vector<float> c0, c2, c4, cm, c3;
    render_cc({0xB0, 7, 0}, c0);     // (no listener)
    render_cc({0xB1, 85, 127}, c2);  // member ch 2: its note
    render_cc({0xB2, 85, 127}, c3);  // member ch 3: the other note
    render_cc({0xB3, 85, 127}, c4);  // member ch 4: no note there
    render_cc({0xB0, 85, 127}, cm);  // master: every voice
    check(c2 != c0 && c3 != c0 && c2 != c3 && c4 == c0 && cm != c0 && cm != c2 && cm != c3,
          "CC 85 per note (ch 2, ch 3 differ; ch 4 without a note: nothing) and on the master: every voice");
    // a CC 85 before the note-on (zynthian's MPE expander: initial values first) applies to that note
    auto render_pre = [&](std::vector<uint8_t> cc, std::vector<float> &tr) {
        SlotHost h(kSr, kN);
        int s = h.add(P);
        for (auto kv : {std::make_pair("exciter", 2.0f), {"polyphony", 2.0f}, {"note_mode", 1.0f}, {"mpe_cc1_dest", 2.0f}})
            h.set_param_now(s, (uint32_t)h.find_param(s, kv.first), kv.second);
        std::vector<float> o[AMYX_DSP_NUM_OUT];
        for (auto &v : o)
            v.assign(kN, 0);
        float *op[AMYX_DSP_NUM_OUT] = {o[0].data(), o[1].data(), o[2].data(), o[3].data()};
        const float *ip[AMYX_DSP_NUM_IN] = {};
        for (int b = 0; b < 200; b++)
            h.process_block(ip, op, kN);
        h.post_midi(cc.data(), cc.size());   // the same block as the note-on
        uint8_t on[3] = {0x91, 48, 100};
        h.post_midi(on, 3);
        for (int b = 0; b < 150; b++) {
            h.process_block(ip, op, kN);
            tr.insert(tr.end(), o[0].begin(), o[0].end());
            tr.insert(tr.end(), o[1].begin(), o[1].end());
        }
    };
    std::vector<float> p0, p1, p2;
    render_pre({0xB0, 7, 0}, p0);
    render_pre({0xB1, 85, 127}, p1);   // ch 2 (the note's channel)
    render_pre({0xB2, 85, 127}, p2);   // ch 3
    check(p1 != p0 && p2 == p0, "a CC 85 just before the note-on on its channel applies to the note; on another channel not");
}

// 16 voices: 16 notes on channels 1..16 (the master and the 15 members of the default zone), each
// note keeps a voice: a member bend on note k's channel changes the output (the note still has
// its voice), the master's (global) bend too
static void test_16_voices(const amyx_dsp_plugin_t *P)
{
    float pmax = 0;
    for (uint32_t i = 0; i < P->num_params; i++)
        if (!strcmp(P->params[i].name, "polyphony"))
            pmax = P->params[i].max;
    if (pmax < 4) {
        printf("16 voices: not in this build (polyphony max %g)\n", pmax);
        return;
    }
    printf("16 voices: MPE, 16 notes\n");
    auto render = [&](int bend_ch, std::vector<float> &tr) {
        SlotHost h(kSr, kN);
        int s = h.add(P);
        for (auto kv : {std::make_pair("exciter", 2.0f), {"polyphony", 4.0f}, {"note_mode", 1.0f}, {"damping", 0.9f}})
            h.set_param_now(s, (uint32_t)h.find_param(s, kv.first), kv.second);
        std::vector<float> o[AMYX_DSP_NUM_OUT];
        for (auto &v : o)
            v.assign(kN, 0);
        float *op[AMYX_DSP_NUM_OUT] = {o[0].data(), o[1].data(), o[2].data(), o[3].data()};
        const float *ip[AMYX_DSP_NUM_IN] = {};
        for (int b = 0; b < 300; b++)
            h.process_block(ip, op, kN);
        for (int ch = 0; ch < 16; ch++) {
            uint8_t m[3] = {(uint8_t)(0x90 | ch), (uint8_t)(36 + 2 * ch), 100};
            h.post_midi(m, 3);
            h.process_block(ip, op, kN);
        }
        if (bend_ch >= 0) {
            uint8_t m[3] = {(uint8_t)(0xE0 | bend_ch), 0, 0x50};
            h.post_midi(m, 3);
        }
        for (int b = 0; b < 100; b++) {
            h.process_block(ip, op, kN);
            tr.insert(tr.end(), o[0].begin(), o[0].end());
            tr.insert(tr.end(), o[1].begin(), o[1].end());
        }
    };
    std::vector<float> ref;
    render(-1, ref);
    int moved = 0;
    for (int ch = 0; ch < 16; ch++) {
        std::vector<float> t;
        render(ch, t);
        moved += t != ref;
    }
    char d[120];
    snprintf(d, sizeof d, "16 notes, a bend on each note's channel (ch 1 = global): %d/16 change the output", moved);
    check(moved == 16 && energy(ref) > 0, d);
}

int main()
{
    test_translator();
    const amyx_dsp_plugin_t *P = find("modal_res_0");
    if (P) {
        test_modal_res(P);
        test_host(P);
        test_16_voices(P);
    } else {
        printf("modal_res_0 not in the registry (MI sources not fetched): skipped\n");
    }
    printf("%s\n", g_fail ? "FAILED" : "passed");
    return g_fail;
}
