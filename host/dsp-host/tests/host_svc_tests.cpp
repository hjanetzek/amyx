// host_svc_tests.cpp -- API v10 host services (dsp/host_posix/amyx_host_svc.c, SlotHost):
// files under the data root, shared blocks (one copy for two instances, refcounts, concurrent
// fills), status, the audio-side check, runtime labels while loading (TSan: btsan builds), and
// the oot_rom test plugin (tests/extra_plugin) end to end.
#include "slot_host.hpp"

#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <sys/stat.h>
#include <thread>
#include <unistd.h>
#include <vector>

using namespace amyx_dsp;

static int g_fail = 0;
#define CHECK(c, ...)                                                                                                  \
    do {                                                                                                               \
        if (c) {                                                                                                       \
            printf("  ok    ");                                                                                        \
        } else {                                                                                                       \
            printf("  FAIL  ");                                                                                        \
            g_fail++;                                                                                                  \
        }                                                                                                              \
        printf(__VA_ARGS__);                                                                                           \
        printf("\n");                                                                                                  \
    } while (0)

static std::string g_tmp;

static void write_file(const std::string &rel, const std::vector<unsigned char> &data)
{
    std::string p = g_tmp + "/" + rel;
    for (size_t k = g_tmp.size() + 1; (k = p.find('/', k)) != std::string::npos; k++)
        mkdir(p.substr(0, k).c_str(), 0755);
    FILE *f = fopen(p.c_str(), "wb");
    if (!f) {
        perror(p.c_str());
        exit(2);
    }
    fwrite(data.data(), 1, data.size(), f);
    fclose(f);
}

// OOTROM/oot_rom.bin: "OOTR", count, names, 256 int16 (one sine cycle)
static std::vector<unsigned char> make_rom(uint32_t count)
{
    std::vector<unsigned char> d = {'O', 'O', 'T', 'R', (unsigned char)count, 0, 0, 0};
    for (uint32_t k = 0; k < count; k++) {
        char n[16] = {};
        snprintf(n, sizeof n, "Wave %02u", (unsigned)k);
        d.insert(d.end(), n, n + 16);
    }
    for (int i = 0; i < 256; i++) {
        int16_t v = (int16_t)lrint(20000.0 * sin(2.0 * M_PI * i / 256.0));
        d.push_back((unsigned char)(v & 0xff));
        d.push_back((unsigned char)((uint16_t)v >> 8));
    }
    return d;
}

static void test_files()
{
    printf("files (data root %s)\n", g_tmp.c_str());
    std::vector<unsigned char> d(1000);
    for (size_t i = 0; i < d.size(); i++)
        d[i] = (unsigned char)(i * 7);
    write_file("T1/a.bin", d);
    write_file("T1/sub/b.bin", {1, 2, 3});
    amyx_hsvc_t h;
    amyx_hsvc_init(&h, g_tmp.c_str(), "files");
    const amyx_dsp_host_t *t = &h.table;
    CHECK(t->size == sizeof(amyx_dsp_host_t) && t->ctx == &h, "table: size and ctx");
    CHECK(t->file_size(t->ctx, "T1/a.bin") == 1000, "file_size");
    CHECK(t->file_size(t->ctx, "T1/none.bin") == -1 && t->file_size(t->ctx, "T1") == -1, "file_size: missing, directory -> -1");
    CHECK(t->file_size(t->ctx, "../x") == -1 && t->file_size(t->ctx, "T1/../T1/a.bin") == -1 &&
              t->file_size(t->ctx, "/etc/passwd") == -1,
          "paths: no '..', no absolute paths");
    unsigned char buf[2000];
    CHECK(t->read_file(t->ctx, "T1/a.bin", buf, 0, 1000) == 1000 && !memcmp(buf, d.data(), 1000), "read_file: whole");
    CHECK(t->read_file(t->ctx, "T1/a.bin", buf, 990, 100) == 10 && !memcmp(buf, d.data() + 990, 10),
          "read_file: short only at the end of the file");
    CHECK(t->read_file(t->ctx, "T1/a.bin", buf, 1000, 10) == 0 && t->read_file(t->ctx, "T1/a.bin", buf, 5000, 10) == 0,
          "read_file: at/past the end -> 0");
    CHECK(t->read_file(t->ctx, "T1/none.bin", buf, 0, 10) == -1, "read_file: missing -> -1");
    struct Ent {
        std::string n;
        int64_t s;
    };
    std::vector<Ent> ents;
    auto cb = [](void *c, const char *n, int64_t s) { static_cast<std::vector<Ent> *>(c)->push_back({n, s}); };
    int k = t->list_dir(t->ctx, "T1", cb, &ents);
    bool ok = k == 2 && ents.size() == 2;
    for (auto &e : ents)
        ok &= (e.n == "a.bin" && e.s == 1000) || (e.n == "sub" && e.s == -1);
    CHECK(ok, "list_dir: entries, -1 for a subdirectory (%d)", k);
    CHECK(t->list_dir(t->ctx, "nope", cb, &ents) == -1, "list_dir: missing -> -1");
    CHECK(t->list_dir(t->ctx, "", nullptr, nullptr) >= 1, "list_dir: \"\" = the root");
    t->status(t->ctx, "MISSING: T1/x.bin");
    char st[AMYX_DSP_STATUS_MAX];
    unsigned seq = amyx_hsvc_status(&h, st, sizeof st);
    CHECK(seq == 1 && !strcmp(st, "MISSING: T1/x.bin"), "status: kept");
    std::string longs(200, 'x');
    t->status(t->ctx, longs.c_str());
    amyx_hsvc_status(&h, st, sizeof st);
    CHECK(strlen(st) == AMYX_DSP_STATUS_MAX - 1, "status: cut to %d chars", AMYX_DSP_STATUS_MAX - 1);
    amyx_hsvc_release(&h);
    // the default root: AMYX_DATA_DIR, XDG_DATA_HOME/amyx, HOME/.local/share/amyx
    char r[256];
    setenv("AMYX_DATA_DIR", "/x/y/", 1);
    amyx_hsvc_default_root(r, sizeof r);
    bool r1 = !strcmp(r, "/x/y");
    unsetenv("AMYX_DATA_DIR");
    setenv("XDG_DATA_HOME", "/d", 1);
    amyx_hsvc_default_root(r, sizeof r);
    bool r2 = !strcmp(r, "/d/amyx");
    unsetenv("XDG_DATA_HOME");
    std::string home = getenv("HOME") ? getenv("HOME") : "";
    setenv("HOME", "/h", 1);
    amyx_hsvc_default_root(r, sizeof r);
    bool r3 = !strcmp(r, "/h/.local/share/amyx");
    setenv("HOME", home.c_str(), 1);
    CHECK(r1 && r2 && r3, "default root: AMYX_DATA_DIR, XDG_DATA_HOME, HOME");
}

static void test_shared()
{
    printf("shared blocks\n");
    amyx_hsvc_t a, b;
    amyx_hsvc_init(&a, g_tmp.c_str(), "a");
    amyx_hsvc_init(&b, g_tmp.c_str(), "b");
    static std::atomic<int> fills{0};
    auto fill = [](void *m, void *c) {
        fills++;
        memset(m, *(int *)c, 64);
        return 0;
    };
    int v = 0x5a;
    size_t n0;
    unsigned c0 = amyx_hsvc_shared_count(&n0);
    const void *pa = a.table.shared_get(a.table.ctx, "t/one", 64, fill, &v);
    const void *pb = b.table.shared_get(b.table.ctx, "t/one", 64, fill, &v);
    CHECK(pa && pa == pb && fills == 1 && ((const unsigned char *)pa)[63] == 0x5a, "two instances, one fill, one block");
    CHECK(((uintptr_t)pa & 15) == 0, "16-byte aligned");
    CHECK(b.table.shared_get(b.table.ctx, "t/one", 65, fill, &v) == nullptr, "another size for the key -> NULL");
    auto bad = [](void *, void *) { return 1; };
    CHECK(a.table.shared_get(a.table.ctx, "t/bad", 16, bad, nullptr) == nullptr, "a failed fill -> NULL");
    auto fill16 = [](void *m, void *) {
        memset(m, 1, 16);
        return 0;
    };
    CHECK(a.table.shared_get(a.table.ctx, "t/bad", 16, fill16, nullptr) != nullptr, "... and a later call tries again");
    size_t n1;
    CHECK(amyx_hsvc_shared_count(&n1) == c0 + 2 && n1 == n0 + 80, "registry: 2 blocks, 80 bytes");
    a.table.shared_put(a.table.ctx, "t/one");
    CHECK(amyx_hsvc_shared_count(nullptr) == c0 + 2, "put by one of two: kept");
    amyx_hsvc_release(&b);   // b's t/one: the last reference
    CHECK(amyx_hsvc_shared_count(nullptr) == c0 + 1, "release of the last holder frees it");
    amyx_hsvc_release(&a);   // a's t/bad
    CHECK(amyx_hsvc_shared_count(nullptr) == c0, "release frees what an instance still holds");
    // concurrent callers: one fill, the others wait for it and get the same block
    fills = 0;
    std::vector<amyx_hsvc_t> hs(8);
    std::vector<const void *> got(8);
    for (auto &h : hs)
        amyx_hsvc_init(&h, g_tmp.c_str(), "c");
    auto slow = [](void *m, void *) {
        fills++;
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        memset(m, 7, 4096);
        return 0;
    };
    std::vector<std::thread> th;
    for (int i = 0; i < 8; i++)
        th.emplace_back([&, i] { got[i] = hs[i].table.shared_get(hs[i].table.ctx, "t/conc", 4096, slow, nullptr); });
    for (auto &t : th)
        t.join();
    bool same = true;
    for (auto *g : got)
        same &= g && g == got[0] && ((const unsigned char *)g)[4095] == 7;
    CHECK(same && fills == 1, "8 threads at once: 1 fill, the same complete block (fills %d)", fills.load());
    for (auto &h : hs)
        amyx_hsvc_release(&h);
    CHECK(amyx_hsvc_shared_count(nullptr) == c0, "all released");
}

// a plugin that (wrongly) calls the services from process(), and reports latency_now
struct Bad {
    const amyx_dsp_host_t *h;
    int64_t got;
};
static amyx_dsp_mem_req_t bad_req(float, uint32_t) { return {sizeof(Bad), 0}; }
static int bad_init(void *, void *, float, uint32_t) { return 0; }
static int bad_init_ex(void *m, void *, float, uint32_t, const amyx_dsp_host_t *h)
{
    static_cast<Bad *>(m)->h = h;
    static_cast<Bad *>(m)->got = h->file_size(h->ctx, "T1/a.bin");   // allowed here
    return 0;
}
static void bad_process(void *m, amyx_dsp_io_t *)
{
    Bad *b = static_cast<Bad *>(m);
    b->got = b->h->file_size(b->h->ctx, "T1/a.bin");
}
static uint32_t bad_latency(void *) { return 77; }
static amyx_dsp_plugin_t bad_plugin()
{
    amyx_dsp_plugin_t p{};
    p.api_version = AMYX_DSP_API_VERSION;
    p.name = "svc_bad";
    p.description = "";
    p.license = "MIT";
    p.mem_req = bad_req;
    p.init = bad_init;
    p.process = bad_process;
    p.init_ex = bad_init_ex;
    p.latency = 5;
    p.latency_now = bad_latency;
    return p;
}

static void test_audio_side()
{
    printf("audio side\n");
    static amyx_dsp_plugin_t p = bad_plugin();
    SlotHost h(48000.0f, 32);
    h.data_dir = g_tmp;
    h.add(&p);
    Bad *b = static_cast<Bad *>(h.slot(0).mem);
    CHECK(b->got == 1000, "init_ex: services work");
    unsigned long v0 = amyx_hsvc_violations();
    std::vector<float> o(32);
    float *outs[AMYX_DSP_NUM_OUT] = {o.data(), o.data(), o.data(), o.data()};
    h.process_block(nullptr, outs, 32);
    CHECK(b->got == -1 && amyx_hsvc_violations() == v0 + 1, "from process(): fails and is counted");
    CHECK(amyx_dsp_latency(&p, h.slot(0).mem) == 77, "amyx_dsp_latency: latency_now over the field");
}

static void test_oot_rom()
{
    printf("oot_rom (the test plugin)\n");
    const amyx_dsp_plugin_t *p = find_plugin("oot_rom");
    if (!p) {
        printf("  skip  oot_rom not built (AMYX_DSP_TEST_EXTRA_PLUGIN=OFF)\n");
        return;
    }
    int prog = -1;
    for (uint32_t i = 0; i < p->num_params; i++)
        if (!strcmp(p->params[i].name, "program"))
            prog = (int)i;
    CHECK(prog >= 0 && (p->params[prog].flags & AMYX_DSP_PARAM_RUNTIME_LABELS), "program: RUNTIME_LABELS");
    std::string empty = g_tmp + "/empty";
    mkdir(empty.c_str(), 0755);
    auto render = [&](SlotHost &h) {
        std::vector<float> l(48000), r(48000);
        const uint8_t on[3] = {0x90, 69, 100};
        h.post_midi(on, 3);
        for (size_t f = 0; f < l.size(); f += 32) {
            float *outs[AMYX_DSP_NUM_OUT] = {l.data() + f, r.data() + f, nullptr, nullptr};
            h.process_block(nullptr, outs, 32);
        }
        double e = 0;
        for (float x : l)
            e += (double)x * x;
        return std::sqrt(e / (double)l.size());
    };
    {
        SlotHost h(48000.0f, 32);
        h.data_dir = empty;
        h.quiet_status = true;
        h.add(p);
        char st[AMYX_DSP_STATUS_MAX];
        amyx_hsvc_status(h.slot(0).svc.get(), st, sizeof st);
        CHECK(!strcmp(st, "MISSING: OOTROM/oot_rom.bin"), "missing file: status \"%s\"", st);
        char nm[32] = "x";
        p->param_str(h.slot(0).mem, (uint32_t)prog, 0, nm, sizeof nm);
        CHECK(!*nm, "missing file: no program names");
        CHECK(render(h) == 0.0, "missing file: silence");
        CHECK(amyx_hsvc_shared_count(nullptr) == 0, "missing file: no shared block");
    }
    write_file("OOTROM/oot_rom.bin", {'O', 'O', 'T', 'R', 99, 0, 0, 0});
    {
        SlotHost h(48000.0f, 32);
        h.data_dir = g_tmp;
        h.quiet_status = true;
        h.add(p);
        char st[AMYX_DSP_STATUS_MAX];
        amyx_hsvc_status(h.slot(0).svc.get(), st, sizeof st);
        CHECK(!strcmp(st, "ERROR: OOTROM/oot_rom.bin: bad format") && amyx_hsvc_shared_count(nullptr) == 0,
              "bad file: status \"%s\", no block", st);
    }
    std::vector<unsigned char> rom = make_rom(5);
    write_file("OOTROM/oot_rom.bin", rom);
    {
        SlotHost h(48000.0f, 32);
        h.data_dir = g_tmp;
        h.quiet_status = true;
        h.add(p, "a");
        h.add(p, "b");
        size_t bytes;
        CHECK(amyx_hsvc_shared_count(&bytes) == 1, "two instances: one shared block (%zu bytes)", bytes);
        char st[AMYX_DSP_STATUS_MAX];
        amyx_hsvc_status(h.slot(1).svc.get(), st, sizeof st);
        CHECK(!*st, "loaded: status cleared");
        char n0[32], n4[32], n5[32] = "x";
        p->param_str(h.slot(1).mem, (uint32_t)prog, 0, n0, sizeof n0);
        p->param_str(h.slot(0).mem, (uint32_t)prog, 4, n4, sizeof n4);
        p->param_str(h.slot(0).mem, (uint32_t)prog, 5, n5, sizeof n5);
        CHECK(!strcmp(n0, "Wave 00") && !strcmp(n4, "Wave 04") && !*n5, "program names from the file (\"%s\", \"%s\", \"%s\")",
              n0, n4, n5);
        double rms = render(h);
        CHECK(rms > 0.05, "sound (rms %.3f)", rms);
    }
    CHECK(amyx_hsvc_shared_count(nullptr) == 0, "SlotHost gone: the block freed");
    // runtime labels while background() loads on another thread (TSan in the btsan build): the
    // UI thread reads the names during the load; it sees none or the complete list
    {
        int partial = 0, seen = 0;
        for (int round = 0; round < 20; round++) {
            SlotHost h(48000.0f, 32);
            h.data_dir = g_tmp;
            h.quiet_status = true;
            h.bg_manual = true;   // add() leaves background() to us
            h.add(p);
            void *mem = h.slot(0).mem;
            std::atomic<bool> done{false};
            std::thread bg([&] {
                while (p->background(mem)) {
                }
                done = true;
            });
            for (;;) {
                bool fin = done.load();
                char a[32], c[32];
                p->param_str(mem, (uint32_t)prog, 0, a, sizeof a);
                p->param_str(mem, (uint32_t)prog, 4, c, sizeof c);
                if (*a) {
                    seen++;
                    partial += strcmp(a, "Wave 00") || strcmp(c, "Wave 04");
                }
                if (fin)
                    break;
            }
            bg.join();
        }
        CHECK(partial == 0 && seen > 0, "names read while loading: never partial (%d reads saw names)", seen);
    }
}

int main()
{
    char t[] = "/tmp/amyx_svc_XXXXXX";
    const char *tmpdir = getenv("TMPDIR");
    std::string tpl = std::string(tmpdir && *tmpdir ? tmpdir : "/tmp") + "/amyx_svc_XXXXXX";
    std::vector<char> b(tpl.begin(), tpl.end());
    b.push_back(0);
    if (!mkdtemp(b.data()) && !mkdtemp(t)) {
        perror("mkdtemp");
        return 2;
    }
    g_tmp = b.data();
    test_files();
    test_shared();
    test_audio_side();
    test_oot_rom();
    std::string rm = "rm -rf '" + g_tmp + "'";
    if (system(rm.c_str())) {
    }
    printf("%s (%d failed)\n", g_fail ? "FAIL" : "PASS", g_fail);
    return g_fail ? 1 : 0;
}
