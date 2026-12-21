// lv2_offline.cpp -- a minimal lilv offline host for the amyx LV2 bundles (4h): WAV in ->
// one LV2 plugin -> WAV out, with control values and timed MIDI, to check the wrapper against
// `amyx-dsp offline` (bit-exact at the same block size).
// SPDX-License-Identifier: MIT
//
//   lv2_offline URI [-i in.wav] -o out.wav [--rate 48000] [-n HOSTBLOCK] [--max-block N]
//               [--seconds S] [--set SYMBOL=V]... [--script FILE] [--var] [--quant N] [--ref REF.wav]
//   lv2_offline --gen test.wav [RATE [silence|dup3]]   a deterministic 2.5 s test signal (PCM16;
//               dup3: 3 channels L, R, L -- for `amyx-dsp offline --in-map usb3,usb4,adc_l`)
//
// --worker sync|thread: provide the LV2 worker (sync: work() inside schedule_work, as offline
// hosts may; thread: a worker thread, as jalv). Without it the wrapper runs background() itself.
// --trace SYMBOL: print the frames where that output port changes.
// CV: script lines `T cvin CH V` (CV in CH = 1|2 steps to V, port units -1..1 = +-5 V at the
// plugin) and `T cvramp CH V0 V1 DUR`
// (a per-sample ramp); --cv-unconnected leaves the CV inputs unconnected (NULL: 0 V).
// --emit-cv FILE: the CV the plugin sees per block (the previous block's mean, as the wrapper
// computes it, in volts: x 5) as `amyx-dsp offline` script lines `T cv CH-1 V`, for the reference.
//
// --ref: compare the output with REF.wav sample by sample; exit 1 unless bit-identical.
//
// --script: the amyx-dsp script subset `T note N VEL LEN`, `T midi HH HH ..`, `T set 0.SYMBOL V`,
// `T bend V` (-8192..8191). An event at time T lands on the first frame >= T*rate that is a
// multiple of --quant (default 32 = amyx-dsp's block, as `amyx-dsp offline -n 32`; --quant 1
// passes exact frames and leaves the quantizing to the wrapper).
// --var: random host block sizes 1..HOSTBLOCK (deterministic), as hosts with variable periods.
// Without -i: silence in, --seconds long (default 2).
#include <lilv/lilv.h>
#include <lv2/atom/atom.h>
#include <lv2/atom/forge.h>
#include <lv2/atom/util.h>
#include <lv2/buf-size/buf-size.h>
#include <lv2/midi/midi.h>
#include <lv2/options/options.h>
#include <lv2/urid/urid.h>
#include <lv2/worker/worker.h>
#include <sndfile.h>

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <mutex>
#include <thread>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

static std::map<std::string, LV2_URID> g_urids;
static std::vector<std::string> g_unmap;

static LV2_URID map_uri(LV2_URID_Map_Handle, const char *uri)
{
    auto it = g_urids.find(uri);
    if (it != g_urids.end())
        return it->second;
    g_unmap.push_back(uri);
    return g_urids[uri] = (LV2_URID)g_unmap.size();
}

static const char *unmap_uri(LV2_URID_Unmap_Handle, LV2_URID u)
{
    return u && u <= g_unmap.size() ? g_unmap[u - 1].c_str() : nullptr;
}

struct Ev {
    uint64_t frame;
    int kind;   // 0 midi, 1 set
    std::vector<uint8_t> msg;
    std::string sym;
    float v;
};

// the LV2 worker (--worker)
struct Worker {
    int mode = 0;   // 1 sync, 2 thread
    LV2_Handle handle = nullptr;
    const LV2_Worker_Interface *iface = nullptr;
    std::mutex mu;
    std::condition_variable cv;
    std::deque<std::vector<uint8_t>> jobs, responses;
    std::thread th;
    bool quit = false;
    uint64_t done = 0;
};

static LV2_Worker_Status w_respond(LV2_Worker_Respond_Handle h, uint32_t size, const void *data)
{
    Worker *w = (Worker *)h;
    std::lock_guard<std::mutex> g(w->mu);
    w->responses.emplace_back((const uint8_t *)data, (const uint8_t *)data + size);
    return LV2_WORKER_SUCCESS;
}

static LV2_Worker_Status w_schedule(LV2_Worker_Schedule_Handle h, uint32_t size, const void *data)
{
    Worker *w = (Worker *)h;
    if (w->mode == 1) {
        w->iface->work(w->handle, w_respond, w, size, data);
        w->done++;
        return LV2_WORKER_SUCCESS;
    }
    {
        std::lock_guard<std::mutex> g(w->mu);
        w->jobs.emplace_back((const uint8_t *)data, (const uint8_t *)data + size);
    }
    w->cv.notify_one();
    return LV2_WORKER_SUCCESS;
}

static void w_thread(Worker *w)
{
    std::unique_lock<std::mutex> lk(w->mu);
    for (;;) {
        w->cv.wait(lk, [w] { return w->quit || !w->jobs.empty(); });
        if (w->jobs.empty())
            return;
        std::vector<uint8_t> j = std::move(w->jobs.front());
        w->jobs.pop_front();
        lk.unlock();
        w->iface->work(w->handle, w_respond, w, (uint32_t)j.size(), j.data());
        lk.lock();
        w->done++;
    }
}

static void w_after_run(Worker *w)
{
    std::deque<std::vector<uint8_t>> r;
    {
        std::lock_guard<std::mutex> g(w->mu);
        r.swap(w->responses);
    }
    for (auto &x : r)
        w->iface->work_response(w->handle, (uint32_t)x.size(), x.data());
    if (w->iface->end_run)
        w->iface->end_run(w->handle);
}

static int die(const std::string &m)
{
    fprintf(stderr, "lv2_offline: %s\n", m.c_str());
    return 2;
}

static bool read_wav(const std::string &p, std::vector<float> &l, std::vector<float> &r, int *rate)
{
    SF_INFO si{};
    SNDFILE *sf = sf_open(p.c_str(), SFM_READ, &si);
    if (!sf)
        return false;
    std::vector<float> buf((size_t)si.frames * (size_t)si.channels);
    sf_readf_float(sf, buf.data(), si.frames);
    sf_close(sf);
    l.resize((size_t)si.frames);
    r.resize((size_t)si.frames);
    for (sf_count_t k = 0; k < si.frames; k++) {
        l[(size_t)k] = buf[(size_t)k * (size_t)si.channels];
        r[(size_t)k] = buf[(size_t)k * (size_t)si.channels + (si.channels > 1 ? 1 : 0)];
    }
    if (rate)
        *rate = si.samplerate;
    return true;
}

// sine + noise, an impulse after 0.1 s of silence on L, a louder stretch on R
static int gen(const std::string &p, int sr, const std::string &mode)
{
    const int n = sr * 5 / 2, ch = mode == "dup3" ? 3 : 2;
    const bool silent = mode == "silence";
    std::vector<short> x((size_t)n * (size_t)ch);
    uint32_t rnd = 1;
    auto noise = [&]() {
        rnd = rnd * 1664525u + 1013904223u;
        return ((float)(rnd >> 8) / 8388608.0f - 1.0f);
    };
    for (int i = 0; i < n; i++) {
        double t = (double)i / sr;
        double l = 0.3 * sin(2 * M_PI * 220 * t) + 0.1 * noise();
        double r = 0.3 * sin(2 * M_PI * 330 * t * (1 + 0.1 * t)) + 0.05 * noise();
        if (i < 4800) l = 0;
        if (i == 4800) l = 0.9;
        if (i >= 24000 && i < 30000) r *= 3;
        if (silent) l = r = 0;
        x[(size_t)i * (size_t)ch] = (short)std::lround(std::max(-1.0, std::min(1.0, l)) * 32767);
        x[(size_t)i * (size_t)ch + 1] = (short)std::lround(std::max(-1.0, std::min(1.0, r)) * 32767);
        if (ch == 3)
            x[(size_t)i * 3 + 2] = x[(size_t)i * 3];
    }
    SF_INFO so{};
    so.samplerate = sr;
    so.channels = ch;
    so.format = SF_FORMAT_WAV | SF_FORMAT_PCM_16;
    SNDFILE *sf = sf_open(p.c_str(), SFM_WRITE, &so);
    if (!sf)
        return die("cannot write " + p);
    sf_writef_short(sf, x.data(), n);
    sf_close(sf);
    return 0;
}

int main(int argc, char **argv)
{
    if (argc < 2)
        return die("usage: lv2_offline URI [-i in.wav] -o out.wav [--rate R] [-n N] [--max-block N] [--set S=V] [--script F] [--var]");
    if (!strcmp(argv[1], "--gen"))
        return argc > 2 ? gen(argv[2], argc > 3 ? atoi(argv[3]) : 48000, argc > 4 ? argv[4] : "")
                        : die("--gen FILE [RATE [silence|dup3]]");
    std::string uri = argv[1], in_path, out_path, script, ref, trace, emit_cv;
    bool cv_unconnected = false;
    struct CvSeg {
        uint64_t f0, f1;
        int ch;
        float v0, v1;
        bool ramp;
    };
    std::vector<CvSeg> cvsegs;
    Worker worker;
    double rate = 48000, seconds = 2.0;
    uint32_t hb = 32, maxb = 32, quant = 32;
    bool var = false;
    std::vector<std::pair<std::string, float>> sets;
    for (int i = 2; i < argc; i++) {
        std::string a = argv[i];
        auto val = [&]() -> std::string {
            if (i + 1 >= argc)
                exit(die("missing value for " + a));
            return argv[++i];
        };
        if (a == "-i") in_path = val();
        else if (a == "-o") out_path = val();
        else if (a == "--rate") rate = atof(val().c_str());
        else if (a == "-n") hb = (uint32_t)atoi(val().c_str());
        else if (a == "--max-block") maxb = (uint32_t)atoi(val().c_str());
        else if (a == "--quant") quant = (uint32_t)atoi(val().c_str());
        else if (a == "--seconds") seconds = atof(val().c_str());
        else if (a == "--script") script = val();
        else if (a == "--var") var = true;
        else if (a == "--ref") ref = val();
        else if (a == "--trace") trace = val();
        else if (a == "--emit-cv") emit_cv = val();
        else if (a == "--cv-unconnected") cv_unconnected = true;
        else if (a == "--worker") {
            std::string m = val();
            worker.mode = m == "sync" ? 1 : m == "thread" ? 2 : 0;
            if (!worker.mode)
                return die("--worker sync|thread");
        }
        else if (a == "--set") {
            std::string s = val();
            size_t eq = s.find('=');
            if (eq == std::string::npos)
                return die("--set SYMBOL=V");
            sets.push_back({s.substr(0, eq), (float)atof(s.c_str() + eq + 1)});
        } else
            return die("unknown option " + a);
    }
    if (out_path.empty())
        return die("-o out.wav");
    // input
    std::vector<float> inl, inr;
    if (!in_path.empty()) {
        if (!read_wav(in_path, inl, inr, nullptr))
            return die("cannot read " + in_path);
    } else {
        inl.assign((size_t)(seconds * rate), 0.0f);
        inr = inl;
    }
    size_t frames = inl.size();
    // events
    std::vector<Ev> evs;
    auto at = [&](double t) {
        uint64_t f = (uint64_t)std::ceil(t * rate - 1e-6);
        return (f + quant - 1) / quant * quant;
    };
    if (!script.empty()) {
        std::ifstream f(script);
        if (!f)
            return die("cannot read " + script);
        std::string line;
        while (std::getline(f, line)) {
            size_t h = line.find('#');
            if (h != std::string::npos)
                line.resize(h);
            std::istringstream s(line);
            double t;
            std::string cmd;
            if (!(s >> t >> cmd))
                continue;
            if (cmd == "note") {
                int n, v;
                double len;
                s >> n >> v >> len;
                evs.push_back({at(t), 0, {0x90, (uint8_t)n, (uint8_t)v}, "", 0});
                evs.push_back({at(t + len), 0, {0x80, (uint8_t)n, 0}, "", 0});
            } else if (cmd == "midi") {
                Ev e{at(t), 0, {}, "", 0};
                std::string hx;
                while (s >> hx)
                    e.msg.push_back((uint8_t)strtoul(hx.c_str(), nullptr, 16));
                evs.push_back(e);
            } else if (cmd == "bend") {
                int v;
                s >> v;
                v += 8192;
                evs.push_back({at(t), 0, {0xE0, (uint8_t)(v & 127), (uint8_t)(v >> 7)}, "", 0});
            } else if (cmd == "cvin" || cmd == "cvramp") {
                int ch;
                float v0, v1 = 0;
                double dur = 0;
                s >> ch >> v0;
                if (cmd == "cvramp")
                    s >> v1 >> dur;
                uint64_t f0 = (uint64_t)std::llround(t * rate);
                cvsegs.push_back({f0, (uint64_t)std::llround((t + dur) * rate), (ch - 1) & 1, v0, v1, cmd == "cvramp"});
            } else if (cmd == "set") {
                std::string sp;
                float v;
                s >> sp >> v;
                size_t d = sp.find('.');
                evs.push_back({at(t), 1, {}, d == std::string::npos ? sp : sp.substr(d + 1), v});
            }
        }
    }
    std::stable_sort(evs.begin(), evs.end(), [](const Ev &a, const Ev &b) { return a.frame < b.frame; });
    // CV inputs, per sample: steps hold, ramps run linearly from f0 to f1 and then hold v1
    std::vector<float> cvbuf[2] = {std::vector<float>(frames, 0.0f), std::vector<float>(frames, 0.0f)};
    for (auto &g : cvsegs)
        for (uint64_t f = g.f0; f < frames; f++) {
            float v = g.v0;
            if (g.ramp)
                v = f >= g.f1 ? g.v1 : g.v0 + (g.v1 - g.v0) * (float)((double)(f - g.f0) / (double)(g.f1 - g.f0));
            cvbuf[g.ch][f] = v;
        }
    if (!emit_cv.empty()) {   // what the wrapper hands the plugin: block b sees the mean of b-1
        FILE *ef = fopen(emit_cv.c_str(), "w");
        if (!ef)
            return die("cannot write " + emit_cv);
        const uint64_t B = maxb < 32 ? maxb : 32;
        for (int c = 0; c < 2; c++) {
            float last = 0.0f;
            for (uint64_t b = 1; b * B < frames; b++) {
                double sum = 0.0;
                for (uint64_t f = (b - 1) * B; f < b * B; f++)
                    sum += (double)cvbuf[c][f];
                float v = (float)(sum / (double)B) * 5.0f;   // the wrapper: -1..1 port x 5 V (AMYX_LV2_CV_IN_VOLTS)
                if (v != last)
                    fprintf(ef, "%.10f cv %d %.9g\n", ((double)(b * B) - 0.25) / rate, c, (double)v);
                last = v;
            }
        }
        fclose(ef);
    }
    // plugin
    LilvWorld *w = lilv_world_new();
    lilv_world_load_all(w);
    LilvNode *un = lilv_new_uri(w, uri.c_str());
    const LilvPlugin *pl = lilv_plugins_get_by_uri(lilv_world_get_all_plugins(w), un);
    if (!pl)
        return die("no plugin " + uri + " on LV2_PATH");
    LV2_URID_Map map = {nullptr, map_uri};
    LV2_URID_Unmap unmap = {nullptr, unmap_uri};
    int32_t maxb_i = (int32_t)maxb;
    LV2_Options_Option opts[] = {
        {LV2_OPTIONS_INSTANCE, 0, map_uri(nullptr, LV2_BUF_SIZE__maxBlockLength), sizeof(int32_t),
         map_uri(nullptr, LV2_ATOM__Int), &maxb_i},
        {LV2_OPTIONS_INSTANCE, 0, 0, 0, 0, nullptr}};
    LV2_Feature fmap = {LV2_URID__map, &map}, funmap = {LV2_URID__unmap, &unmap}, fopt = {LV2_OPTIONS__options, opts};
    LV2_Worker_Schedule sched = {&worker, w_schedule};
    LV2_Feature fwork = {LV2_WORKER__schedule, &sched};
    const LV2_Feature *feats[] = {&fmap, &funmap, &fopt, worker.mode ? &fwork : nullptr, nullptr};
    auto t0 = std::chrono::steady_clock::now();
    LilvInstance *inst = lilv_plugin_instantiate(pl, rate, feats);
    double inst_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    if (!inst)
        return die("instantiate failed");
    fprintf(stderr, "instantiate: %.2f ms\n", inst_ms);
    if (worker.mode) {
        worker.handle = lilv_instance_get_handle(inst);
        worker.iface = (const LV2_Worker_Interface *)lilv_instance_get_extension_data(inst, LV2_WORKER__interface);
        if (!worker.iface)
            worker.mode = 0;   // the plugin has no background work
        else if (worker.mode == 2)
            worker.th = std::thread(w_thread, &worker);
    }
    uint32_t np = lilv_plugin_get_num_ports(pl);
    std::vector<float> ctl(np, 0.0f), mins(np), maxs(np), defs(np);
    lilv_plugin_get_port_ranges_float(pl, mins.data(), maxs.data(), defs.data());
    LilvNode *audio = lilv_new_uri(w, LILV_URI_AUDIO_PORT), *control = lilv_new_uri(w, LILV_URI_CONTROL_PORT),
             *atomp = lilv_new_uri(w, LV2_ATOM__AtomPort), *input = lilv_new_uri(w, LILV_URI_INPUT_PORT);
    std::map<std::string, uint32_t> sym2port;
    int pin_l = -1, pin_r = -1, pout_l = -1, pout_r = -1, patom = -1;
    for (uint32_t k = 0; k < np; k++) {
        const LilvPort *pt = lilv_plugin_get_port_by_index(pl, k);
        std::string sym = lilv_node_as_string(lilv_port_get_symbol(pl, pt));
        sym2port[sym] = k;
        bool in = lilv_port_is_a(pl, pt, input);
        if (lilv_port_is_a(pl, pt, control))
            ctl[k] = std::isnan(defs[k]) ? 0.0f : defs[k];
        else if (lilv_port_is_a(pl, pt, audio)) {
            if (in)
                (pin_l < 0 ? pin_l : pin_r) = (int)k;
            else
                (pout_l < 0 ? pout_l : pout_r) = (int)k;
        } else if (lilv_port_is_a(pl, pt, atomp) && in)
            patom = (int)k;
    }
    for (auto &s : sets) {
        auto it = sym2port.find(s.first);
        if (it == sym2port.end())
            return die("no port " + s.first);
        ctl[it->second] = s.second;
    }
    uint32_t cap = std::max(hb, 1u);
    std::vector<float> bil(cap), bir(cap), bol(cap), bor(cap), bcv[2] = {std::vector<float>(cap), std::vector<float>(cap)},
        bcvo[2] = {std::vector<float>(cap), std::vector<float>(cap)};
    int pcv_in[2] = {-1, -1}, pcv_out[2] = {-1, -1};
    for (int c = 0; c < 2; c++) {
        auto a = sym2port.find("cv_in_" + std::to_string(c + 1)), b = sym2port.find("cv_out_" + std::to_string(c + 1));
        if (a != sym2port.end()) pcv_in[c] = (int)a->second;
        if (b != sym2port.end()) pcv_out[c] = (int)b->second;
    }
    std::vector<uint8_t> abuf(65536);
    for (uint32_t k = 0; k < np; k++)
        lilv_instance_connect_port(inst, k, &ctl[k]);
    if (pin_l >= 0) lilv_instance_connect_port(inst, (uint32_t)pin_l, bil.data());
    if (pin_r >= 0) lilv_instance_connect_port(inst, (uint32_t)pin_r, bir.data());
    lilv_instance_connect_port(inst, (uint32_t)pout_l, bol.data());
    lilv_instance_connect_port(inst, (uint32_t)pout_r, bor.data());
    if (patom >= 0)
        lilv_instance_connect_port(inst, (uint32_t)patom, abuf.data());
    for (int c = 0; c < 2; c++) {
        if (pcv_in[c] >= 0)
            lilv_instance_connect_port(inst, (uint32_t)pcv_in[c], cv_unconnected ? nullptr : bcv[c].data());
        if (pcv_out[c] >= 0)
            lilv_instance_connect_port(inst, (uint32_t)pcv_out[c], bcvo[c].data());
    }
    lilv_instance_activate(inst);
    LV2_Atom_Forge forge;
    lv2_atom_forge_init(&forge, &map);
    LV2_URID midi_ev = map_uri(nullptr, LV2_MIDI__MidiEvent);
    std::vector<float> outl(frames), outr(frames);
    size_t ei = 0;
    uint32_t rnd = 12345;
    for (size_t pos = 0; pos < frames;) {
        uint32_t n = hb;
        if (var) {
            rnd = rnd * 1103515245u + 12345u;
            n = 1 + (rnd >> 8) % hb;
        }
        n = (uint32_t)std::min<size_t>(n, frames - pos);
        // control sets due at the block start (before run)
        while (ei < evs.size() && evs[ei].frame <= pos && evs[ei].kind == 1) {
            auto it = sym2port.find(evs[ei].sym);
            if (it != sym2port.end())
                ctl[it->second] = evs[ei].v;
            ei++;
        }
        if (patom >= 0) {
            lv2_atom_forge_set_buffer(&forge, abuf.data(), abuf.size());
            LV2_Atom_Forge_Frame fr;
            lv2_atom_forge_sequence_head(&forge, &fr, 0);
            while (ei < evs.size() && evs[ei].frame < pos + n) {
                if (evs[ei].kind == 1) {
                    if (evs[ei].frame > pos)
                        break;   // a set inside the block: next block
                    auto it = sym2port.find(evs[ei].sym);
                    if (it != sym2port.end())
                        ctl[it->second] = evs[ei].v;
                } else {
                    uint64_t f = evs[ei].frame > pos ? evs[ei].frame - pos : 0;
                    lv2_atom_forge_frame_time(&forge, (int64_t)f);
                    lv2_atom_forge_atom(&forge, (uint32_t)evs[ei].msg.size(), midi_ev);
                    lv2_atom_forge_write(&forge, evs[ei].msg.data(), (uint32_t)evs[ei].msg.size());
                }
                ei++;
            }
            lv2_atom_forge_pop(&forge, &fr);
        }
        std::copy(inl.begin() + (long)pos, inl.begin() + (long)(pos + n), bil.begin());
        std::copy(inr.begin() + (long)pos, inr.begin() + (long)(pos + n), bir.begin());
        for (int c = 0; c < 2; c++)
            std::copy(cvbuf[c].begin() + (long)pos, cvbuf[c].begin() + (long)(pos + n), bcv[c].begin());
        lilv_instance_run(inst, n);
        if (worker.mode)
            w_after_run(&worker);
        if (!trace.empty()) {
            static float last = NAN;
            auto it = sym2port.find(trace);
            if (it != sym2port.end() && ctl[it->second] != last) {
                printf("  trace %s = %g at frame %zu\n", trace.c_str(), ctl[it->second], pos + n);
                last = ctl[it->second];
            }
        }
        std::copy(bol.begin(), bol.begin() + n, outl.begin() + (long)pos);
        std::copy(bor.begin(), bor.begin() + n, outr.begin() + (long)pos);
        pos += n;
    }
    if (worker.mode == 2) {
        {
            std::lock_guard<std::mutex> g(worker.mu);
            worker.quit = true;
        }
        worker.cv.notify_one();
        worker.th.join();
    }
    if (worker.mode)
        fprintf(stderr, "worker: %llu jobs\n", (unsigned long long)worker.done);
    lilv_instance_deactivate(inst);
    // monitor/meter outputs at the end
    for (auto &kv : sym2port)
        if (kv.first.rfind("mon_", 0) == 0 || kv.first == "latency")
            printf("  %s = %g\n", kv.first.c_str(), ctl[kv.second]);
    lilv_instance_free(inst);
    SF_INFO so{};
    so.samplerate = (int)rate;
    so.channels = 2;
    so.format = SF_FORMAT_WAV | SF_FORMAT_FLOAT;
    SNDFILE *sf = sf_open(out_path.c_str(), SFM_WRITE, &so);
    if (!sf)
        return die("cannot write " + out_path);
    std::vector<float> il(frames * 2);
    for (size_t k = 0; k < frames; k++) {
        il[2 * k] = outl[k];
        il[2 * k + 1] = outr[k];
    }
    sf_writef_float(sf, il.data(), (sf_count_t)frames);
    sf_close(sf);
    printf("%s: %zu frames, host block %u%s, max-block %u -> %s\n", uri.c_str(), frames, hb, var ? " (var)" : "", maxb,
           out_path.c_str());
    lilv_node_free(un);
    lilv_node_free(audio);
    lilv_node_free(control);
    lilv_node_free(atomp);
    lilv_node_free(input);
    lilv_world_free(w);
    if (!ref.empty()) {
        std::vector<float> rl, rr;
        if (!read_wav(ref, rl, rr, nullptr))
            return die("cannot read " + ref);
        size_t bad = 0, first = 0;
        float md = 0.0f;
        for (size_t k = 0; k < frames; k++) {
            float d = k < rl.size() ? std::max(fabsf(outl[k] - rl[k]), fabsf(outr[k] - rr[k])) : 1.0f;
            if (d > 0.0f && !bad++)
                first = k;
            md = std::max(md, d);
        }
        if (rl.size() != frames)
            bad++;
        if (bad) {
            printf("DIFFERS from %s: %zu frames, max diff %g, first at %zu\n", ref.c_str(), bad, md, first);
            return 1;
        }
        printf("bit-exact with %s\n", ref.c_str());
    }
    return 0;
}
