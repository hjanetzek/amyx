// slot_host.cpp -- see slot_host.hpp
#include "slot_host.hpp"

#include <chrono>
#include <cstddef>
#include <cstring>

#include <chrono>

#include <cmath>
#include <cstdlib>
#include <cstring>
#include <dlfcn.h>
#include <stdexcept>
#ifdef AMYX_DSP_WITH_LOGUE
#include "logue_unit.hpp"
#endif

extern "C" {
// generated (registry.c): NULL-terminated
extern const amyx_dsp_plugin_t *const amyx_dsp_registry[];
}

namespace amyx_dsp {

const std::vector<const amyx_dsp_plugin_t *> &registry()
{
    static std::vector<const amyx_dsp_plugin_t *> r = [] {
        std::vector<const amyx_dsp_plugin_t *> v;
        for (int i = 0; amyx_dsp_registry[i]; i++)
            v.push_back(amyx_dsp_registry[i]);
        return v;
    }();
    return r;
}

static std::vector<const amyx_dsp_plugin_t *> &loaded()
{
    static std::vector<const amyx_dsp_plugin_t *> v;
    return v;
}

const amyx_dsp_plugin_t *find_plugin(const std::string &name)
{
    if (name.rfind("logue:", 0) == 0) {
#ifdef AMYX_DSP_WITH_LOGUE
        std::string err;
        const amyx_dsp_plugin_t *p = logue_load(name.substr(6), &err);
        if (!p)
            throw std::runtime_error(err);
        return p;
#else
        throw std::runtime_error("built without the logue_unit adapter (-DAMYX_DSP_LOGUE_SDK=<logue-sdk checkout>)");
#endif
    }
    for (auto *p : registry())
        if (name == p->name)
            return p;
    for (auto *p : loaded())
        if (name == p->name)
            return p;
    if (name.find(".so") != std::string::npos || name.find('/') != std::string::npos) {
        std::string err;
        const amyx_dsp_plugin_t *p = load_so(name, &err);
        if (!p)
            throw std::runtime_error(err);
        return p;
    }
    return nullptr;
}

// older descriptor layouts (amyx_dsp.h: hosts accept api_version 2..10 from .so files)
namespace {
struct ParamV4 {   // amyx_dsp_param_t before v5 (no group)
    const char *name, *unit;
    float min, max, def;
    uint32_t flags;
};
struct HeadV2 {    // v2: no flags field after category
    uint32_t api_version;
    const char *name, *description, *license;
    uint32_t version, category, num_params;
    const ParamV4 *params;
};
struct HeadV3 {    // v3/v4: flags after category
    uint32_t api_version;
    const char *name, *description, *license;
    uint32_t version, category, flags, num_params;
    const ParamV4 *params;
};
// the function-pointer part, identical from mem_req to load_preset in v2..v4
struct FnsV2 {
    amyx_dsp_mem_req_t (*mem_req)(float, uint32_t);
    int (*init)(void *, void *, float, uint32_t);
    void (*process)(void *, amyx_dsp_io_t *);
    void (*reset)(void *);
    void (*set_param)(void *, uint32_t, float);
    void (*param_str)(void *, uint32_t, float, char *, uint32_t);
    void (*note_on)(void *, uint8_t, float);
    void (*note_off)(void *, uint8_t);
    void (*all_notes_off)(void *);
    void (*pitch_bend)(void *, float);
    void (*tempo)(void *, float);
    void (*midi)(void *, const uint8_t *, uint32_t);
    uint32_t num_presets;
    const char *(*preset_name)(uint32_t);
    void (*load_preset)(void *, uint32_t);
};
struct TailV4 {
    int (*background)(void *);
    uint32_t swap_blocks;
    uint32_t (*swap_stats)(void *, uint32_t *);
};
struct V2 { HeadV2 h; FnsV2 f; };
struct V3 { HeadV3 h; FnsV2 f; };
struct V4 { HeadV3 h; FnsV2 f; TailV4 t; };
} // namespace

// a current-layout copy of an older descriptor (kept for the process lifetime)
static const amyx_dsp_plugin_t *upgrade(const void *raw, std::string *err)
{
    uint32_t api = *static_cast<const uint32_t *>(raw);
    if (api == AMYX_DSP_API_VERSION)
        return static_cast<const amyx_dsp_plugin_t *>(raw);
    if (api < 2 || api > AMYX_DSP_API_VERSION) {
        if (err) *err = "API version " + std::to_string(api) + " (this host: 2.." + std::to_string(AMYX_DSP_API_VERSION) + ")";
        return nullptr;
    }
    auto *p = new amyx_dsp_plugin_t();
    if (api == 5) {   // v5 = the current layout without the v6 tail (max_parts..process_mix)
        memcpy(p, raw, offsetof(amyx_dsp_plugin_t, max_parts));
        p->api_version = AMYX_DSP_API_VERSION;
        return p;
    }
    if (api == 9) {   // v9 = the current layout without the v10 tail (init_ex, latency_now)
        memcpy(p, raw, offsetof(amyx_dsp_plugin_t, init_ex));
        p->api_version = AMYX_DSP_API_VERSION;
        return p;
    }
    if (api == 8) {   // v8 = the current layout without the v9 tail (note_on_ex, note_off_ex, note_expr)
        memcpy(p, raw, offsetof(amyx_dsp_plugin_t, note_on_ex));
        p->api_version = AMYX_DSP_API_VERSION;
        return p;
    }
    if (api == 7) {   // v7 = the current layout without the v8 tail (param_info)
        memcpy(p, raw, offsetof(amyx_dsp_plugin_t, param_info));
        p->api_version = AMYX_DSP_API_VERSION;
        return p;
    }
    if (api == 6) {   // v6 = the current layout without the v7 tail (swap_frames, is_silent)
        memcpy(p, raw, offsetof(amyx_dsp_plugin_t, swap_frames));
        p->api_version = AMYX_DSP_API_VERSION;
        return p;
    }
    const ParamV4 *op = nullptr;
    const FnsV2 *f = nullptr;
    if (api == 2) {
        const V2 *d = static_cast<const V2 *>(raw);
        p->name = d->h.name; p->description = d->h.description; p->license = d->h.license;
        p->version = d->h.version; p->category = d->h.category; p->num_params = d->h.num_params;
        op = d->h.params;
        f = &d->f;
    } else {
        const V3 *d = static_cast<const V3 *>(raw);
        p->name = d->h.name; p->description = d->h.description; p->license = d->h.license;
        p->version = d->h.version; p->category = d->h.category; p->flags = d->h.flags; p->num_params = d->h.num_params;
        op = d->h.params;
        f = &d->f;
        if (api == 4) {
            const V4 *d4 = static_cast<const V4 *>(raw);
            p->background = d4->t.background;
            p->swap_blocks = d4->t.swap_blocks;
            p->swap_stats = d4->t.swap_stats;
        }
    }
    p->api_version = AMYX_DSP_API_VERSION;
    p->mem_req = f->mem_req; p->init = f->init; p->process = f->process; p->reset = f->reset;
    p->set_param = f->set_param; p->param_str = f->param_str; p->note_on = f->note_on; p->note_off = f->note_off;
    p->all_notes_off = f->all_notes_off; p->pitch_bend = f->pitch_bend; p->tempo = f->tempo; p->midi = f->midi;
    p->num_presets = f->num_presets; p->preset_name = f->preset_name; p->load_preset = f->load_preset;
    // the param table: the v4 stride, no groups
    auto *np = new amyx_dsp_param_t[p->num_params ? p->num_params : 1]();
    for (uint32_t i = 0; i < p->num_params; i++)
        np[i] = {op[i].name, op[i].unit, op[i].min, op[i].max, op[i].def, op[i].flags, nullptr};
    p->params = np;
    return p;
}

const amyx_dsp_plugin_t *load_so(const std::string &path, std::string *err)
{
    // RTLD_LOCAL: plugins (and logue units) may define the same symbols
    void *h = dlopen(path.c_str(), RTLD_NOW | RTLD_LOCAL);
    if (!h) {
        if (err) *err = dlerror();
        return nullptr;
    }
    const void *raw = dlsym(h, "amyx_dsp_plugin");
    if (!raw) {
        if (err) *err = path + ": no symbol amyx_dsp_plugin";
        dlclose(h);
        return nullptr;
    }
    std::string e;
    const amyx_dsp_plugin_t *p = upgrade(raw, &e);
    if (!p) {
        if (err) *err = path + ": " + e;
        dlclose(h);
        return nullptr;
    }
    loaded().push_back(p);
    return p;
}

const char *category_name(uint32_t c)
{
    static const char *const n[] = {"util", "osc", "synth", "modfx", "delfx", "revfx", "masterfx"};
    return c < 7 ? n[c] : "?";
}

static const char *const in_names[AMYX_DSP_NUM_IN] = {"adc_l", "adc_r", "usb1", "usb2", "usb3", "usb4"};
static const char *const out_names[AMYX_DSP_NUM_OUT] = {"dac_l", "dac_r", "usb_in1", "usb_in2"};
const char *bus_in_name(int i) { return i >= 0 && i < AMYX_DSP_NUM_IN ? in_names[i] : "none"; }
const char *bus_out_name(int i) { return i >= 0 && i < AMYX_DSP_NUM_OUT ? out_names[i] : "none"; }
int bus_in_from(const std::string &s)
{
    for (int i = 0; i < AMYX_DSP_NUM_IN; i++)
        if (s == in_names[i])
            return i;
    if (s == "none" || s == "-" || s == "silence")
        return -1;
    throw std::runtime_error("unknown input bus '" + s + "' (adc_l adc_r usb1..usb4 none)");
}
int bus_out_from(const std::string &s)
{
    for (int i = 0; i < AMYX_DSP_NUM_OUT; i++)
        if (s == out_names[i])
            return i;
    if (s == "none" || s == "-")
        return -1;
    throw std::runtime_error("unknown output bus '" + s + "' (dac_l dac_r usb_in1 usb_in2 none)");
}

void *aligned_zalloc(size_t n)
{
    size_t sz = (n + 15) & ~(size_t)15;
    if (!sz)
        sz = 16;
    void *p = aligned_alloc(16, sz);
    if (!p)
        throw std::runtime_error("out of memory");
    memset(p, 0, sz);
    return p;
}
void aligned_free(void *p) { free(p); }

std::string SlotHost::default_data_dir;

SlotHost::SlotHost(float sr, uint32_t block) : data_dir(default_data_dir), sr_(sr), block_(block), q_(1024)
{
    if (block < 1 || block > 4096)
        throw std::runtime_error("block size 1..4096");
    dry = {AMYX_DSP_IN_USB_1, AMYX_DSP_IN_USB_2, AMYX_DSP_IN_ADC_L, AMYX_DSP_IN_ADC_R};
    zero_.assign(block, 0.0f);
    for (auto &s : scratch_)
        s.assign(block, 0.0f);
    cv_out[0] = cv_out[1] = NAN;
}

SlotHost::~SlotHost()
{
    stop_background();
    if (part_thread_.joinable()) {
        {
            std::lock_guard<std::mutex> g(part_mu_);
            part_quit_ = true;
        }
        part_cv_.notify_all();
        part_thread_.join();
    }
    for (auto &s : slots_) {
        aligned_free(s.mem);
        aligned_free(s.fast);
    }
}

int SlotHost::add(const amyx_dsp_plugin_t *p, const std::string &label)
{
    if (!p)
        throw std::runtime_error("no plugin");
    if (p->api_version != AMYX_DSP_API_VERSION)
        throw std::runtime_error(std::string(p->name) + ": API version " + std::to_string(p->api_version) +
                                 ", host has " + std::to_string(AMYX_DSP_API_VERSION));
    if (!p->mem_req || !p->init || !p->process)
        throw std::runtime_error(std::string(p->name) + ": mem_req/init/process missing");
    if (p->flags & AMYX_DSP_FLAG_SINGLETON)
        for (const Slot &o : slots_)
            if (o.p == p)
                throw std::runtime_error(std::string(p->name) +
                                         ": single-instance plugin is already loaded (use another instance)");
    Slot s;
    s.p = p;
    s.label = label.empty() ? p->name : label;
    amyx_dsp_mem_req_t r = p->mem_req(sr_, block_);
    s.mem_size = r.mem;
    s.fast_size = r.fast_mem;
    s.mem = aligned_zalloc(r.mem);
    s.fast = aligned_zalloc(r.fast_mem);
    if (p->init_ex) {   // API v10: with the host services
        s.svc = std::shared_ptr<amyx_hsvc_t>(new amyx_hsvc_t, [](amyx_hsvc_t *h) {
            amyx_hsvc_release(h);
            delete h;
        });
        amyx_hsvc_init(s.svc.get(), data_dir.c_str(), s.label.c_str());
        if (quiet_status)
            s.svc->on_status = [](void *, const char *, const char *) {};
    }
    int e = s.svc ? p->init_ex(s.mem, s.fast, sr_, block_, &s.svc->table) : p->init(s.mem, s.fast, sr_, block_);
    if (e != 0) {
        aligned_free(s.mem);
        aligned_free(s.fast);
        throw std::runtime_error(std::string(p->name) + ": init() returned " + std::to_string(e));
    }
    for (uint32_t i = 0; i < p->num_params; i++)
        s.values.push_back(p->params[i].def);
    if (p->note_on_ex) {   // API v9: MIDI reaches it through the MPE translator
        s.mpe = std::make_shared<amyx_mpe_t>();
        amyx_mpe_init_for(s.mpe.get(), mpe, p, mpe_bend_range);
    }
    if (p->max_parts) {   // API v6: validate and allocate the part scratch
        if (!p->num_parts || !p->process_part || !p->process_mix || p->max_parts > AMYX_DSP_MAX_PARTS ||
            !p->part_channels || p->part_channels > AMYX_DSP_MAX_PART_CHANNELS) {
            aligned_free(s.mem);
            aligned_free(s.fast);
            throw std::runtime_error(std::string(p->name) + ": API v6 parts incomplete or over the limits");
        }
        s.part_frames = (block_ + p->part_extra_frames + 3u) & ~3u;
        s.part_stride = s.part_frames + kCanary;   // 16-byte aligned channels (floats, multiple of 4)
        s.part_buf.assign((size_t)p->max_parts * p->part_channels * s.part_stride + 4, kCanaryValue);
    }
    slots_.push_back(s);
    if (p->init_ex && p->background) {   // API v10: background() after init_ex (the plugin's loading)
        if (bg_async_.load())
            bg_wake_.store(true, std::memory_order_release);
        else if (!bg_manual) {
            int guard = 0;
            Slot &ns = slots_.back();
            while (ns.p->background(ns.mem) && ++guard < 100000)
                bg_calls++;
            bg_calls++;
        }
    }
    return (int)slots_.size() - 1;
}

int SlotHost::find_slot(const std::string &l) const
{
    for (size_t i = 0; i < slots_.size(); i++)
        if (slots_[i].label == l)
            return (int)i;
    char *end;
    long v = strtol(l.c_str(), &end, 10);
    if (!l.empty() && !*end && v >= 0 && (size_t)v < slots_.size())
        return (int)v;
    return -1;
}

int SlotHost::find_param(int slot, const std::string &name) const
{
    if (slot < 0 || (size_t)slot >= slots_.size())
        return -1;
    const amyx_dsp_plugin_t *p = slots_[slot].p;
    for (uint32_t i = 0; i < p->num_params; i++)
        if (name == p->params[i].name)
            return (int)i;
    char *end;
    long v = strtol(name.c_str(), &end, 10);
    if (!name.empty() && !*end && v >= 0 && (uint32_t)v < p->num_params)
        return (int)v;
    return -1;
}

void SlotHost::set_param_now(int slot, uint32_t idx, float v)
{
    Slot &s = slots_.at((size_t)slot);
    if (idx >= s.p->num_params)
        return;
    const amyx_dsp_param_t &pp = s.p->params[idx];
    if (pp.flags & AMYX_DSP_PARAM_OUTPUT)
        return;   // read-only monitor (API v5): never set_param it
    v = v < pp.min ? pp.min : v > pp.max ? pp.max : v;
    s.values[idx] = v;
    if (s.p->set_param)
        s.p->set_param(s.mem, idx, v);
    after_control();
}

void SlotHost::apply(const Event &e)
{
    switch (e.type) {
    case Event::SetParam:
        if (e.slot >= 0 && (size_t)e.slot < slots_.size())
            set_param_now(e.slot, e.index, e.value);
        break;
    case Event::Midi:
        dispatch_midi(e.msg, e.len, e.slot);
        break;
    case Event::Tempo:
        tempo_ = e.value;
        for (auto &s : slots_)
            if (s.p->tempo)
                s.p->tempo(s.mem, e.value);
        break;
    case Event::Preset:
        if (e.slot >= 0 && (size_t)e.slot < slots_.size()) {
            Slot &s = slots_[e.slot];
            if (s.p->load_preset && e.index < s.p->num_presets)
                s.p->load_preset(s.mem, e.index);
        }
        break;
    case Event::Cv:
        if (e.index < 2)
            cv_in[e.index] = e.value;
        break;
    case Event::CvMap: {
        CvMapEntry m;
        m.cv = e.index;
        m.slot = e.slot;
        m.param = (uint32_t)(e.msg[0] | e.msg[1] << 8);
        memcpy(&m.lo, &e.msg[2], 4);
        memcpy(&m.hi, &e.msg[6], 4);
        cv_maps.push_back(m);
        break;
    }
    case Event::Reset:
        bg_pause();   // the contract: no background() around reset()
        for (size_t i = 0; i < slots_.size(); i++)
            if ((e.slot < 0 || (int)i == e.slot) && slots_[i].p->reset)
                slots_[i].p->reset(slots_[i].mem);
        bg_resume();
        break;
    }
    if (e.type != Event::SetParam)   // (set_param_now already did)
        after_control();
}

// ---- background preparation (API v4)

void SlotHost::run_background_sync()
{
    for (auto &s : slots_)
        if (s.p->background) {
            if (in_process_.load() && std::this_thread::get_id() == proc_thread_)
                bg_in_process++;
            int guard = 0;
            while (s.p->background(s.mem) && ++guard < 100000)
                bg_calls++;
            bg_calls++;
        }
}

void SlotHost::after_control()
{
    bool any = false;
    for (auto &s : slots_)
        any |= s.p->background != nullptr;
    if (!any)
        return;
    if (bg_async_.load())
        bg_wake_.store(true, std::memory_order_release);
    else if (!bg_manual)
        run_background_sync();
}

void SlotHost::start_background()
{
    if (bg_async_.load())
        return;
    bg_stop_ = false;
    bg_async_ = true;
    bg_thread_ = std::thread([this] {
        while (!bg_stop_.load()) {
            if (bg_paused_.load() || !bg_wake_.exchange(false)) {
                std::this_thread::sleep_for(std::chrono::microseconds(500));
                continue;
            }
            bg_busy_ = true;
            bool more = false;
            if (!bg_paused_.load())
                for (auto &s : slots_)
                    if (s.p->background) {
                        bg_calls++;
                        more |= s.p->background(s.mem) != 0;
                    }
            bg_busy_ = false;
            if (more)
                bg_wake_ = true;
        }
    });
}

void SlotHost::stop_background()
{
    if (!bg_async_.load())
        return;
    bg_stop_ = true;
    if (bg_thread_.joinable())
        bg_thread_.join();
    bg_async_ = false;
}

void SlotHost::bg_pause()
{
    if (!bg_async_.load())
        return;
    bg_paused_ = true;
    while (bg_busy_.load())
        std::this_thread::yield();
}

void SlotHost::bg_resume()
{
    bg_paused_ = false;
    bg_wake_ = true;
}

uint32_t SlotHost::swaps(size_t i, uint32_t *late) const
{
    *late = 0;
    if (i >= slots_.size() || !slots_[i].p->swap_stats)
        return 0;
    return slots_[i].p->swap_stats(slots_[i].mem, late);
}

bool SlotHost::post(const Event &e)
{
    uint32_t h = qh_.load(std::memory_order_relaxed);
    uint32_t t = qt_.load(std::memory_order_acquire);
    if (h - t >= q_.size())
        return false;   // full: dropped
    q_[h % q_.size()] = e;
    qh_.store(h + 1, std::memory_order_release);
    return true;
}

void SlotHost::post_midi(const uint8_t *m, size_t n, int slot)
{
    Event e{};
    e.type = Event::Midi;
    e.slot = (int16_t)slot;
    e.len = (uint8_t)(n > sizeof e.msg ? sizeof e.msg : n);
    memcpy(e.msg, m, e.len);
    post(e);
}

void SlotHost::post_param(int slot, uint32_t idx, float v)
{
    Event e{};
    e.type = Event::SetParam;
    e.slot = (int16_t)slot;
    e.index = (uint16_t)idx;
    e.value = v;
    post(e);
}

void SlotHost::set_mpe(int slot, int on)
{
    if (slot >= 0 && (size_t)slot < slots_.size() && slots_[(size_t)slot].mpe)
        amyx_mpe_init_for(slots_[(size_t)slot].mpe.get(), on, slots_[(size_t)slot].p, mpe_bend_range);
}

namespace {
struct MpeCtx {
    const amyx_dsp_plugin_t *p;
    void *mem;
    float bend_range;
};
const amyx_mpe_out_t *mpe_out(MpeCtx *c)
{
    static thread_local amyx_mpe_out_t o;
    o.ctx = c;
    o.note_on = [](void *x, const amyx_dsp_note_t *e) {
        auto *c = static_cast<MpeCtx *>(x);
        c->p->note_on_ex(c->mem, e);
    };
    o.note_off = [](void *x, const amyx_dsp_note_t *e) {
        auto *c = static_cast<MpeCtx *>(x);
        if (c->p->note_off_ex)
            c->p->note_off_ex(c->mem, e);
    };
    o.expr = [](void *x, int32_t id, uint32_t k, float v) {
        auto *c = static_cast<MpeCtx *>(x);
        if (c->p->note_expr)
            c->p->note_expr(c->mem, id, k, v);
    };
    o.bend = [](void *x, float b) {
        auto *c = static_cast<MpeCtx *>(x);
        if (c->p->pitch_bend)
            c->p->pitch_bend(c->mem, b * c->bend_range);
    };
    o.all_off = [](void *x) {
        auto *c = static_cast<MpeCtx *>(x);
        if (c->p->all_notes_off)
            c->p->all_notes_off(c->mem);
    };
    o.midi = [](void *x, const uint8_t *m, uint32_t n) {
        auto *c = static_cast<MpeCtx *>(x);
        if (c->p->midi)
            c->p->midi(c->mem, m, n);
    };
    return &o;
}
} // namespace

void SlotHost::dispatch_midi(const uint8_t *m, size_t n, int only)
{
    if (n == 0)
        return;
    uint8_t st = m[0];
    // MIDI clock -> tempo (24 ppqn, averaged over a quarter note)
    if (st == 0xF8) {
        double t = (double)frame_ / (double)sr_;
        if (clock_t0_ < 0 || clock_ticks_ == 0) {
            clock_t0_ = t;
            clock_ticks_ = 0;
        }
        if (++clock_ticks_ == 24) {
            double dt = t - clock_t0_;
            if (dt > 0.05 && dt < 10.0) {
                float bpm = (float)(60.0 / dt);
                if (fabsf(bpm - tempo_) > 0.5f) {
                    Event e{};
                    e.type = Event::Tempo;
                    e.value = bpm;
                    apply(e);
                }
            }
            clock_t0_ = t;
            clock_ticks_ = 0;
        }
        return;
    }
    if (st == 0xFA || st == 0xFC) {    // start/stop: restart the measurement
        clock_t0_ = -1;
        return;
    }
    int type = st & 0xF0, ch = (st & 0x0F) + 1;
    bool chan = st < 0xF0;
    // host CC/bend/pressure mappings
    bool mapped = false;
    if (chan) {
        for (auto &mp : cc_maps) {
            if (mp.ch && mp.ch != ch)
                continue;
            float x;
            if (type == 0xB0 && n >= 3 && mp.cc == m[1])
                x = (float)m[2] / 127.0f;
            else if (type == 0xE0 && n >= 3 && mp.cc == -1)
                x = (float)((m[2] << 7) | m[1]) / 16383.0f;
            else if (type == 0xD0 && n >= 2 && mp.cc == -2)
                x = (float)m[1] / 127.0f;
            else
                continue;
            float v = mp.log && mp.lo > 0 && mp.hi > 0 ? mp.lo * powf(mp.hi / mp.lo, x) : mp.lo + (mp.hi - mp.lo) * x;
            if (mp.slot >= 0 && (size_t)mp.slot < slots_.size())
                set_param_now(mp.slot, mp.param, v);
            mapped = true;
        }
    }
    for (size_t i = 0; i < slots_.size(); i++) {
        if (only >= 0 && (int)i != only)
            continue;
        Slot &s = slots_[i];
        const amyx_dsp_plugin_t *p = s.p;
        if (chan && s.midi_ch && s.midi_ch != ch)
            continue;
        if (s.mpe) {   // API v9: the MPE translator (a mapped CC/bend/pressure stays with its map)
            if (mapped && (type == 0xB0 || type == 0xE0 || type == 0xD0))
                continue;
            MpeCtx c{p, s.mem, bend_range};
            amyx_mpe_midi(s.mpe.get(), m, (uint32_t)n, mpe_out(&c));
            continue;
        }
        bool handled = false;
        if (type == 0x90 && n >= 3 && m[2] > 0 && p->note_on) {
            p->note_on(s.mem, m[1], (float)m[2] / 127.0f);
            handled = true;
        } else if ((type == 0x80 || (type == 0x90 && m[2] == 0)) && n >= 3 && p->note_off) {
            p->note_off(s.mem, m[1]);
            handled = true;
        } else if (type == 0xB0 && n >= 3 && (m[1] == 120 || m[1] == 123) && p->all_notes_off) {
            p->all_notes_off(s.mem);
            handled = true;
        } else if (type == 0xE0 && n >= 3 && p->pitch_bend && !mapped) {
            int v = ((m[2] << 7) | m[1]) - 8192;
            p->pitch_bend(s.mem, (float)v / 8192.0f * bend_range);
            handled = true;
        }
        if (!handled && !(mapped && type == 0xB0) && p->midi)
            p->midi(s.mem, m, (uint32_t)n);
    }
}

void SlotHost::reset_all()
{
    Event e{};
    e.type = Event::Reset;
    e.slot = -1;
    apply(e);
}

static inline bool subnormal(float x) { return x != 0.0f && fabsf(x) < 1.17549435e-38f; }

void SlotHost::process_block(const float *const in[AMYX_DSP_NUM_IN], float *const out[AMYX_DSP_NUM_OUT], uint32_t n)
{
    if (n > block_)
        throw std::runtime_error("process_block: n > block");
    // drain the queue (between blocks)
    uint32_t t = qt_.load(std::memory_order_relaxed), h = qh_.load(std::memory_order_acquire);
    while (t != h) {
        apply(q_[t % q_.size()]);
        t++;
    }
    qt_.store(t, std::memory_order_release);

    amyx_dsp_io_t io;
    for (int i = 0; i < AMYX_DSP_NUM_IN; i++)
        io.in[i] = in && in[i] ? in[i] : zero_.data();
    for (int o = 0; o < AMYX_DSP_NUM_OUT; o++) {
        io.out[o] = out && out[o] ? out[o] : scratch_[o].data();
        int src = dry[(size_t)o];
        if (src >= 0)
            memcpy(io.out[o], io.in[src], n * sizeof(float));
        else
            memset(io.out[o], 0, n * sizeof(float));
    }
    for (auto &m : cv_maps) {   // the board's cv_maps(): before the slots
        float x = (cv_in[m.cv & 1] + 5.0f) * 0.1f;
        x = x < 0 ? 0 : x > 1 ? 1 : x;
        if (fabsf(x - m.last) < 0.002f)
            continue;
        m.last = x;
        if (m.slot >= 0 && (size_t)m.slot < slots_.size())
            set_param_now(m.slot, m.param, m.lo + x * (m.hi - m.lo));
    }
    io.cv_in[0] = cv_in[0];
    io.cv_in[1] = cv_in[1];
    io.n = n;
    io.frame = frame_;
    proc_thread_ = std::this_thread::get_id();
    for (auto &s : slots_) {
        io.cv_out[0] = io.cv_out[1] = NAN;
        in_process_.store(true, std::memory_order_relaxed);
        amyx_hsvc_audio_enter();   // API v10: no host services from here (checks)
        if (split && s.p->max_parts)
            run_split(s, io);
        else
            s.p->process(s.mem, &io);
        amyx_hsvc_audio_leave();
        in_process_.store(false, std::memory_order_relaxed);
        for (int c = 0; c < 2; c++)
            if (!std::isnan(io.cv_out[c]))
                cv_out[c] = io.cv_out[c];
        if (check_outputs)
            for (int o = 0; o < AMYX_DSP_NUM_OUT; o++)
                for (uint32_t i = 0; i < n; i++) {
                    float x = io.out[o][i];
                    if (!std::isfinite(x))
                        s.nonfinite++;
                    else {
                        if (subnormal(x))
                            s.subnormals++;
                        double a = fabs((double)x);
                        if (a > s.peak)
                            s.peak = a;
                        if (a > 16.0)
                            s.overs++;
                    }
                }
    }
    frame_ += n;
}

// API v6: num_parts, the parts (serially, or the odd ones on the part thread), process_mix
void SlotHost::run_split(Slot &s, amyx_dsp_io_t &io)
{
    const amyx_dsp_plugin_t *p = s.p;
    auto now = [] { return std::chrono::steady_clock::now(); };
    auto t0 = now();
    uint32_t k = p->num_parts(s.mem, &io);
    if (k > p->max_parts)
        k = p->max_parts;   // a plugin bug; counted by the check below
    // 16-byte aligned base (the vector's data is at least 8-aligned; skip to 16)
    float *base = s.part_buf.data();
    base += ((16u - ((uintptr_t)base & 15u)) & 15u) / sizeof(float);
    float *ch[AMYX_DSP_MAX_PARTS][AMYX_DSP_MAX_PART_CHANNELS];
    float *const *sp[AMYX_DSP_MAX_PARTS];
    uint8_t done[AMYX_DSP_MAX_PARTS];
    for (uint32_t v = 0; v < k; v++) {
        for (uint32_t c = 0; c < p->part_channels; c++)
            ch[v][c] = base + ((size_t)v * p->part_channels + c) * s.part_stride;
        sp[v] = ch[v];
        done[v] = (int)v != skip_part;
    }
    const amyx_dsp_io_t *cio = &io;
    double tmax = 0, tsum = 0;
    // checks: the parts must not write io->out (the chain's signal exists only in the mix)
    std::vector<float> outs;
    if (check_outputs)
        for (int o = 0; o < AMYX_DSP_NUM_OUT; o++)
            outs.insert(outs.end(), io.out[o], io.out[o] + io.n);
    if (parts_threads >= 2 && k > 1) {
        if (!part_thread_.joinable())
            part_thread_ = std::thread([this] {
                amyx_hsvc_audio_enter();   // the part thread only runs parts
                std::unique_lock<std::mutex> lk(part_mu_);
                uint64_t seen = 0;
                for (;;) {
                    part_cv_.wait(lk, [&] { return part_quit_ || part_gen_ != seen; });
                    if (part_quit_)
                        return;
                    seen = part_gen_;
                    auto job = part_job_;
                    lk.unlock();
                    job();
                    lk.lock();
                    part_done_ = seen;
                    part_cv_.notify_all();
                }
            });
        {
            std::lock_guard<std::mutex> g(part_mu_);
            void *mem = s.mem;
            std::array<float *const *, AMYX_DSP_MAX_PARTS> spa;
            for (uint32_t v = 0; v < k; v++)
                spa[v] = sp[v];
            part_job_ = [p, mem, cio, k, spa] {
                for (uint32_t v = 1; v < k; v += 2)
                    p->process_part(mem, cio, v, spa[v]);
            };
            part_gen_++;
        }
        part_cv_.notify_all();
        for (uint32_t v = 0; v < k; v += 2)
            p->process_part(s.mem, cio, v, sp[v]);
        std::unique_lock<std::mutex> lk(part_mu_);   // the barrier
        part_cv_.wait(lk, [&] { return part_done_ == part_gen_; });
    } else {
        for (uint32_t i = 0; i < k; i++) {
            uint32_t v = parts_reverse ? k - 1 - i : i;
            auto a = now();
            p->process_part(s.mem, cio, v, sp[v]);
            if (time_parts) {
                double d = std::chrono::duration<double, std::nano>(now() - a).count();
                tsum += d;
                tmax = d > tmax ? d : tmax;
            }
        }
    }
    auto t1 = now();
    if (check_outputs) {
        size_t at = 0;
        for (int o = 0; o < AMYX_DSP_NUM_OUT; o++, at += io.n)
            if (memcmp(outs.data() + at, io.out[o], io.n * sizeof(float)) != 0)
                s.part_out_writes++;
    }
    p->process_mix(s.mem, &io, sp, done, k);
    if (time_parts) {
        double mix = std::chrono::duration<double, std::nano>(now() - t1).count() +
                     std::chrono::duration<double, std::nano>(t1 - t0).count() - tsum;   // num_parts + mix
        s.part_ns += tsum;
        s.mix_ns += mix;
        s.part_max_ns = tmax > s.part_max_ns ? tmax : s.part_max_ns;
        s.last_part_ns = tmax;
        s.last_mix_ns = mix;
    }
    s.split_blocks++;
    s.parts_max = k > s.parts_max ? k : s.parts_max;
    if (check_outputs)   // the guard floats after every channel
        for (uint32_t v = 0; v < p->max_parts; v++)
            for (uint32_t c = 0; c < p->part_channels; c++) {
                const float *g = base + ((size_t)v * p->part_channels + c) * s.part_stride + s.part_frames;
                for (uint32_t i = 0; i < kCanary; i++)
                    if (memcmp(&g[i], &kCanaryValue, sizeof(float)) != 0) {
                        s.canary_hits++;
                        float *w = const_cast<float *>(g);
                        for (uint32_t j = 0; j < kCanary; j++)
                            w[j] = kCanaryValue;
                        break;
                    }
            }
}

void SlotHost::process(const float *const in[AMYX_DSP_NUM_IN], float *const out[AMYX_DSP_NUM_OUT], size_t frames)
{
    const float *ip[AMYX_DSP_NUM_IN];
    float *op[AMYX_DSP_NUM_OUT];
    for (size_t pos = 0; pos < frames; pos += block_) {
        uint32_t n = (uint32_t)(frames - pos < block_ ? frames - pos : block_);
        for (int i = 0; i < AMYX_DSP_NUM_IN; i++)
            ip[i] = in && in[i] ? in[i] + pos : nullptr;
        for (int o = 0; o < AMYX_DSP_NUM_OUT; o++)
            op[o] = out && out[o] ? out[o] + pos : nullptr;
        process_block(ip, op, n);
    }
}

} // namespace amyx_dsp
