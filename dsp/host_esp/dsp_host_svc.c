// dsp_host_svc.c -- API v10 host services on the board (amyx_dsp_host_t): no files (no SD card:
// file_size / read_file / list_dir fail), shared read-only blocks in PSRAM (refcounted per key,
// filled once by the first caller, outside the lock), a status line per slot (D S status=,
// the log). Called from the control task (init_ex) and the dsp_bg task (background()).
#include <string.h>
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "dsp_host_svc.h"

static const char *TAG = "dsp_svc";

typedef struct {
    char key[AMYX_DSP_KEY_MAX];
    size_t size;
    void *mem;
    uint16_t refs;
    uint8_t used, filling;
} shared_t;

static shared_t shared[DSP_SHARED_MAX];
static SemaphoreHandle_t mu;
static StaticSemaphore_t mu_buf;

static void lock(void) { xSemaphoreTake(mu, portMAX_DELAY); }
static void unlock(void) { xSemaphoreGive(mu); }

static int64_t svc_file_size(void *c, const char *p) { (void)c; (void)p; return -1; }
static int64_t svc_read_file(void *c, const char *p, void *d, uint64_t o, size_t n) { (void)c; (void)p; (void)d; (void)o; (void)n; return -1; }
static int svc_list_dir(void *c, const char *d, void (*cb)(void *, const char *, int64_t), void *x) { (void)c; (void)d; (void)cb; (void)x; return -1; }

static int find_locked(const char *key) {
    for (int i = 0; i < DSP_SHARED_MAX; i++)
        if (shared[i].used && !strcmp(shared[i].key, key)) return i;
    return -1;
}

static void drop_locked(int e, unsigned n) {
    shared_t *x = &shared[e];
    x->refs = x->refs > n ? (uint16_t)(x->refs - n) : 0;
    if (!x->refs && !x->filling) {
        heap_caps_free(x->mem);
        memset(x, 0, sizeof *x);
    }
}

static const void *svc_shared_get(void *ctx, const char *key, size_t size, int (*fill)(void *, void *), void *fill_ctx) {
    dsp_hsvc_t *h = (dsp_hsvc_t *)ctx;
    if (!key || !*key || strlen(key) >= AMYX_DSP_KEY_MAX || !size) return NULL;
    int e;
    for (;;) {
        lock();
        e = find_locked(key);
        if (e < 0 || !shared[e].filling) break;
        unlock();
        vTaskDelay(1);   // another task is filling it
    }
    if (e >= 0) {   // (locked)
        const void *r = NULL;
        if (shared[e].size == size && h->refs[e] < 0xFFFF) {
            shared[e].refs++;
            h->refs[e]++;
            r = shared[e].mem;
        }
        unlock();
        return r;
    }
    for (e = 0; e < DSP_SHARED_MAX && shared[e].used; e++) {
    }
    if (e == DSP_SHARED_MAX) {
        unlock();
        ESP_LOGW(TAG, "shared_get %s: table full (%d keys)", key, DSP_SHARED_MAX);
        return NULL;
    }
    void *mem = heap_caps_aligned_calloc(16, 1, size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!mem) {
        unlock();
        ESP_LOGW(TAG, "shared_get %s: no %u bytes of PSRAM", key, (unsigned)size);
        return NULL;
    }
    shared_t *x = &shared[e];
    strcpy(x->key, key);
    x->size = size;
    x->mem = mem;
    x->used = 1;
    x->filling = 1;
    x->refs = 0;
    unlock();
    int ok = !fill || fill(mem, fill_ctx) == 0;
    lock();
    x->filling = 0;
    const void *r = NULL;
    if (ok) {
        x->refs = 1;
        h->refs[e]++;
        r = mem;
    } else {
        heap_caps_free(mem);
        memset(x, 0, sizeof *x);
    }
    unlock();
    return r;
}

static void svc_shared_put(void *ctx, const char *key) {
    dsp_hsvc_t *h = (dsp_hsvc_t *)ctx;
    if (!key) return;
    lock();
    int e = find_locked(key);
    if (e >= 0 && h->refs[e]) {
        h->refs[e]--;
        drop_locked(e, 1);
    }
    unlock();
}

static void svc_status(void *ctx, const char *text) {
    dsp_hsvc_t *h = (dsp_hsvc_t *)ctx;
    char t[AMYX_DSP_STATUS_MAX];
    size_t k = 0;
    for (const char *c = text ? text : ""; *c && k < sizeof(t) - 1; c++)   // the board's text protocol
        t[k++] = (*c == ';' || *c == '=' || *c == ',' || *c == '"' || *c == '\n' || *c == '\r') ? ' ' : *c;
    t[k] = 0;
    lock();
    memcpy(h->status, t, sizeof t);
    unlock();
    if (*t) ESP_LOGI(TAG, "slot %d: %s", h->slot, t);
}

void dsp_svc_init(void) {
    if (!mu) mu = xSemaphoreCreateMutexStatic(&mu_buf);
}

const amyx_dsp_host_t *dsp_svc_open(dsp_hsvc_t *h, int slot) {
    dsp_svc_release(h);
    h->slot = slot;
    h->status[0] = 0;
    h->t.size = (uint32_t)sizeof h->t;
    h->t.ctx = h;
    h->t.file_size = svc_file_size;
    h->t.read_file = svc_read_file;
    h->t.list_dir = svc_list_dir;
    h->t.shared_get = svc_shared_get;
    h->t.shared_put = svc_shared_put;
    h->t.status = svc_status;
    return &h->t;
}

void dsp_svc_release(dsp_hsvc_t *h) {
    if (!mu) return;
    lock();
    for (int e = 0; e < DSP_SHARED_MAX; e++)
        if (h->refs[e]) {
            drop_locked(e, h->refs[e]);
            h->refs[e] = 0;
        }
    h->status[0] = 0;
    unlock();
}

void dsp_svc_status(dsp_hsvc_t *h, char *out, size_t len) {
    if (!mu || !len) {
        if (len) out[0] = 0;
        return;
    }
    lock();
    strncpy(out, h->status, len - 1);
    out[len - 1] = 0;
    unlock();
}

unsigned dsp_svc_shared(size_t *bytes) {
    unsigned n = 0;
    size_t b = 0;
    if (mu) {
        lock();
        for (int e = 0; e < DSP_SHARED_MAX; e++)
            if (shared[e].used) {
                n++;
                b += shared[e].size;
            }
        unlock();
    }
    if (bytes) *bytes = b;
    return n;
}
