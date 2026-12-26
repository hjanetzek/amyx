// amyx_host_svc.c -- see amyx_host_svc.h. SPDX-License-Identifier: MIT
#define _POSIX_C_SOURCE 200809L
#include "amyx_host_svc.h"

#include <dirent.h>
#include <errno.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

typedef struct shared {
    struct shared *next;
    char key[AMYX_DSP_KEY_MAX];
    size_t size;
    void *mem;
    unsigned refs;
    int filling;   // the first caller's fill is running (outside the lock)
} shared_t;

struct amyx_hsvc_ref {
    shared_t *e;
    unsigned n;
};

static pthread_mutex_t g_mu = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t g_cv = PTHREAD_COND_INITIALIZER;
static shared_t *g_shared;
static atomic_ulong g_violations;
static _Thread_local int t_audio;

void amyx_hsvc_audio_enter(void) { t_audio++; }
void amyx_hsvc_audio_leave(void)
{
    if (t_audio > 0)
        t_audio--;
}
unsigned long amyx_hsvc_violations(void) { return atomic_load(&g_violations); }

static int on_audio(const amyx_hsvc_t *h, const char *what)
{
    if (!t_audio)
        return 0;
    if (atomic_fetch_add(&g_violations, 1) < 8)
        fprintf(stderr, "[%s] error: host service %s() called from the audio side (init_ex/background only)\n",
                h->label, what);
    return 1;
}

// root + "/" + a checked relative path; 0 on success
static int full_path(const amyx_hsvc_t *h, const char *rel, int allow_empty, char *out, size_t len)
{
    if (!rel || (!*rel && !allow_empty) || rel[0] == '/' || strlen(rel) > 512)
        return -1;
    for (const char *c = rel; *c;) {   // no ".." component
        const char *e = strchr(c, '/');
        size_t n = e ? (size_t)(e - c) : strlen(c);
        if (n == 2 && c[0] == '.' && c[1] == '.')
            return -1;
        c += n + (e ? 1 : 0);
    }
    int k = snprintf(out, len, "%s%s%s", h->root, *rel ? "/" : "", rel);
    return k < 0 || (size_t)k >= len ? -1 : 0;
}

static int64_t svc_file_size(void *ctx, const char *path)
{
    amyx_hsvc_t *h = (amyx_hsvc_t *)ctx;
    char p[AMYX_HSVC_ROOT_MAX + 600];
    struct stat st;
    if (on_audio(h, "file_size") || full_path(h, path, 0, p, sizeof p) || stat(p, &st) || !S_ISREG(st.st_mode))
        return -1;
    return (int64_t)st.st_size;
}

// fewer than n only at the end of the file (loops over short reads), 0 at/after the end, -1 errors
static int64_t svc_read_file(void *ctx, const char *path, void *dst, uint64_t offset, size_t n)
{
    amyx_hsvc_t *h = (amyx_hsvc_t *)ctx;
    char p[AMYX_HSVC_ROOT_MAX + 600];
    if (on_audio(h, "read_file") || full_path(h, path, 0, p, sizeof p) || (!dst && n))
        return -1;
    FILE *f = fopen(p, "rb");
    if (!f)
        return -1;
    struct stat st;
    if (fstat(fileno(f), &st) || !S_ISREG(st.st_mode)) {
        fclose(f);
        return -1;
    }
    if (offset >= (uint64_t)st.st_size) {
        fclose(f);
        return 0;
    }
    if (fseeko(f, (off_t)offset, SEEK_SET)) {
        fclose(f);
        return -1;
    }
    size_t got = 0;
    while (got < n) {
        size_t r = fread((char *)dst + got, 1, n - got, f);
        if (!r) {
            if (ferror(f)) {
                fclose(f);
                return -1;
            }
            break;   // the end of the file
        }
        got += r;
    }
    fclose(f);
    return (int64_t)got;
}

static int svc_list_dir(void *ctx, const char *dir, void (*cb)(void *, const char *, int64_t), void *cb_ctx)
{
    amyx_hsvc_t *h = (amyx_hsvc_t *)ctx;
    char p[AMYX_HSVC_ROOT_MAX + 600], q[AMYX_HSVC_ROOT_MAX + 900];
    if (on_audio(h, "list_dir") || full_path(h, dir ? dir : "", 1, p, sizeof p))
        return -1;
    DIR *d = opendir(p);
    if (!d)
        return -1;
    int count = 0;
    struct dirent *e;
    while ((e = readdir(d))) {
        if (!strcmp(e->d_name, ".") || !strcmp(e->d_name, ".."))
            continue;
        struct stat st;
        snprintf(q, sizeof q, "%s/%s", p, e->d_name);
        if (stat(q, &st))
            continue;
        if (!S_ISREG(st.st_mode) && !S_ISDIR(st.st_mode))
            continue;
        count++;
        if (cb)
            cb(cb_ctx, e->d_name, S_ISDIR(st.st_mode) ? -1 : (int64_t)st.st_size);
    }
    closedir(d);
    return count;
}

static shared_t *find_locked(const char *key)
{
    for (shared_t *e = g_shared; e; e = e->next)
        if (!strcmp(e->key, key))
            return e;
    return NULL;
}

static void unlink_free_locked(shared_t *x)
{
    for (shared_t **pp = &g_shared; *pp; pp = &(*pp)->next)
        if (*pp == x) {
            *pp = x->next;
            break;
        }
    free(x->mem);
    free(x);
}

static int add_ref_locked(amyx_hsvc_t *h, shared_t *e)
{
    for (unsigned i = 0; i < h->nrefs; i++)
        if (h->refs[i].e == e) {
            h->refs[i].n++;
            return 0;
        }
    if (h->nrefs == h->caprefs) {
        unsigned c = h->caprefs ? h->caprefs * 2 : 4;
        struct amyx_hsvc_ref *r = (struct amyx_hsvc_ref *)realloc(h->refs, c * sizeof *r);
        if (!r)
            return -1;
        h->refs = r;
        h->caprefs = c;
    }
    h->refs[h->nrefs].e = e;
    h->refs[h->nrefs].n = 1;
    h->nrefs++;
    return 0;
}

static const void *svc_shared_get(void *ctx, const char *key, size_t size, int (*fill)(void *, void *), void *fill_ctx)
{
    amyx_hsvc_t *h = (amyx_hsvc_t *)ctx;
    if (on_audio(h, "shared_get") || !key || !*key || strlen(key) >= AMYX_DSP_KEY_MAX || !size)
        return NULL;
    pthread_mutex_lock(&g_mu);
    shared_t *e;
    for (;;) {
        e = find_locked(key);
        if (!e || !e->filling)
            break;
        pthread_cond_wait(&g_cv, &g_mu);   // another caller is filling it
    }
    if (e) {
        const void *r = NULL;
        if (e->size == size && add_ref_locked(h, e) == 0) {
            e->refs++;
            r = e->mem;
        }
        pthread_mutex_unlock(&g_mu);
        return r;
    }
    e = (shared_t *)calloc(1, sizeof *e);
    void *mem = NULL;
    if (!e || posix_memalign(&mem, 16, (size + 15) & ~(size_t)15)) {
        free(e);
        pthread_mutex_unlock(&g_mu);
        return NULL;
    }
    memset(mem, 0, size);
    strcpy(e->key, key);
    e->size = size;
    e->mem = mem;
    e->filling = 1;
    e->next = g_shared;
    g_shared = e;
    pthread_mutex_unlock(&g_mu);
    int ok = !fill || fill(mem, fill_ctx) == 0;
    pthread_mutex_lock(&g_mu);
    e->filling = 0;
    const void *r = NULL;
    if (ok && add_ref_locked(h, e) == 0) {
        e->refs = 1;
        r = mem;
    } else {
        unlink_free_locked(e);
    }
    pthread_cond_broadcast(&g_cv);
    pthread_mutex_unlock(&g_mu);
    return r;
}

static void drop_locked(shared_t *e, unsigned n)
{
    e->refs = e->refs > n ? e->refs - n : 0;
    if (!e->refs)
        unlink_free_locked(e);
}

static void svc_shared_put(void *ctx, const char *key)
{
    amyx_hsvc_t *h = (amyx_hsvc_t *)ctx;
    if (on_audio(h, "shared_put") || !key)
        return;
    pthread_mutex_lock(&g_mu);
    for (unsigned i = 0; i < h->nrefs; i++)
        if (!strcmp(h->refs[i].e->key, key)) {
            shared_t *e = h->refs[i].e;
            if (--h->refs[i].n == 0)
                h->refs[i] = h->refs[--h->nrefs];
            drop_locked(e, 1);
            break;
        }
    pthread_mutex_unlock(&g_mu);
}

static void svc_status(void *ctx, const char *text)
{
    amyx_hsvc_t *h = (amyx_hsvc_t *)ctx;
    if (on_audio(h, "status"))
        return;
    char t[AMYX_DSP_STATUS_MAX];
    snprintf(t, sizeof t, "%s", text ? text : "");
    for (char *c = t; *c; c++)   // one line
        if (*c == '\n' || *c == '\r')
            *c = ' ';
    pthread_mutex_lock(&g_mu);
    memcpy(h->status, t, sizeof t);
    h->status_seq++;
    pthread_mutex_unlock(&g_mu);
    if (h->on_status)
        h->on_status(h->user, h->label, t);
    else if (*t)
        fprintf(stderr, "[%s] status: %s\n", h->label, t);
}

void amyx_hsvc_default_root(char *buf, size_t len)
{
    const char *d = getenv("AMYX_DATA_DIR");
    if (d && *d) {
        snprintf(buf, len, "%s", d);
    } else if ((d = getenv("XDG_DATA_HOME")) && *d) {
        snprintf(buf, len, "%s/amyx", d);
    } else {
        const char *home = getenv("HOME");
        snprintf(buf, len, "%s/.local/share/amyx", home && *home ? home : ".");
    }
    size_t n = strlen(buf);
    while (n > 1 && buf[n - 1] == '/')
        buf[--n] = 0;
}

void amyx_hsvc_init(amyx_hsvc_t *h, const char *root, const char *label)
{
    memset(h, 0, sizeof *h);
    if (root && *root) {
        snprintf(h->root, sizeof h->root, "%s", root);
        size_t n = strlen(h->root);
        while (n > 1 && h->root[n - 1] == '/')
            h->root[--n] = 0;
    } else {
        amyx_hsvc_default_root(h->root, sizeof h->root);
    }
    snprintf(h->label, sizeof h->label, "%s", label ? label : "plugin");
    h->table.size = (uint32_t)sizeof h->table;
    h->table.ctx = h;
    h->table.file_size = svc_file_size;
    h->table.read_file = svc_read_file;
    h->table.list_dir = svc_list_dir;
    h->table.shared_get = svc_shared_get;
    h->table.shared_put = svc_shared_put;
    h->table.status = svc_status;
}

void amyx_hsvc_release(amyx_hsvc_t *h)
{
    pthread_mutex_lock(&g_mu);
    for (unsigned i = 0; i < h->nrefs; i++)
        drop_locked(h->refs[i].e, h->refs[i].n);
    pthread_mutex_unlock(&g_mu);
    free(h->refs);
    h->refs = NULL;
    h->nrefs = h->caprefs = 0;
}

unsigned amyx_hsvc_status(amyx_hsvc_t *h, char *buf, size_t len)
{
    pthread_mutex_lock(&g_mu);
    snprintf(buf, len, "%s", h->status);
    unsigned s = h->status_seq;
    pthread_mutex_unlock(&g_mu);
    return s;
}

unsigned amyx_hsvc_shared_count(size_t *bytes)
{
    unsigned n = 0;
    size_t b = 0;
    pthread_mutex_lock(&g_mu);
    for (shared_t *e = g_shared; e; e = e->next) {
        n++;
        b += e->size;
    }
    pthread_mutex_unlock(&g_mu);
    if (bytes)
        *bytes = b;
    return n;
}
