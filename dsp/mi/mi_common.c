/* mi_common.c -- shared bits of the MI-based plugins (compiled once). SPDX-License-Identifier: MIT
 * The per-instance prefix step (logue/tools/logue_prefix.py) redirects atexit/__cxa_atexit of
 * the instance code to these no-ops (static destructors are never registered). Weak: the logue
 * adapter defines the same. */
__attribute__((weak)) int amyx_logue_no_atexit(void (*fn)(void)) { (void)fn; return 0; }
__attribute__((weak)) int amyx_logue_no_cxa_atexit(void (*fn)(void *), void *arg, void *dso)
{
    (void)fn; (void)arg; (void)dso;
    return 0;
}
