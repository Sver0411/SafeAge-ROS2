// Test-only system allocator interception for the single benchmark thread.
// The control library never links against this instrumentation.
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#ifdef __APPLE__
#include <malloc/malloc.h>
#include <unistd.h>
#elif defined(__linux__)
#include <features.h>
#endif

namespace {
thread_local bool active = false;
thread_local uint64_t calls = 0, requested = 0;
void count(size_t size) {
    if (active) { ++calls; requested += size; }
}
}
extern "C" void sa_probe_begin() { calls = requested = 0; active = true; }
extern "C" void sa_probe_end(uint64_t *count_out, uint64_t *bytes_out) {
    active = false; *count_out = calls; *bytes_out = requested;
}

#ifdef __APPLE__
// dyld arranges references from this image to point to the original functions.
#define HOOK(replacement, original) \
    __attribute__((used, section("__DATA,__interpose"))) \
    static const struct { decltype(&replacement) replacement_fn; decltype(&original) original_fn; } \
    hook_##original = { &replacement, &original }
static void *h_malloc(size_t s) { count(s); return std::malloc(s); }
static void *h_calloc(size_t n, size_t s) { count(n * s); return std::calloc(n, s); }
static void *h_realloc(void *p, size_t s) { count(s); return std::realloc(p, s); }
static void *h_aligned(size_t a, size_t s) { count(s); return std::aligned_alloc(a, s); }
static int h_posix(void **p, size_t a, size_t s) { count(s); return posix_memalign(p, a, s); }
static void *h_valloc(size_t s) { count(s); return valloc(s); }
static void *h_zone(malloc_zone_t *z, size_t s) { count(s); return malloc_zone_malloc(z, s); }
static void *h_zone_c(malloc_zone_t *z, size_t n, size_t s) { count(n * s); return malloc_zone_calloc(z, n, s); }
static void *h_zone_r(malloc_zone_t *z, void *p, size_t s) { count(s); return malloc_zone_realloc(z, p, s); }
static void *h_zone_a(malloc_zone_t *z, size_t a, size_t s) { count(s); return malloc_zone_memalign(z, a, s); }
HOOK(h_malloc, malloc); HOOK(h_calloc, calloc); HOOK(h_realloc, realloc);
HOOK(h_aligned, aligned_alloc); HOOK(h_posix, posix_memalign); HOOK(h_valloc, valloc);
HOOK(h_zone, malloc_zone_malloc); HOOK(h_zone_c, malloc_zone_calloc);
HOOK(h_zone_r, malloc_zone_realloc); HOOK(h_zone_a, malloc_zone_memalign);
#elif defined(__GLIBC__)
extern "C" {
void *__libc_malloc(size_t);
void *__libc_calloc(size_t, size_t);
void *__libc_realloc(void *, size_t);
void *__libc_memalign(size_t, size_t);
void *malloc(size_t s) noexcept { count(s); return __libc_malloc(s); }
void *calloc(size_t n, size_t s) noexcept { count(n * s); return __libc_calloc(n, s); }
void *realloc(void *p, size_t s) noexcept { count(s); return __libc_realloc(p, s); }
void *aligned_alloc(size_t a, size_t s) noexcept { count(s); return __libc_memalign(a, s); }
void *memalign(size_t a, size_t s) noexcept { count(s); return __libc_memalign(a, s); }
int posix_memalign(void **p, size_t a, size_t s) noexcept {
    if (a < sizeof(void *) || (a & (a - 1))) return 22;
    count(s);
    void *v = __libc_memalign(a, s);
    if (!v) return 12;
    *p = v;
    return 0;
}
}
#else
#error "The benchmark heap probe requires macOS dyld or Linux glibc."
#endif
