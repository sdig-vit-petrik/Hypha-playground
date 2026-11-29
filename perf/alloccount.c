// alloccount: a DYLD_INSERT_LIBRARIES interposer that counts heap allocations by call site.
//
// Every malloc/calloc/realloc/posix_memalign/aligned_alloc/malloc_zone_malloc walks the frame pointer
// chain, skips frames in /usr/lib (libsystem_malloc, libc++, ...), and counts the next DEPTH return
// addresses as one key. A thread writes the cumulative table every ALLOC_SNAP_S seconds (default 10) to
// $ALLOC_DIR/<prog>.<pid>.<n>.txt, so the difference of two snapshots is the steady-state rate.
//
// Built by perf/tool.sh alloccount; perf/allocations.sh runs a system with it and reports.
#include <dlfcn.h>
#include <mach-o/dyld.h>
#include <mach-o/getsect.h>
#include <malloc/malloc.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#define DEPTH 8
#define TABLE_BITS 16
#define TABLE_SIZE (1u << TABLE_BITS)
#define MAX_IMAGES 1024

typedef struct {
  _Atomic uint64_t key;  // 0: empty
  uintptr_t frames[DEPTH];
  _Atomic uint64_t count;
  _Atomic uint64_t bytes;
} entry_t;

typedef struct {
  uintptr_t start, end, base;
  int system;
  const char *path;
} image_t;

static entry_t table[TABLE_SIZE];
static image_t images[MAX_IMAGES];
static _Atomic int image_count;
static _Atomic uint64_t total_count, total_bytes, dropped;
static __thread int guard;

static void add_image(const struct mach_header *mh, intptr_t slide) {
  int n = atomic_load(&image_count);
  if (n >= MAX_IMAGES) return;
  Dl_info info;
  if (!dladdr(mh, &info) || !info.dli_fname) return;
  unsigned long size = 0;
  uint8_t *text = getsegmentdata((const struct mach_header_64 *)mh, "__TEXT", &size);
  if (!text) return;
  (void)slide;
  image_t im = {(uintptr_t)text, (uintptr_t)text + size, (uintptr_t)mh,
                strncmp(info.dli_fname, "/usr/lib/", 9) == 0 || strncmp(info.dli_fname, "/System/", 8) == 0,
                info.dli_fname};
  images[n] = im;
  atomic_store(&image_count, n + 1);
}

static const image_t *find_image(uintptr_t pc) {
  int n = atomic_load(&image_count);
  for (int i = 0; i < n; i++)
    if (pc >= images[i].start && pc < images[i].end) return &images[i];
  return NULL;
}

static void record(size_t bytes) {
  if (guard) return;
  guard = 1;
  atomic_fetch_add_explicit(&total_count, 1, memory_order_relaxed);
  atomic_fetch_add_explicit(&total_bytes, bytes, memory_order_relaxed);
  uintptr_t frames[DEPTH] = {0};
  int got = 0;
  uintptr_t *fp = (uintptr_t *)__builtin_frame_address(0);
  for (int walked = 0; fp && walked < 64 && got < DEPTH; walked++) {
    uintptr_t pc = fp[1];
    uintptr_t *next = (uintptr_t *)fp[0];
    if (!pc) break;
    const image_t *im = find_image(pc);
    if (im && !(got == 0 && im->system)) frames[got++] = pc;
    else if (!im && got > 0) frames[got++] = pc;
    if (next <= fp) break;
    fp = next;
  }
  uint64_t h = 1469598103934665603ull;
  for (int i = 0; i < DEPTH; i++) h = (h ^ frames[i]) * 1099511628211ull;
  if (!h) h = 1;
  for (uint32_t i = 0, slot = (uint32_t)(h >> (64 - TABLE_BITS)); i < 256; i++, slot = (slot + 1) & (TABLE_SIZE - 1)) {
    entry_t *e = &table[slot];
    uint64_t k = atomic_load_explicit(&e->key, memory_order_acquire);
    if (k == 0) {
      uint64_t zero = 0;
      if (atomic_compare_exchange_strong(&e->key, &zero, UINT64_MAX)) {
        memcpy(e->frames, frames, sizeof frames);
        atomic_store_explicit(&e->key, h, memory_order_release);
        k = h;
      } else {
        k = zero;
      }
    }
    while (k == UINT64_MAX) k = atomic_load_explicit(&e->key, memory_order_acquire);
    if (k == h) {
      atomic_fetch_add_explicit(&e->count, 1, memory_order_relaxed);
      atomic_fetch_add_explicit(&e->bytes, bytes, memory_order_relaxed);
      guard = 0;
      return;
    }
  }
  atomic_fetch_add_explicit(&dropped, 1, memory_order_relaxed);
  guard = 0;
}

static void dump(int n) {
  const char *dir = getenv("ALLOC_DIR");
  if (!dir) dir = "/tmp";
  char path[1024];
  snprintf(path, sizeof path, "%s/%s.%d.%03d.txt", dir, getprogname(), getpid(), n);
  FILE *f = fopen(path, "w");
  if (!f) return;
  fprintf(f, "total %llu %llu dropped %llu\n", (unsigned long long)total_count, (unsigned long long)total_bytes,
          (unsigned long long)dropped);
  int ni = atomic_load(&image_count);
  for (int i = 0; i < ni; i++) fprintf(f, "image %d 0x%lx %s\n", i, (unsigned long)images[i].base, images[i].path);
  for (uint32_t s = 0; s < TABLE_SIZE; s++) {
    entry_t *e = &table[s];
    uint64_t k = atomic_load(&e->key);
    if (k == 0 || k == UINT64_MAX) continue;
    fprintf(f, "site %llu %llu", (unsigned long long)e->count, (unsigned long long)e->bytes);
    for (int d = 0; d < DEPTH && e->frames[d]; d++) {
      const image_t *im = find_image(e->frames[d]);
      fprintf(f, " %d:0x%lx", im ? (int)(im - images) : -1, (unsigned long)e->frames[d]);
    }
    fputc('\n', f);
  }
  fclose(f);
}

static void *snapshots(void *arg) {
  (void)arg;
  guard = 1;
  const char *s = getenv("ALLOC_SNAP_S");
  unsigned period = s ? (unsigned)atoi(s) : 10;
  for (int n = 0;; n++) {
    sleep(period);
    dump(n);
  }
  return NULL;
}


__attribute__((constructor)) static void init(void) {
  guard = 1;
  _dyld_register_func_for_add_image(add_image);
  pthread_t t;
  pthread_create(&t, NULL, snapshots, NULL);
  pthread_detach(t);
  guard = 0;
}

static void *my_malloc(size_t n) { record(n); return malloc(n); }
static void *my_calloc(size_t c, size_t n) { record(c * n); return calloc(c, n); }
static void *my_realloc(void *p, size_t n) { record(n); return realloc(p, n); }
static int my_posix_memalign(void **p, size_t a, size_t n) { record(n); return posix_memalign(p, a, n); }
static void *my_aligned_alloc(size_t a, size_t n) { record(n); return aligned_alloc(a, n); }
static void *my_zone_malloc(malloc_zone_t *z, size_t n) { record(n); return malloc_zone_malloc(z, n); }

#define INTERPOSE(replacement, original)                                                         \
  __attribute__((used)) static struct {                                                          \
    const void *r;                                                                               \
    const void *o;                                                                               \
  } interpose_##original __attribute__((section("__DATA,__interpose"))) = {(const void *)replacement, \
                                                                             (const void *)original}
INTERPOSE(my_malloc, malloc);
INTERPOSE(my_calloc, calloc);
INTERPOSE(my_realloc, realloc);
INTERPOSE(my_posix_memalign, posix_memalign);
INTERPOSE(my_aligned_alloc, aligned_alloc);
INTERPOSE(my_zone_malloc, malloc_zone_malloc);
