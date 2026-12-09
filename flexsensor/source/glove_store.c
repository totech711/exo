#include "glove_store.h"

#include <string.h>

#define WORDS (GLOVE_STORE_PAGE / 4U)
#define MAGIC 0x31414347UL      /* "GCA1"; erased flash reads 0, so a page with it is a record */

/* A record: one page. */
typedef struct {
    uint32_t magic;
    uint32_t kind;
    uint32_t count;
    uint32_t values[GLOVE_STORE_VALUES];        /* the floats' bits */
    char name[GLOVE_STORE_NAME];                /* the built-in calibration when stored */
    char from[GLOVE_STORE_FROM];
    uint32_t spare[WORDS - 3U - GLOVE_STORE_VALUES - (GLOVE_STORE_NAME + GLOVE_STORE_FROM) / 4U - 1U];
    uint32_t check;                             /* of the words before it; never 0 */
} record_t;
typedef char record_is_a_page[sizeof(record_t) == GLOVE_STORE_PAGE ? 1 : -1];

static const glove_flash_t *flash;
static unsigned pages;
static unsigned next;                   /* the first page after the last one used */
static int latest[3];                   /* the newest record of each kind (1, 2), or -1 */
static uint32_t page_words[WORDS], new_words[WORDS], kept_words[WORDS];

static uint32_t check_of(const uint32_t w[WORDS])
{
    uint32_t h = 2166136261UL;          /* FNV-1a */
    for (unsigned i = 0; i + 1U < WORDS; i++) {
        h ^= w[i];
        h *= 16777619UL;
    }
    return h != 0U ? h : 1U;
}

static void read_page(unsigned p, uint32_t w[WORDS])
{
    const volatile uint32_t *at = (const volatile uint32_t *)(const volatile void *)(flash->base + p * GLOVE_STORE_PAGE);
    for (unsigned i = 0; i < WORDS; i++) { w[i] = at[i]; }
}

static bool empty(const uint32_t w[WORDS])
{
    for (unsigned i = 0; i < WORDS; i++) {
        if (w[i] != 0U) { return false; }
    }
    return true;
}

static bool known_kind(unsigned kind) { return kind == GLOVE_STORE_FINGERS || kind == GLOVE_STORE_IMU; }

static bool valid(const uint32_t w[WORDS], record_t *r)
{
    memcpy(r, w, sizeof(*r));
    return r->magic == MAGIC && known_kind(r->kind) && r->count <= GLOVE_STORE_VALUES && r->check == check_of(w) &&
           memchr(r->name, '\0', sizeof(r->name)) != NULL && memchr(r->from, '\0', sizeof(r->from)) != NULL;
}

/* text, cut to fit size with its end. */
static void copy_text(char *to, unsigned size, const char *text)
{
    if (size == 0U) { return; }
    size_t n = text != NULL ? strlen(text) : 0U;
    if (n > size - 1U) { n = size - 1U; }
    if (n > 0U) { memcpy(to, text, n); }
    to[n] = '\0';
}

void glove_store_init(const glove_flash_t *f)
{
    flash = f;
    pages = next = 0;
    latest[0] = latest[1] = latest[2] = -1;
    if (flash == NULL) { return; }
    pages = flash->size / GLOVE_STORE_PAGE;
    for (unsigned p = 0; p < pages; p++) {
        record_t r;
        read_page(p, page_words);
        if (empty(page_words)) { continue; }
        next = p + 1U;
        if (valid(page_words, &r)) { latest[r.kind] = (int)p; }
    }
}

bool glove_store_get(glove_store_kind_t kind, const char *built_in, float values[], unsigned count,
                     char *from, unsigned from_size)
{
    if (flash == NULL || !known_kind(kind) || latest[kind] < 0) { return false; }
    record_t r;
    char name[GLOVE_STORE_NAME];
    read_page((unsigned)latest[kind], page_words);
    copy_text(name, sizeof(name), built_in);
    if (!valid(page_words, &r) || r.count != count || strcmp(r.name, name) != 0) { return false; }
    memcpy(values, r.values, count * sizeof(float));
    if (from != NULL) { copy_text(from, from_size, r.from); }
    return true;
}

/* Writes w in the next empty page; true once it reads back right. */
static bool append(const uint32_t w[WORDS], int *page)
{
    while (next < pages) {
        const unsigned p = next++;
        read_page(p, page_words);
        if (!empty(page_words)) { continue; }
        if (flash->program(p * GLOVE_STORE_PAGE, w)) {
            read_page(p, page_words);
            if (memcmp(page_words, w, sizeof(page_words)) == 0) {
                *page = (int)p;
                return true;
            }
        }
    }
    return false;
}

/* Erases the sector, keeping the newest record of the other kind. */
static bool erase_keeping(glove_store_kind_t replacing)
{
    const glove_store_kind_t other = replacing == GLOVE_STORE_FINGERS ? GLOVE_STORE_IMU : GLOVE_STORE_FINGERS;
    const bool keep = latest[other] >= 0;
    if (keep) { read_page((unsigned)latest[other], kept_words); }
    if (!flash->erase()) { return false; }
    next = 0;
    latest[1] = latest[2] = -1;
    if (keep) { (void)append(kept_words, &latest[other]); }
    return true;
}

bool glove_store_put(glove_store_kind_t kind, const char *built_in, const float values[], unsigned count,
                     const char *from)
{
    if (flash == NULL || !known_kind(kind) || count > GLOVE_STORE_VALUES) { return false; }
    record_t r;
    memset(&r, 0, sizeof(r));
    r.magic = MAGIC;
    r.kind = kind;
    r.count = count;
    memcpy(r.values, values, count * sizeof(float));
    copy_text(r.name, sizeof(r.name), built_in);
    copy_text(r.from, sizeof(r.from), from);
    memcpy(new_words, &r, sizeof(r));
    new_words[WORDS - 1U] = check_of(new_words);

    if (latest[kind] >= 0) {
        read_page((unsigned)latest[kind], page_words);
        if (memcmp(page_words, new_words, sizeof(new_words)) == 0) { return true; }
    }
    if (append(new_words, &latest[kind])) { return true; }
    return erase_keeping(kind) && append(new_words, &latest[kind]);
}

bool glove_store_full(void) { return flash != NULL && next >= pages; }
