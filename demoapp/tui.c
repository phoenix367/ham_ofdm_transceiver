/* tui.c -- ofdm_console's full-screen mode on ncursesw. See tui.h.
 *
 *   +-------------------------------------------------------------+
 *   | ofdm_console . S1 . socket /tmp/ofdmchan/s1.sock   12:34:56 |  title
 *   | station S1   audio clock 123.4 s   ...                       |  status
 *   | link  rung 9 ...                                            |  (the app's
 *   | ...                                                         |  lines)
 *   |-- events ----------------------------------------- F2 ------|
 *   | 12:34:50 >> frame at rung 9 (1.2 s air time)                |  events and
 *   | 12:34:51 dbg t=12.3 RX ...                                  |  debug
 *   |-- chat --------------------------------- PgUp/PgDn ---------|
 *   | 12:34:40 S1: hello                                          |  chat
 *   | 12:34:52 #2: hi there                                       |
 *   | > typed text_                                               |  input
 *   +-------------------------------------------------------------+
 */
#define _GNU_SOURCE            /* fopencookie, wcwidth */
#define NCURSES_WIDECHAR 1
#include "tui.h"

#ifdef TUI_NONE

int tui_init(const char *n, const char *w, const char *l,
             const char *const *c)
{
    (void)n; (void)w; (void)l; (void)c;
    return -1;
}
int tui_active(void) { return 0; }
void tui_kind(int k) { (void)k; }
int tui_msg(int k, const char *w, const uint8_t *t, int n, int m)
{
    (void)k; (void)w; (void)t; (void)n; (void)m;
    return 0;
}
void tui_msg_state(int id, int m) { (void)id; (void)m; }
void tui_status(const char *const *l, int n) { (void)l; (void)n; }
void tui_input_limit(int b) { (void)b; }
int tui_cols(void) { return 0; }
void tui_poll(void) {}
int tui_line(char *o, int c) { (void)o; (void)c; return 0; }
void tui_shutdown(void) {}

#else

#include <curses.h>
#include <locale.h>
#include <signal.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/types.h>
#include <time.h>
#include <unistd.h>
#include <wchar.h>
#include <wctype.h>

#define CHAT_MAX 4000       /* chat scrollback, lines */
#define EVT_MAX 2000        /* events kept (only the newest are shown) */
#define STATUS_MAX 12
#define STATUS_LEN 600
#define IN_MAX TUI_INPUT_MAX /* input field, characters (and bytes) */
#define IN_ROWS_MAX 10      /* rows the input field grows to */
#define PASTE_MAX 32        /* collapsed pastes in one input */
#define PASTE_CHARS 800     /* a paste longer than this ... */
#define PASTE_LINES 5       /* ... or with more lines than this collapses */
#define PASTE_KEEP (IN_MAX * 4) /* characters of one paste kept */
#define PH0 0xE000          /* paste slot k shows as PH0 + k in the input
                             * (Private Use Area, refused when typed) */
#define H_NL '\x1f'         /* history file: a newline inside an entry */
#define H_PASTE '\x1d'      /* history file: brackets a collapsed paste */
#define HIST_MAX 1000
#define QUEUE_MAX 32        /* entered lines not yet taken by the app */
#define ROW_MAX 400         /* rows one chat line may wrap to */
#define STATUS_LABEL 8      /* a status line's label, in columns */
#define SROW_MAX 16         /* rows one status line may wrap to */
#define EVT_ROW_MAX 3       /* rows one event may wrap to */
#define TAIL_LINES 40       /* chat lines printed after leaving */

/* colour pairs */
enum { P_DIM = 1, P_RX, P_TX, P_ERR, P_WARN, P_TITLE, P_EVT };

/* our own key codes (define_key), far above any ncurses assigns to a
 * terminal's extended keys; the key trie stores them as unsigned short */
enum { K_PASTE_BEGIN = KEY_MAX + 0x1000, K_PASTE_END, K_NEWLINE };

/* a paste collapsed to one character of the input */
typedef struct {
    char *text;          /* UTF-8, newlines as '\n'; NULL = slot free */
    int bytes, chars, lines, id, cut;
} paste_t;

typedef struct {
    int kind;
    char ts[9];          /* "HH:MM:SS", or "" */
    wchar_t *who;        /* chat messages: the speaker; else NULL */
    wchar_t *text;
    int id, mark;        /* a sent message's delivery mark (TUI_MS_*) */
} tline_t;

/* The delivery marks, one character cell each (wcwidth 1 in a UTF-8
 * locale, chosen from blocks every common terminal font covers), and
 * their stand-ins on a terminal that cannot show them. */
static const wchar_t MARK_W[] = { L' ', 0x25F7 /* queued */,
                                  0x2191 /* on the air */,
                                  0x2713 /* delivered */,
                                  0x2717 /* failed */ };
static const char MARK_A[] = " .^+x";
static const char *const MARK_WORD[] = { "", "queued", "transmitting",
                                          "delivered", "failed" };

typedef struct {
    tline_t *v;
    int cap, head, n;    /* head = the oldest */
} ring_t;

/* one output stream (stdout or stderr) being cut into lines */
typedef struct {
    char buf[8192];
    int len;
    int state;           /* 0/1: inside a leading "> " prompt; 2: content */
    int kind;
    int is_err;
} cap_t;

static struct {
    int active;
    char name[64], where[256];
    const char *const *cmds;
    SCREEN *scr;
    FILE *term_out;                 /* the real terminal, for ncurses */
    FILE *orig_out, *orig_err, *cap_out_f, *cap_err_f;
    cap_t cap_out, cap_err;
    int tag;
    FILE *log;
    int utf8;
    ring_t chat, evt;
    char status[STATUS_MAX][STATUS_LEN];
    int status_n;
    int scroll;                     /* chat rows above the bottom */
    int unseen;                     /* lines that arrived while scrolled */
    int chat_w;                     /* the width `scroll` is counted at */
    int evt_mode;                   /* 0 small, 1 large, 2 hidden */
    wchar_t in[IN_MAX + 1];
    int in_len, in_cur;
    int in_top;                     /* first input row shown */
    int want_col, vert;             /* Up/Down keep their column */
    int limit;                      /* a message's bytes; 0 = IN_MAX */
    paste_t paste[PASTE_MAX];
    int paste_id;                   /* the last "#n" given out */
    int pasting;                    /* 1 bracketed, 2 a burst of keys */
    double paste_t;                 /* the last pasted character */
    wchar_t *pbuf;                  /* the paste arriving */
    int pbuf_n, pbuf_cap, pbuf_more; /* more = bytes past PASTE_KEEP */
    char *hist[HIST_MAX];
    int hist_n, hist_pos;
    char *draft;                    /* the input before Up, encoded */
    char hist_path[512];
    char *queue[QUEUE_MAX];
    int q_head, q_n;
    int dirty;
    int msg_id;                     /* the last tui_msg() id given out */
    double last_draw;
    time_t last_clock;
} T;

static volatile sig_atomic_t g_term_sig;

/* ---------------- helpers ---------------- */

static double mono(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + ts.tv_nsec * 1e-9;
}

static void now_ts(char out[9])
{
    time_t t = time(0);
    struct tm tm;
    localtime_r(&t, &tm);
    snprintf(out, 9, "%02d:%02d:%02d", tm.tm_hour, tm.tm_min, tm.tm_sec);
}

/* UTF-8 bytes -> a printable wide string. Text from the PEER reaches the
 * screen through here (messages, file names, broadcast text), so no
 * control character may survive it: a received escape sequence would
 * otherwise drive this terminal. keep_nl lets '\n' through (a message's
 * own line breaks; the chat layout breaks the row there) and drops CR. */
static wchar_t *to_wcs_nl(const char *s, int len, int keep_nl)
{
    wchar_t *w = malloc(((size_t)len * 4 + 1) * sizeof(wchar_t));
    mbstate_t st;
    int i = 0, o = 0;
    if (!w)
        return 0;
    memset(&st, 0, sizeof(st));
    while (i < len) {
        wchar_t c;
        size_t r = mbrtowc(&c, s + i, (size_t)(len - i), &st);
        if (r == (size_t)-1 || r == (size_t)-2) {
            memset(&st, 0, sizeof(st));
            w[o++] = T.utf8 ? 0xFFFD : L'?';
            i++;
            continue;
        }
        if (r == 0)
            r = 1;                  /* an embedded NUL */
        i += (int)r;
        if (keep_nl && (c == L'\n' || c == L'\r')) {
            if (c == L'\n')
                w[o++] = L'\n';
        } else if (c == L'\t') {
            int k;
            for (k = 0; k < 4; k++)
                w[o++] = L' ';
        } else if (c == 0 || iswcntrl((wint_t)c) || wcwidth(c) < 0) {
            w[o++] = L'?';
        } else {
            w[o++] = c;
        }
    }
    w[o] = 0;
    return w;
}

static wchar_t *to_wcs(const char *s, int len)
{
    return to_wcs_nl(s, len, 0);
}

static int cw(wchar_t c)
{
    int k = wcwidth(c);
    return k < 0 ? 1 : k;
}

static int wswidth(const wchar_t *s, int n)
{
    int i, w = 0;
    for (i = 0; i < n && s[i]; i++)
        w += cw(s[i]);
    return w;
}

/* wide -> UTF-8, for the app and the history file */
static void to_utf8(const wchar_t *w, int n, char *out, int cap)
{
    mbstate_t st;
    int i, o = 0;
    memset(&st, 0, sizeof(st));
    for (i = 0; i < n; i++) {
        char b[16];
        size_t r = wcrtomb(b, w[i], &st);
        if (r == (size_t)-1)
            continue;
        if (o + (int)r >= cap)
            break;
        memcpy(out + o, b, r);
        o += (int)r;
    }
    out[o] = 0;
}

static void ring_init(ring_t *r, int cap)
{
    r->v = calloc((size_t)cap, sizeof(tline_t));
    r->cap = r->v ? cap : 0;
    r->head = r->n = 0;
}

static void line_free(tline_t *l)
{
    free(l->who);
    free(l->text);
    memset(l, 0, sizeof(*l));
}

static void ring_push(ring_t *r, const tline_t *l)
{
    if (!r->cap)
        return;
    if (r->n == r->cap) {
        line_free(&r->v[r->head]);
        r->head = (r->head + 1) % r->cap;
        r->n--;
    }
    r->v[(r->head + r->n) % r->cap] = *l;
    r->n++;
}

/* the i-th newest line (0 = the newest) */
static tline_t *ring_newest(ring_t *r, int i)
{
    return &r->v[(r->head + r->n - 1 - i) % r->cap];
}

/* ---------------- chat line layout ----------------
 *
 * A chat line is a prefix -- the time and, for a message, the speaker --
 * then its body, wrapped at spaces where it can be. Continuation rows are
 * indented to the body so a long message reads as one block. */

typedef struct { int start, end; } span_t;

static int prefix_width(const tline_t *l)
{
    int w = (l->ts[0] ? 9 : 0) + (l->mark ? 2 : 0);
    if (l->who)
        w += wswidth(l->who, (int)wcslen(l->who)) + 2;
    return w;
}

/* where a line's continuation rows start */
static int line_indent(const tline_t *l, int width)
{
    int pw = prefix_width(l);
    if (!l->ts[0] && !l->who)
        return 2;                   /* a reply's own text: a small hang */
    return pw <= width / 3 ? pw : 2;
}

static int line_rows(const tline_t *l, int width, span_t *rows, int max)
{
    int pw = prefix_width(l), indent = line_indent(l, width), n = 0, pos = 0;
    int len = (int)wcslen(l->text);
    do {
        int avail = (n == 0 ? width - pw : width - indent), w = 0, end = pos,
            brk = -1, next;
        if (avail < 8)
            avail = 8;
        while (end < len && l->text[end] != L'\n'
               && w + cw(l->text[end]) <= avail) {
            w += cw(l->text[end]);
            if (l->text[end] == L' ')
                brk = end;
            end++;
        }
        if (end < len && l->text[end] == L'\n') {
            next = end + 1;         /* the message's own line break */
        } else {
            if (end < len && brk > pos && brk - pos >= avail / 2)
                end = brk + 1;      /* break after the space */
            next = end;
        }
        if (rows && n < max) {
            rows[n].start = pos;
            rows[n].end = end;
        }
        n++;
        pos = next;
    } while (pos < len && n < max);
    return n;
}

static attr_t kind_attr(int kind)
{
    switch (kind) {
    case TUI_RX:
    case TUI_RXMSG: return COLOR_PAIR(P_RX);
    case TUI_TX:
    case TUI_TXMSG: return COLOR_PAIR(P_TX);
    case TUI_ERR:   return COLOR_PAIR(P_ERR) | A_BOLD;
    case TUI_DEBUG: return COLOR_PAIR(P_DIM);
    case TUI_EVENT: return COLOR_PAIR(P_EVT);
    default:        return A_NORMAL;
    }
}

static void put_wcs(int y, int x, const wchar_t *s, int n, int maxw,
                    attr_t a)
{
    int i, w = 0;
    attron(a);
    move(y, x);
    for (i = 0; i < n && s[i]; i++) {
        int k = cw(s[i]);
        if (w + k > maxw)
            break;
        addnwstr(s + i, 1);
        w += k;
    }
    attroff(a);
}

static void draw_chat_row(int y, const tline_t *l, int r, span_t s, int width)
{
    int x = 0, indent = line_indent(l, width);
    if (r == 0) {
        if (l->ts[0]) {
            attron(COLOR_PAIR(P_DIM));
            mvaddstr(y, 0, l->ts);
            attroff(COLOR_PAIR(P_DIM));
            x = 9;
        }
        if (l->mark > TUI_MS_NONE && l->mark <= TUI_MS_FAILED
            && x + 2 <= width) {
            attr_t a = l->mark == TUI_MS_QUEUED ? COLOR_PAIR(P_DIM)
                     : l->mark == TUI_MS_SENDING ? COLOR_PAIR(P_WARN)
                     : l->mark == TUI_MS_DELIVERED
                         ? COLOR_PAIR(P_RX) | A_BOLD
                         : COLOR_PAIR(P_ERR) | A_BOLD;
            attron(a);
            if (T.utf8)
                mvaddnwstr(y, x, &MARK_W[l->mark], 1);
            else
                mvaddch(y, x, (chtype)(unsigned char)MARK_A[l->mark]);
            attroff(a);
            x += 2;
        }
        if (l->who) {
            int ww = wswidth(l->who, (int)wcslen(l->who));
            put_wcs(y, x, l->who, (int)wcslen(l->who), width - x,
                    kind_attr(l->kind) | A_BOLD);
            x += ww;
            attron(COLOR_PAIR(P_DIM));
            mvaddstr(y, x, ": ");
            attroff(COLOR_PAIR(P_DIM));
            x += 2;
        }
    } else {
        x = indent;
    }
    if (x < width)
        put_wcs(y, x, l->text + s.start, s.end - s.start, width - x,
                kind_attr(l->kind));
}

/* ---------------- adding lines ---------------- */

static void log_line(const tline_t *l)
{
    char b[16384];
    if (!T.log)
        return;
    to_utf8(l->text, (int)wcslen(l->text), b, (int)sizeof(b));
    if (l->who) {
        char w[256];
        to_utf8(l->who, (int)wcslen(l->who), w, (int)sizeof(w));
        fprintf(T.log, "%s %s %s: %s\n", l->ts,
                l->kind == TUI_TXMSG ? (l->mark ? MARK_WORD[l->mark] : ">>")
                                     : "<<", w, b);
    } else {
        fprintf(T.log, "%s%s%s\n", l->ts, l->ts[0] ? " " : "", b);
    }
    fflush(T.log);
}

static void add_line(tline_t *l)
{
    ring_t *r = (l->kind == TUI_EVENT || l->kind == TUI_DEBUG) ? &T.evt
                                                               : &T.chat;
    log_line(l);
    if (r == &T.chat && T.scroll > 0) {
        /* scrolled back: keep the view where the reader left it (rows
         * at the width `scroll` counts in; a resize re-counts them) */
        T.scroll += line_rows(l, T.chat_w > 0 ? T.chat_w
                                 : COLS > 0 ? COLS : 80, 0, ROW_MAX);
        T.unseen++;
    }
    ring_push(r, l);
    T.dirty = 1;
}

/* a captured line: "HH:MM:SS [name] text" becomes time + text (the name
 * is in the title bar); "[name] text" loses the name */
static void add_captured(int kind, const char *s, int len)
{
    tline_t l;
    size_t nl = strlen(T.name);
    memset(&l, 0, sizeof(l));
    l.kind = kind;
    if (len >= 9 && s[2] == ':' && s[5] == ':' && s[8] == ' ') {
        memcpy(l.ts, s, 8);
        s += 9;
        len -= 9;
    }
    if (len >= (int)nl + 3 && s[0] == '[' && !strncmp(s + 1, T.name, nl)
        && s[nl + 1] == ']' && s[nl + 2] == ' ') {
        s += nl + 3;
        len -= (int)nl + 3;
    }
    if (!l.ts[0] && kind != TUI_SYS)
        now_ts(l.ts);
    l.text = to_wcs(s, len);
    if (l.text)
        add_line(&l);
}

/* ---------------- the stdout/stderr capture ---------------- */

static void cap_flush(cap_t *c)
{
    if (c->state == 2 && c->len > 0)
        add_captured(c->kind, c->buf, c->len);
    c->len = 0;
    c->state = 0;
}

static ssize_t cap_write(void *cookie, const char *b, size_t n)
{
    cap_t *c = cookie;
    size_t i;
    for (i = 0; i < n; i++) {
        char ch = b[i];
        if (ch == '\n') {
            cap_flush(c);
            continue;
        }
        if (ch == '\r')
            continue;
        if (c->state < 2) {
            /* the app's "> " prompts: the input line replaces them */
            if (c->state == 0 && ch == '>') {
                c->state = 1;
                continue;
            }
            if (c->state == 1 && ch == ' ') {
                c->state = 0;
                continue;
            }
            c->kind = c->is_err ? TUI_ERR : T.tag;
            if (c->state == 1)
                c->buf[c->len++] = '>';   /* it was not a prompt */
            c->state = 2;
        }
        if (c->len < (int)sizeof(c->buf) - 1)
            c->buf[c->len++] = ch;
    }
    return (ssize_t)n;
}

/* ---------------- input ----------------
 *
 * The input field is a small editor: wide characters, any number of
 * lines (a newline is a character; Ctrl-J, Alt-Enter and "\" Enter type
 * one), wrapped to the screen and growing upward to IN_ROWS_MAX rows.
 * A large PASTE collapses to one character, PH0 + its slot, shown as
 * "[Pasted text #1 +41 lines]": the cursor steps over it, Backspace
 * removes it whole, Enter sends its text in its place. A chat line is
 * held to the station's message size (tui_input_limit). */

static void queue_line(const char *s)
{
    if (T.q_n == QUEUE_MAX)
        return;
    T.queue[(T.q_head + T.q_n) % QUEUE_MAX] = strdup(s);
    T.q_n++;
}

static void note(const char *fmt, ...)
{
    char b[512];
    va_list ap;
    int n;
    va_start(ap, fmt);
    n = vsnprintf(b, sizeof(b), fmt, ap);
    va_end(ap);
    if (n > (int)sizeof(b) - 1)
        n = (int)sizeof(b) - 1;
    add_captured(TUI_ERR, b, n);
}

static int is_ph(wchar_t c)
{
    return c >= PH0 && c < PH0 + PASTE_MAX;
}

/* bytes c costs in a message (a paste: all of its text) */
static int mb_len(wchar_t c)
{
    char b[16];
    mbstate_t st;
    size_t r;
    if (is_ph(c))
        return T.paste[c - PH0].text ? T.paste[c - PH0].bytes : 0;
    memset(&st, 0, sizeof(st));
    r = wcrtomb(b, c, &st);
    return r == (size_t)-1 ? 0 : (int)r;
}

static int in_bytes(void)
{
    int i, n = 0;
    for (i = 0; i < T.in_len; i++)
        n += mb_len(T.in[i]);
    return n;
}

static int in_is_cmd(void)
{
    return T.in_len > 0 && T.in[0] == L'/';
}

/* what the input may hold, in bytes: a message's size unless it is a
 * /command (`first`: the character about to start an empty input) */
static int in_limit(wchar_t first)
{
    wchar_t f = T.in_len ? T.in[0] : first;
    if (f == L'/' || T.limit <= 0 || T.limit > IN_MAX)
        return IN_MAX;
    return T.limit;
}

static int ph_label(wchar_t c, char *b, int cap)
{
    const paste_t *p = &T.paste[c - PH0];
    if (!p->text)
        return snprintf(b, (size_t)cap, "[?]");
    if (p->lines > 1)
        return snprintf(b, (size_t)cap, "[Pasted text #%d +%d lines%s]",
                        p->id, p->lines - 1, p->cut ? ", cut" : "");
    return snprintf(b, (size_t)cap, "[Pasted text #%d, %d chars%s]", p->id,
                    p->chars, p->cut ? ", cut" : "");
}

/* columns a character of the input takes */
static int in_cw(wchar_t c)
{
    char b[96];
    if (c == L'\t')
        return 4;
    if (is_ph(c))
        return ph_label(c, b, (int)sizeof(b));
    return cw(c);
}

static void paste_free_all(void)
{
    int i;
    for (i = 0; i < PASTE_MAX; i++) {
        free(T.paste[i].text);
        T.paste[i].text = 0;
    }
    T.paste_id = 0;
}

/* a free slot, reclaiming those no character of the input names */
static int paste_alloc(void)
{
    int i, k, pass;
    for (pass = 0; pass < 2; pass++) {
        for (i = 0; i < PASTE_MAX; i++)
            if (!T.paste[i].text)
                return i;
        for (i = 0; i < PASTE_MAX; i++) {
            int used = 0;
            for (k = 0; k < T.in_len && !used; k++)
                used = T.in[k] == (wchar_t)(PH0 + i);
            if (!used) {
                free(T.paste[i].text);
                T.paste[i].text = 0;
            }
        }
    }
    return -1;
}

/* w[0..n) as a collapsed paste: its character, or 0 (no slot left) */
static wchar_t paste_new(const wchar_t *w, int n, int cut)
{
    int s = paste_alloc(), i, lines = 1;
    size_t cap = (size_t)n * MB_CUR_MAX + 1;
    char *t;
    if (s < 0 || !(t = malloc(cap)))
        return 0;
    to_utf8(w, n, t, (int)cap);
    for (i = 0; i < n; i++)
        lines += w[i] == L'\n';
    T.paste[s].text = t;
    T.paste[s].bytes = (int)strlen(t);
    T.paste[s].chars = n;
    T.paste[s].lines = lines;
    T.paste[s].cut = cut;
    T.paste[s].id = ++T.paste_id;
    return (wchar_t)(PH0 + s);
}

static void in_put(wchar_t c)
{
    wmemmove(T.in + T.in_cur + 1, T.in + T.in_cur,
             (size_t)(T.in_len - T.in_cur + 1));
    T.in[T.in_cur++] = c;
    T.in_len++;
}

static void in_del(int from, int to)
{
    if (from < 0)
        from = 0;
    if (to > T.in_len)
        to = T.in_len;
    if (to <= from)
        return;
    wmemmove(T.in + from, T.in + to, (size_t)(T.in_len - to + 1));
    T.in_len -= to - from;
    if (T.in_cur >= to)
        T.in_cur -= to - from;
    else if (T.in_cur > from)
        T.in_cur = from;
}

static void in_clear(void)
{
    T.in_len = T.in_cur = T.in_top = 0;
    T.in[0] = 0;
    T.want_col = -1;
    paste_free_all();
}

/* a typed character, if the field and the message size allow it */
static void type_char(wchar_t c)
{
    if (T.in_len >= IN_MAX || in_bytes() + mb_len(c) > in_limit(c)) {
        beep();
        return;
    }
    in_put(c);
}

/* The input as UTF-8 (malloc'd). hist = 0: what is sent -- newlines as
 * they are, every paste expanded. hist = 1: the history file's one-line
 * form -- newlines as H_NL, each paste between H_PASTE marks so a
 * recalled line collapses it again. */
static char *in_encode(const wchar_t *w, int n, int hist)
{
    size_t cap = 1, o = 0;
    int i, k;
    char *s;
    for (i = 0; i < n; i++)
        cap += is_ph(w[i]) ? (size_t)mb_len(w[i]) + 2 : (size_t)MB_CUR_MAX;
    if (!(s = malloc(cap)))
        return 0;
    for (i = 0; i < n; i++) {
        if (is_ph(w[i])) {
            const paste_t *p = &T.paste[w[i] - PH0];
            if (!p->text)
                continue;
            if (hist)
                s[o++] = H_PASTE;
            for (k = 0; k < p->bytes; k++)
                s[o++] = hist && p->text[k] == '\n' ? H_NL : p->text[k];
            if (hist)
                s[o++] = H_PASTE;
        } else if (w[i] == L'\n') {
            s[o++] = hist ? H_NL : '\n';
        } else {
            mbstate_t st;
            size_t r;
            memset(&st, 0, sizeof(st));
            r = wcrtomb(s + o, w[i], &st);
            if (r != (size_t)-1)
                o += r;
        }
    }
    s[o] = 0;
    return s;
}

/* bytes -> characters for the input: H_NL is a newline, a character no
 * input may hold becomes U+FFFD; returns the count (out: n + 1 wide) */
static int dec_chars(const char *s, size_t n, wchar_t *out)
{
    mbstate_t st;
    size_t i = 0;
    int o = 0;
    memset(&st, 0, sizeof(st));
    while (i < n) {
        wchar_t c;
        size_t r;
        if (s[i] == H_NL) {
            out[o++] = L'\n';
            i++;
            continue;
        }
        r = mbrtowc(&c, s + i, n - i, &st);
        if (r == (size_t)-1 || r == (size_t)-2) {
            memset(&st, 0, sizeof(st));
            c = T.utf8 ? 0xFFFD : L'?';
            r = 1;
        } else if (r == 0) {
            r = 1;
        }
        i += r;
        if (c == L'\n' || c == L'\t')
            out[o++] = c;
        else if (!iswcntrl((wint_t)c) && c >= 32)
            out[o++] = is_ph(c) ? (T.utf8 ? 0xFFFD : L'?') : c;
    }
    out[o] = 0;
    return o;
}

/* replace the input by an encoded line (history, the draft) */
static void in_load(const char *s)
{
    size_t len = strlen(s), i = 0;
    in_clear();
    while (i < len && T.in_len < IN_MAX) {
        const char *e = memchr(s + i, H_PASTE, len - i);
        size_t run = e ? (size_t)(e - (s + i)) : len - i;
        wchar_t *w = malloc((run + 1) * sizeof(wchar_t));
        int n, k;
        if (!w)
            break;
        n = dec_chars(s + i, run, w);
        for (k = 0; k < n && T.in_len < IN_MAX; k++)
            T.in[T.in_len++] = w[k];
        free(w);
        i += run;
        if (!e)
            break;
        {   /* a collapsed paste, up to its closing mark */
            const char *z = memchr(s + i + 1, H_PASTE, len - i - 1);
            size_t pl = z ? (size_t)(z - (s + i + 1)) : len - i - 1;
            wchar_t *pw = malloc((pl + 1) * sizeof(wchar_t)), ph = 0;
            if (pw) {
                int pn = dec_chars(s + i + 1, pl, pw);
                if (pn)
                    ph = paste_new(pw, pn, 0);
                free(pw);
            }
            if (ph && T.in_len < IN_MAX)
                T.in[T.in_len++] = ph;
            i += pl + 1 + (z ? 1 : 0);
        }
    }
    T.in[T.in_len] = 0;
    T.in_cur = T.in_len;
}

static void hist_load(void)
{
    const char *home = getenv("HOME");
    const char *over = getenv("OFDM_CONSOLE_HISTORY");
    FILE *f;
    char *line = 0;
    size_t lcap = 0;
    ssize_t got;
    if (over)
        snprintf(T.hist_path, sizeof(T.hist_path), "%s", over);
    else if (home)
        snprintf(T.hist_path, sizeof(T.hist_path),
                 "%s/.ofdm_console_history", home);
    else
        return;
    f = fopen(T.hist_path, "r");
    if (!f)
        return;
    while ((got = getline(&line, &lcap, f)) > 0) {
        if (line[got - 1] == '\n')
            line[--got] = 0;
        if (!got)
            continue;
        if (T.hist_n == HIST_MAX) {
            free(T.hist[0]);
            memmove(T.hist, T.hist + 1, (HIST_MAX - 1) * sizeof(char *));
            T.hist_n--;
        }
        T.hist[T.hist_n++] = strdup(line);
    }
    free(line);
    fclose(f);
    /* the file only grows between starts: rewrite it at the cap */
    f = fopen(T.hist_path, "w");
    if (f) {
        int i;
        for (i = 0; i < T.hist_n; i++)
            fprintf(f, "%s\n", T.hist[i]);
        fclose(f);
    }
}

/* s: the encoded form (in_encode hist = 1), one line */
static void hist_add(const char *s)
{
    FILE *f;
    if (!s[0] || (T.hist_n && !strcmp(T.hist[T.hist_n - 1], s)))
        return;
    if (T.hist_n == HIST_MAX) {
        free(T.hist[0]);
        memmove(T.hist, T.hist + 1, (HIST_MAX - 1) * sizeof(char *));
        T.hist_n--;
    }
    T.hist[T.hist_n++] = strdup(s);
    if (T.hist_path[0] && (f = fopen(T.hist_path, "a")) != 0) {
        fprintf(f, "%s\n", s);
        fclose(f);
    }
}

/* ---- the input's rows: wrapped at the screen, broken at newlines ----
 *
 * Row r shows T.in[start, end). A row ends at a newline (the next starts
 * after it) or wraps (the next starts at `end`); position p is on the
 * LAST row whose start <= p, so a wrapped row's end belongs to the next
 * row and a newline to its own. A full last row gets an empty one after
 * it for the cursor. */

static span_t g_irow[IN_MAX + 2];
static int g_in_n = 1;

static int in_layout(int width)
{
    int n = 0, pos = 0;
    if (width < 8)
        width = 8;
    for (;;) {
        int w = 0, end = pos, brk = -1, wrapped = 0;
        while (end < T.in_len) {
            /* a newline takes a column too: the cursor can sit on it */
            int k = T.in[end] == L'\n' ? 1 : in_cw(T.in[end]);
            if (w + k > width && end > pos) {
                wrapped = 1;
                break;
            }
            if (T.in[end] == L'\n')
                break;
            w += k;
            if (T.in[end] == L' ')
                brk = end;
            end++;
        }
        if (wrapped && brk > pos && brk - pos >= width / 2)
            end = brk + 1;          /* break after the space */
        g_irow[n].start = pos;
        g_irow[n].end = end;
        n++;
        if (wrapped) {
            pos = end;
        } else if (end < T.in_len) {
            pos = end + 1;          /* past the newline */
        } else {
            if (w >= width) {
                g_irow[n].start = g_irow[n].end = T.in_len;
                n++;
            }
            break;
        }
    }
    return n;
}

static int in_row_of(int p)
{
    int r = g_in_n - 1;
    while (r > 0 && g_irow[r].start > p)
        r--;
    return r;
}

static int in_col(int r, int p)
{
    int i, w = 0;
    for (i = g_irow[r].start; i < p && i < T.in_len; i++)
        w += in_cw(T.in[i]);
    return w;
}

/* the position on row r nearest to column col */
static int in_pos_at(int r, int col)
{
    int p = g_irow[r].start, w = 0, last = g_irow[r].end;
    if (r + 1 < g_in_n && g_irow[r + 1].start == last && last > p)
        last--;                     /* wrapped: `end` is the next row's */
    while (p < last && w + in_cw(T.in[p]) <= col)
        w += in_cw(T.in[p++]);
    return p;
}

/* Up/Down inside the input; 0 when there is no row that way */
static int in_vert(int dir)
{
    int r, col;
    g_in_n = in_layout(COLS - 2);
    r = in_row_of(T.in_cur);
    if (r + dir < 0 || r + dir >= g_in_n)
        return 0;
    col = T.want_col >= 0 ? T.want_col : in_col(r, T.in_cur);
    T.want_col = col;
    T.in_cur = in_pos_at(r + dir, col);
    T.vert = 1;
    return 1;
}

static int line_start(int p)
{
    while (p > 0 && T.in[p - 1] != L'\n')
        p--;
    return p;
}

static int line_end(int p)
{
    while (p < T.in_len && T.in[p] != L'\n')
        p++;
    return p;
}

/* Up/Down past the input's first or last row: history, filtered by what
 * was typed before the first Up (type "/send" then Up to walk only the
 * sends). Walking back leaves the cursor on the entry's first row and
 * walking forward on its last, so the next Up or Down keeps walking. */
static void hist_move(int dir)
{
    size_t pl;
    int i;
    if (T.hist_pos == T.hist_n) {
        if (dir > 0)
            return;                 /* nothing newer than the draft */
        free(T.draft);
        T.draft = in_encode(T.in, T.in_len, 1);
        if (!T.draft)
            return;
    }
    if (!T.draft)
        return;
    pl = strlen(T.draft);
    for (i = T.hist_pos + dir; i >= 0 && i < T.hist_n; i += dir)
        if (!strncmp(T.hist[i], T.draft, pl))
            break;
    if (i < 0)
        return;                     /* nothing older: stay */
    if (i >= T.hist_n) {
        T.hist_pos = T.hist_n;
        in_load(T.draft);
        return;
    }
    T.hist_pos = i;
    in_load(T.hist[i]);
    if (dir < 0) {
        g_in_n = in_layout(COLS - 2);
        if (g_in_n > 1)
            T.in_cur = in_pos_at(0, 1 << 30);
    }
}

static void submit(void)
{
    char *s = in_encode(T.in, T.in_len, 0), *h;
    int n;
    if (!s)
        return;
    n = (int)strlen(s);
    while (n > 0 && s[n - 1] == '\n')
        s[--n] = 0;                 /* a trailing new line sends nothing */
    if (!in_is_cmd() && T.limit > 0 && n > T.limit) {
        note("not sent: this message is %d bytes and one holds %d here "
             "-- shorten it, or save it to a file for /sendfile", n,
             T.limit);
        free(s);
        return;
    }
    h = in_encode(T.in, T.in_len, 1);
    in_clear();
    T.hist_pos = T.hist_n;
    T.scroll = 0;                   /* back to the conversation */
    T.unseen = 0;
    if (s[0]) {
        if (h)
            hist_add(h);
        T.hist_pos = T.hist_n;
        queue_line(s);
    }
    free(s);
    free(h);
}

/* Enter: "\" just before the cursor makes it a new line instead */
static void enter(void)
{
    if (T.in_cur > 0 && T.in[T.in_cur - 1] == L'\\') {
        T.in[T.in_cur - 1] = L'\n';
        return;
    }
    submit();
}

/* ---- pastes ----
 *
 * A bracketed paste (the terminal wraps it in ESC[200~ .. ESC[201~ once
 * we ask with ESC[?2004h) arrives as keys between K_PASTE_BEGIN and
 * K_PASTE_END and is inserted as TEXT: its newlines are new lines, never
 * Enter. A terminal without bracketed paste types it; a batch of keys
 * with a CR inside and more after it is taken as a paste for the same
 * reason -- twenty pasted lines must not become twenty transmissions. */

static void pbuf_add(wchar_t c)
{
    if (T.pbuf_n >= PASTE_KEEP) {
        T.pbuf_more += mb_len(c);
        return;
    }
    if (T.pbuf_n == T.pbuf_cap) {
        int nc = T.pbuf_cap ? T.pbuf_cap * 2 : 4096;
        wchar_t *nb = realloc(T.pbuf, (size_t)nc * sizeof(wchar_t));
        if (!nb) {
            T.pbuf_more += mb_len(c);
            return;
        }
        T.pbuf = nb;
        T.pbuf_cap = nc;
    }
    T.pbuf[T.pbuf_n++] = c;
}

static void paste_begin(int how)
{
    T.pasting = how;
    T.pbuf_n = T.pbuf_more = 0;
    T.paste_t = mono();
}

static void paste_finish(void)
{
    wchar_t *w = T.pbuf;
    int n = 0, i, lines = 1, keep, bytes = 0, total, room, collapse;
    T.pasting = 0;
    if (!w)
        return;
    for (i = 0; i < T.pbuf_n; i++) {        /* CR LF and lone CR: LF */
        wchar_t c = w[i];
        if (c == L'\r') {
            if (i + 1 < T.pbuf_n && w[i + 1] == L'\n')
                continue;
            c = L'\n';
        }
        if (c != L'\n' && c != L'\t') {
            if (c < 32 || c == 127 || iswcntrl((wint_t)c))
                continue;
            if (is_ph(c) || wcwidth(c) < 0)
                c = T.utf8 ? 0xFFFD : L'?';
        }
        w[n++] = c;
    }
    T.pbuf_n = 0;
    while (n > 0 && w[n - 1] == L'\n')
        n--;
    if (!n)
        return;
    for (i = 0; i < n; i++)
        lines += w[i] == L'\n';
    collapse = n > PASTE_CHARS || lines > PASTE_LINES;
    room = in_limit(collapse ? (wchar_t)PH0 : w[0]) - in_bytes();
    for (keep = 0; keep < n; keep++) {
        int k = mb_len(w[keep]);
        if (bytes + k > room)
            break;
        bytes += k;
    }
    total = bytes + T.pbuf_more;
    for (i = keep; i < n; i++)
        total += mb_len(w[i]);
    if (collapse) {
        wchar_t ph;
        if (!keep || T.in_len >= IN_MAX) {
            note("paste not inserted: the line is already at its %d-byte "
                 "limit", in_limit(PH0));
            return;
        }
        ph = paste_new(w, keep, keep < n || T.pbuf_more);
        if (!ph) {
            note("paste not inserted: %d pastes in one line is the most",
                 PASTE_MAX);
            return;
        }
        in_put(ph);
    } else {
        for (i = 0; i < keep && T.in_len < IN_MAX; i++)
            in_put(w[i]);
        if (i < keep)               /* the field's characters ran out */
            for (bytes = 0, keep = i, i = 0; i < keep; i++)
                bytes += mb_len(w[i]);
    }
    if (keep < n || T.pbuf_more)
        note("paste cut to %d of its %d bytes: a message holds %d here "
             "-- /sendfile sends a file of any size", bytes, total,
             in_limit(collapse ? (wchar_t)PH0 : w[0]));
}

/* a burst of keys that reads as an unbracketed paste: a CR or LF with
 * more text behind it in what arrived at once */
typedef struct { int r; wint_t ch; } kin_t;

static int burst_is_paste(const kin_t *b, int n)
{
    int i, nl = -1;
    for (i = 0; i < n; i++) {
        if (b[i].r == KEY_CODE_YES) {
            if (b[i].ch == K_PASTE_BEGIN || b[i].ch == K_PASTE_END)
                return 0;
            continue;
        }
        if (b[i].ch == L'\r' || b[i].ch == L'\n') {
            if (nl < 0)
                nl = i;
        } else if (nl >= 0 && b[i].ch >= 32) {
            return 1;
        }
    }
    return 0;
}

static void complete(void)
{
    char word[64];
    const char *only = 0;
    int i, n = 0, wl, common = -1;
    if (!T.cmds || T.in_len < 1 || T.in[0] != L'/')
        return;
    for (i = 1; i < T.in_cur; i++)
        if (T.in[i] == L' ' || T.in[i] == L'\n')
            return;                 /* completes the command word only */
    to_utf8(T.in + 1, T.in_cur - 1, word, (int)sizeof(word));
    wl = (int)strlen(word);
    for (i = 0; T.cmds[i]; i++) {
        if (strncmp(T.cmds[i], word, (size_t)wl))
            continue;
        if (!only) {
            only = T.cmds[i];
            common = (int)strlen(only);
        } else {
            int k = 0;
            while (k < common && only[k] == T.cmds[i][k])
                k++;
            common = k;
        }
        n++;
    }
    if (!n)
        return;
    if (n == 1 || common > wl) {
        int k;
        in_del(1, T.in_cur);        /* the word typed so far ... */
        T.in_cur = 1;
        for (k = 0; k < common && T.in_len < IN_MAX; k++)
            in_put((wchar_t)(unsigned char)only[k]);   /* ... completed */
        if (n == 1 && T.in_len < IN_MAX
            && (T.in_cur == T.in_len || T.in[T.in_cur] != L' '))
            in_put(L' ');
        return;
    }
    {   /* ambiguous and nothing to add: list the candidates */
        char b[1024];
        int o = 0;
        for (i = 0; T.cmds[i] && o < (int)sizeof(b) - 80; i++)
            if (!strncmp(T.cmds[i], word, (size_t)wl))
                o += snprintf(b + o, sizeof(b) - (size_t)o, " /%s",
                              T.cmds[i]);
        add_captured(TUI_SYS, b, o);
    }
}

static int chat_rows_avail(void);

static void key_special(int k)
{
    int page = chat_rows_avail() - 1;
    if (page < 1)
        page = 1;
    switch (k) {
    case KEY_LEFT:
        if (T.in_cur > 0) T.in_cur--;
        break;
    case KEY_RIGHT:
        if (T.in_cur < T.in_len) T.in_cur++;
        break;
    case KEY_HOME:
        if (T.in_len)
            T.in_cur = line_start(T.in_cur);
        else
            T.scroll = 1 << 30;     /* empty line: the top of the chat */
        break;
    case KEY_END:
        if (T.in_len) {
            T.in_cur = line_end(T.in_cur);
        } else {
            T.scroll = 0;           /* empty line: back to the bottom */
            T.unseen = 0;
        }
        break;
    case KEY_UP:
        if (!in_vert(-1))
            hist_move(-1);
        break;
    case KEY_DOWN:
        if (!in_vert(+1))
            hist_move(+1);
        break;
    case KEY_PPAGE:
        T.scroll += page;
        break;
    case KEY_NPAGE:
        T.scroll -= page;
        if (T.scroll <= 0) {
            T.scroll = 0;
            T.unseen = 0;
        }
        break;
    case KEY_BACKSPACE:
        in_del(T.in_cur - 1, T.in_cur);
        break;
    case KEY_DC:
        in_del(T.in_cur, T.in_cur + 1);
        break;
    case KEY_ENTER:
        enter();
        break;
    case K_NEWLINE:
        type_char(L'\n');
        break;
    case KEY_F(2):
        T.evt_mode = (T.evt_mode + 1) % 3;
        break;
    case KEY_RESIZE:
        clearok(stdscr, TRUE);
        break;
    default:
        break;
    }
}

static void key_char(wchar_t c)
{
    switch (c) {
    case L'\r':
        enter();
        return;
    case L'\n':                                         /* Ctrl-J */
        type_char(L'\n');
        return;
    case 3:                         /* Ctrl-C: clear the line, or leave */
        if (T.in_len) {
            in_clear();
            T.hist_pos = T.hist_n;
        } else {
            queue_line("/quit");
        }
        return;
    case 4:                         /* Ctrl-D: leave on an empty line */
        if (!T.in_len)
            queue_line("/quit");
        else
            key_special(KEY_DC);
        return;
    case 127:
    case 8:
        key_special(KEY_BACKSPACE);
        return;
    case 1: T.in_cur = line_start(T.in_cur); return;    /* Ctrl-A */
    case 5: T.in_cur = line_end(T.in_cur); return;      /* Ctrl-E */
    case 2: key_special(KEY_LEFT); return;              /* Ctrl-B */
    case 6: key_special(KEY_RIGHT); return;             /* Ctrl-F */
    case 11: {                                          /* Ctrl-K */
        int e = line_end(T.in_cur);
        in_del(T.in_cur, e > T.in_cur ? e : e + 1);     /* or join */
        return;
    }
    case 21: {                                          /* Ctrl-U */
        int s = line_start(T.in_cur);
        in_del(s < T.in_cur ? s : s - 1, T.in_cur);     /* or join */
        return;
    }
    case 23: {                                          /* Ctrl-W */
        int k = T.in_cur;
        while (k > 0 && (T.in[k - 1] == L' ' || T.in[k - 1] == L'\n'))
            k--;
        while (k > 0 && T.in[k - 1] != L' ' && T.in[k - 1] != L'\n')
            k--;
        in_del(k, T.in_cur);
        return;
    }
    case 12:                                            /* Ctrl-L */
        clearok(stdscr, TRUE);
        return;
    case 20:                                            /* Ctrl-T */
        key_special(KEY_F(2));
        return;
    case 9:                                             /* Tab */
        complete();
        return;
    case 27:                                            /* a lone Esc */
        return;
    default:
        break;
    }
    if (c < 32 || iswcntrl((wint_t)c) || is_ph(c))
        return;
    type_char(c);
}

/* one key as wget_wch gave it */
static void feed(int r, wint_t ch)
{
    int key = r == KEY_CODE_YES;
    if (key && ch == K_PASTE_BEGIN) {
        if (!T.pasting)
            paste_begin(1);
        return;
    }
    if (key && ch == K_PASTE_END) {
        if (T.pasting)
            paste_finish();
        return;
    }
    if (T.pasting == 2 && (key ? ch != KEY_ENTER && ch != K_NEWLINE
                               : ch < 32 && ch != L'\r' && ch != L'\n'
                                 && ch != L'\t')) {
        /* a burst is only GUESSED to be a paste: a control or editing
         * key in it was typed (a slow pass batches keys together -- a
         * Ctrl-C before the burst was swallowed as text). Insert what
         * came before it, act on it, and go on collecting. */
        paste_finish();
        T.vert = 0;
        if (key)
            key_special((int)ch);
        else
            key_char((wchar_t)ch);
        T.want_col = -1;
        paste_begin(2);
        return;
    }
    if (T.pasting) {
        if (!key)
            pbuf_add((wchar_t)ch);
        else if (ch == KEY_ENTER || ch == K_NEWLINE)
            pbuf_add(L'\n');
        else if (ch == KEY_RESIZE)
            key_special(KEY_RESIZE);
        T.paste_t = mono();
        return;
    }
    T.vert = 0;
    if (key)
        key_special((int)ch);
    else
        key_char((wchar_t)ch);
    if (!T.vert)
        T.want_col = -1;            /* a column is kept only by Up/Down */
}

/* ---------------- drawing ----------------
 *
 * Everything is laid out again from LINES and COLS on every draw, so a
 * resized terminal (KEY_RESIZE) gets a new layout at once: the panes
 * share the height, and every pane's text reflows to the width -- the
 * chat and the events wrap their lines, the status panel wraps between
 * its fields, the rules shorten their hints. */

static int L_title, L_status0, L_status_n, L_evt_sep, L_evt0, L_evt_n,
    L_chat_sep, L_chat0, L_chat_n, L_in_rule, L_input, L_input_n;

static wchar_t ellipsis(void)
{
    return T.utf8 ? 0x2026 : L'~';
}

/* ---- the status panel ----
 *
 * A status line is a label (its first STATUS_LABEL columns) and fields
 * separated by runs of two or more spaces. A line wider than the screen
 * wraps between fields -- inside a field only when it is wider than a
 * row itself -- and its continuation rows start under the first field,
 * so a narrow window shows every value instead of cutting the line at
 * the edge. A value must not hold two spaces in a row. */

static wchar_t g_sw[STATUS_MAX][STATUS_LEN];   /* the glyphs */
static attr_t g_sa[STATUS_MAX][STATUS_LEN];    /* and their colours */
static int g_sn[STATUS_MAX];
static span_t g_ss[STATUS_MAX][SROW_MAX];      /* the rows at g_s_cols */
static int g_srows[STATUS_MAX], g_scut[STATUS_MAX], g_sshow[STATUS_MAX];
static int g_s_cols = -1, g_s_dirty = 1;

static attr_t status_attr(char c)
{
    switch (c) {
    case 'l': return COLOR_PAIR(P_DIM);
    case 'v': return A_BOLD;
    case 'g': return COLOR_PAIR(P_RX) | A_BOLD;
    case 'w': return COLOR_PAIR(P_WARN) | A_BOLD;
    case 'e': return COLOR_PAIR(P_ERR) | A_BOLD;
    case 'c': return COLOR_PAIR(P_TX) | A_BOLD;
    default:  return A_NORMAL;
    }
}

/* one line's markup -> glyphs with their attributes */
static int status_glyphs(const char *s, wchar_t *w, attr_t *a, int cap)
{
    int n = 0;
    attr_t cur = A_NORMAL;
    while (*s && n < cap) {
        const char *e;
        wchar_t *t;
        if (*s == '\x01' && s[1]) {
            cur = status_attr(s[1]);
            s += 2;
            continue;
        }
        e = strchr(s, '\x01');
        if (!e)
            e = s + strlen(s);
        t = to_wcs(s, (int)(e - s));
        if (t) {
            int i;
            for (i = 0; t[i] && n < cap; i++, n++) {
                w[n] = t[i];
                a[n] = cur;
            }
            free(t);
        }
        s = e;
    }
    return n;
}

/* the column a status line's continuation rows start at: under the
 * first field, or a small hang where that leaves too little room */
static int status_indent(int width)
{
    return width - (1 + STATUS_LABEL) >= 24 ? 1 + STATUS_LABEL : 3;
}

/* the width of the field starting at w[i]: up to the next run of two
 * or more spaces */
static int field_width(const wchar_t *w, int n, int i)
{
    int x = 0;
    for (; i < n && !(w[i] == L' ' && i + 1 < n && w[i + 1] == L' '); i++)
        x += cw(w[i]);
    return x;
}

/* Cut a status line into rows of `width` columns (the first starts at
 * column 1). A row ends at a field boundary -- the latest one, when the
 * field after it fits a whole continuation row; a field too wide for
 * that fills the row and breaks at a space inside it (past half the
 * row); a word wider than a row is cut where the row is full. *cut =
 * text left over beyond `max` rows. */
static int status_wrap(const wchar_t *w, int n, int width, span_t *rows,
                       int max, int *cut)
{
    int pos = 0, r = 0, cont = width - status_indent(width);
    *cut = 0;
    if (n == 0) {
        rows[0].start = rows[0].end = 0;
        return 1;
    }
    while (pos < n && r < max) {
        int x0 = r == 0 ? 1 : status_indent(width), avail = width - x0;
        int sum = 0, end = pos, b1 = -1, b2 = -1, i;
        if (avail < 1)
            avail = 1;
        while (end < n && sum + cw(w[end]) <= avail)
            sum += cw(w[end++]);
        if (end == pos)
            end = pos + 1;          /* one glyph wider than the row */
        if (end < n) {
            for (i = pos + 1; i <= end; i++)
                if (w[i] == L' ' && w[i - 1] != L' ') {
                    if (i + 1 < n && w[i + 1] == L' ')
                        b2 = i;
                    else
                        b1 = i;
                }
            if (b2 > pos) {
                int f = b2;
                while (f < n && w[f] == L' ')
                    f++;
                if (field_width(w, n, f) <= cont || b1 < b2
                    || b1 < pos + avail / 2)
                    end = b2;
                else
                    end = b1;
            } else if (b1 > pos) {
                end = b1;
            }
        }
        rows[r].start = pos;
        rows[r].end = end;
        r++;
        pos = end;
        while (pos < n && w[pos] == L' ')
            pos++;
    }
    *cut = pos < n;
    return r;
}

/* the rows every status line wants at `width` (re-cut only when a
 * line or the width changed) */
static int status_measure(int width)
{
    int i, want = 0;
    if (g_s_dirty || width != g_s_cols) {
        for (i = 0; i < T.status_n; i++) {
            g_sn[i] = status_glyphs(T.status[i], g_sw[i], g_sa[i],
                                    STATUS_LEN);
            g_srows[i] = status_wrap(g_sw[i], g_sn[i], width, g_ss[i],
                                     SROW_MAX, &g_scut[i]);
        }
        g_s_cols = width;
        g_s_dirty = 0;
    }
    for (i = 0; i < T.status_n; i++)
        want += g_srows[i];
    return want;
}

/* ---- the layout ---- */

/* g_in_n (the input's rows) must be current */
static void layout(void)
{
    int H = LINES, want_evt, rest, in_max = H / 4, fixed, chat_min, smax,
        evt_min, left, i;
    if (in_max > IN_ROWS_MAX)
        in_max = IN_ROWS_MAX;
    if (in_max < 1)
        in_max = 1;
    L_input_n = g_in_n < in_max ? g_in_n : in_max;
    L_input = H - L_input_n;
    L_in_rule = L_input - 1;
    L_title = 0;
    L_status0 = 1;
    /* title, the two pane rules, the input's rule and the input */
    fixed = 1 + 1 + 1 + 1 + L_input_n;
    chat_min = H / 4 > 3 ? H / 4 : 3;
    /* the events pane grows with the screen */
    want_evt = T.evt_mode == 0 ? H / 6 : T.evt_mode == 1 ? H / 3 : 0;
    if (T.evt_mode == 0 && want_evt < 3)
        want_evt = 3;
    if (T.evt_mode == 0 && want_evt > 12)
        want_evt = 12;
    evt_min = want_evt < 3 ? want_evt : 3;
    /* The status panel takes every row its wrapped lines want while the
     * chat keeps a quarter of the screen, the events three rows and the
     * panel itself half of it. Short of that, every line gets its first
     * row (as many lines as fit), then the lines that need the fewest
     * more rows are completed -- as many whole lines as possible, which
     * favours the short dense ones (counters, a transfer's progress)
     * over the wordy ones -- and the rest go to the next; a line cut
     * short ends in an ellipsis. */
    status_measure(COLS);
    smax = H - fixed - chat_min - evt_min;
    if (smax > H / 2)
        smax = H / 2;
    if (smax < 0)
        smax = 0;
    left = smax;
    for (i = 0; i < T.status_n; i++) {
        g_sshow[i] = left > 0;
        left -= g_sshow[i];
    }
    while (left > 0) {
        int best = -1;
        for (i = 0; i < T.status_n; i++)
            if (g_sshow[i] > 0 && g_sshow[i] < g_srows[i]
                && (best < 0 || g_srows[i] - g_sshow[i]
                                < g_srows[best] - g_sshow[best]))
                best = i;
        if (best < 0)
            break;
        i = g_srows[best] - g_sshow[best];
        if (i > left)
            i = left;
        g_sshow[best] += i;
        left -= i;
    }
    L_status_n = smax - left;
    /* the events get the rest of what they want, short of the chat's */
    rest = H - fixed - L_status_n;  /* the events and the chat */
    if (want_evt > rest - chat_min)
        want_evt = rest - chat_min > 0 ? rest - chat_min : 0;
    L_evt_sep = L_status0 + L_status_n;
    L_evt0 = L_evt_sep + 1;
    L_evt_n = want_evt;
    L_chat_sep = L_evt0 + L_evt_n;
    L_chat0 = L_chat_sep + 1;
    L_chat_n = L_in_rule - L_chat0;
    if (L_chat_n < 1) {             /* a tiny terminal: chat first */
        L_status_n = 0;
        L_evt_sep = 1;
        L_evt0 = 2;
        L_evt_n = 0;
        L_chat_sep = 2;
        L_chat0 = 3;
        L_chat_n = L_in_rule - L_chat0;
        if (L_chat_n < 1) {         /* tinier: no rule either */
            L_in_rule = -1;
            L_chat_n = L_input - L_chat0;
        }
    }
}

static int chat_rows_avail(void)
{
    return L_chat_n > 0 ? L_chat_n : 1;
}

/* a pane's rule: `label` at its left, `right` at its right if both fit */
static void sep_line(int y, const char *label, const char *right,
                     attr_t ra)
{
    int lw = label ? (int)strlen(label) + 4 : 0;
    attron(COLOR_PAIR(P_DIM));
    mvhline(y, 0, ACS_HLINE, COLS);
    if (label && lw + 2 <= COLS)
        mvprintw(y, 2, " %s ", label);
    attroff(COLOR_PAIR(P_DIM));
    if (right && lw + (int)strlen(right) + 4 <= COLS) {
        attron(ra);
        mvprintw(y, COLS - (int)strlen(right) - 3, " %s ", right);
        attroff(ra);
    }
}

/* the first of the NULL-terminated `alts` that fits on a rule beside
 * `label`: hints shorten on a narrow screen instead of vanishing */
static const char *sep_fit(const char *label, const char *const *alts)
{
    int lw = label ? (int)strlen(label) + 4 : 0;
    for (; *alts; alts++)
        if (lw + (int)strlen(*alts) + 4 <= COLS)
            return *alts;
    return 0;
}

static void draw_title(void)
{
    char head[256], clock[16];
    const char *dot = T.utf8 ? " \xc2\xb7 " : " | ";
    time_t t = time(0);
    struct tm tm;
    wchar_t *h, *w;
    int room;
    localtime_r(&t, &tm);
    snprintf(clock, sizeof(clock), "%02d:%02d:%02d ", tm.tm_hour, tm.tm_min,
             tm.tm_sec);
    snprintf(head, sizeof(head), " ofdm_console%s%s", dot, T.name);
    attron(COLOR_PAIR(P_TITLE) | A_BOLD);
    mvhline(L_title, 0, ' ', COLS);
    attroff(COLOR_PAIR(P_TITLE) | A_BOLD);
    room = COLS - (COLS > 30 ? (int)strlen(clock) + 1 : 0);
    h = to_wcs(head, (int)strlen(head));
    w = to_wcs(T.where, (int)strlen(T.where));
    if (h && w) {
        int hw = wswidth(h, (int)wcslen(h)), ww = wswidth(w, (int)wcslen(w));
        int dw = 3;                 /* the separator, " . " */
        attr_t a = COLOR_PAIR(P_TITLE) | A_BOLD;
        put_wcs(L_title, 0, h, (int)wcslen(h), room, a);
        if (room - hw - dw >= 10) {
            wchar_t *d = to_wcs(dot, (int)strlen(dot));
            if (d)
                put_wcs(L_title, hw, d, (int)wcslen(d), dw, a);
            free(d);
            hw += dw;
            if (hw + ww <= room) {
                put_wcs(L_title, hw, w, (int)wcslen(w), room - hw, a);
            } else {
                /* the device's path or serial: its tail says the most */
                wchar_t e = ellipsis();
                int s = 0;
                while (w[s]
                       && wswidth(w + s, (int)wcslen(w + s)) > room - hw - 1)
                    s++;
                put_wcs(L_title, hw, &e, 1, 1, a);
                put_wcs(L_title, hw + 1, w + s, (int)wcslen(w + s),
                        room - hw - 1, a);
            }
        }
    }
    free(h);
    free(w);
    attron(COLOR_PAIR(P_TITLE) | A_BOLD);
    if (COLS > 30)
        mvaddstr(L_title, COLS - (int)strlen(clock), clock);
    attroff(COLOR_PAIR(P_TITLE) | A_BOLD);
}

static void draw_status(void)
{
    int i, r, y = L_status0;
    for (i = 0; i < T.status_n; i++)
        for (r = 0; r < g_sshow[i] && y < L_status0 + L_status_n;
             r++, y++) {
            span_t s = g_ss[i][r];
            int x = r == 0 ? 1 : status_indent(COLS), p;
            int cut = r == g_sshow[i] - 1
                      && (g_sshow[i] < g_srows[i] || g_scut[i]);
            int lim = cut ? COLS - 1 : COLS;    /* room for the "..." */
            /* the last row of a line cut short shows all that fits */
            int stop = cut ? g_sn[i] : s.end;
            for (p = s.start; p < stop; p++) {
                int k = cw(g_sw[i][p]);
                if (x + k > lim) {
                    cut = 1;
                    break;
                }
                attron(g_sa[i][p]);
                mvaddnwstr(y, x, &g_sw[i][p], 1);
                attroff(g_sa[i][p]);
                x += k;
            }
            if (cut && x < COLS) {
                wchar_t e = ellipsis();
                put_wcs(y, x, &e, 1, 1, COLOR_PAIR(P_DIM));
            }
        }
}

static int evt_warn(const wchar_t *t)
{
    static const wchar_t *const k[] = {
        L"TIMEOUT", L"RX_FAIL", L"dropped", L"lost", L"fail", L"refused",
        0 };
    int i;
    for (i = 0; k[i]; i++)
        if (wcsstr(t, k[i]))
            return 1;
    return 0;
}

/* The events pane, newest at the bottom. An event wraps like a chat line
 * (continuation rows under its text), up to EVT_ROW_MAX rows: one long
 * debug line must not take the whole pane, and one cut short ends in an
 * ellipsis -- the log file has it whole. */
static void draw_events(void)
{
    static const char *const shown[] = { "F2/Ctrl-T: size", "F2", 0 };
    static const char *const hidden[] = { "hidden: F2 or Ctrl-T shows it",
                                          "hidden: F2", 0 };
    span_t sp[EVT_ROW_MAX];
    int i, y = L_evt0 + L_evt_n - 1;
    sep_line(L_evt_sep, "events",
             sep_fit("events", T.evt_mode == 2 ? hidden : shown),
             COLOR_PAIR(P_DIM));
    for (i = 0; i < T.evt.n && y >= L_evt0; i++) {
        tline_t *l = ring_newest(&T.evt, i);
        int len = (int)wcslen(l->text);
        int n = line_rows(l, COLS, sp, EVT_ROW_MAX), k;
        int more = sp[n - 1].end < len, indent = line_indent(l, COLS);
        attr_t a = l->kind == TUI_DEBUG ? COLOR_PAIR(P_DIM)
                                        : COLOR_PAIR(P_EVT);
        if (evt_warn(l->text))
            a = COLOR_PAIR(P_WARN);
        for (k = n - 1; k >= 0 && y >= L_evt0; k--, y--) {
            int x = k ? indent : 0, cut = more && k == n - 1, w;
            if (!k && l->ts[0]) {
                attron(COLOR_PAIR(P_DIM));
                mvaddnstr(y, 0, l->ts, COLS);
                attroff(COLOR_PAIR(P_DIM));
                x = 9;
            }
            if (x >= COLS)
                continue;
            w = COLS - x - cut;
            put_wcs(y, x, l->text + sp[k].start, sp[k].end - sp[k].start,
                    w, a);
            if (cut) {
                wchar_t e = ellipsis();
                int tw = wswidth(l->text + sp[k].start,
                                 sp[k].end - sp[k].start);
                put_wcs(y, x + (tw < w ? tw : w), &e, 1, 1,
                        COLOR_PAIR(P_DIM));
            }
        }
    }
}

typedef struct { const tline_t *l; int r; span_t s; } vrow_t;

/* The chat's scroll position after a width change. `scroll` counts rows
 * at the old width, and the lines above re-wrap to a different number of
 * them: find the text at the bottom of the window at the old width and
 * put the window back on it at the new one, so a reader scrolled back
 * keeps their place across a resize. */
static int rescroll(int old_w, int new_w, int scroll)
{
    static span_t so[ROW_MAX], sn[ROW_MAX];
    int i, acc_o = 0, acc_n = 0;
    for (i = 0; i < T.chat.n; i++) {
        const tline_t *l = ring_newest(&T.chat, i);
        int no = line_rows(l, old_w, so, ROW_MAX);
        int nn = line_rows(l, new_w, sn, ROW_MAX);
        if (acc_o + no > scroll) {
            int at = so[no - 1 - (scroll - acc_o)].start, k = 0, j;
            for (j = 0; j < nn; j++)
                if (sn[j].start <= at)
                    k = j;
            return acc_n + (nn - 1 - k);
        }
        acc_o += no;
        acc_n += nn;
    }
    return acc_n;
}

static void draw_chat(void)
{
    static const char *const keys[] = {
        "PgUp/PgDn scroll  Up/Down history  Tab completes",
        "PgUp/PgDn scroll  Tab completes", "PgUp/PgDn", 0 };
    static vrow_t *rows;
    static int rows_cap;
    span_t sp[ROW_MAX];
    int need, total = 0, i, first;
    char right[3][96];

    if (T.chat_w != COLS) {
        if (T.chat_w > 0 && T.scroll > 0)
            T.scroll = rescroll(T.chat_w, COLS, T.scroll);
        T.chat_w = COLS;
    }
    need = L_chat_n + T.scroll;
    /* wrap from the newest line back until the window (plus the
     * scrolled-off part below it) is covered */
    for (i = 0; i < T.chat.n && total < need; i++) {
        const tline_t *l = ring_newest(&T.chat, i);
        int n = line_rows(l, COLS, sp, ROW_MAX), k;
        if (total + n > rows_cap) {
            int nc = (total + n) * 2 + 256;
            vrow_t *nr = realloc(rows, (size_t)nc * sizeof(vrow_t));
            if (!nr)
                break;
            rows = nr;
            rows_cap = nc;
        }
        for (k = n - 1; k >= 0; k--) {     /* stored newest-first */
            rows[total].l = l;
            rows[total].r = k;
            rows[total].s = sp[k];
            total++;
        }
    }
    if (T.scroll > total - L_chat_n)
        T.scroll = total - L_chat_n > 0 ? total - L_chat_n : 0;
    if (T.scroll == 0)
        T.unseen = 0;

    if (T.scroll > 0) {
        const char *alts[4];
        snprintf(right[0], sizeof(right[0]), "scrolled back %d row%s%s%s",
                 T.scroll, T.scroll == 1 ? "" : "s",
                 T.unseen ? ", new below" : "", ": PgDn or End");
        snprintf(right[1], sizeof(right[1]), "back %d%s: End", T.scroll,
                 T.unseen ? ", new below" : "");
        snprintf(right[2], sizeof(right[2]), "back %d", T.scroll);
        alts[0] = right[0];
        alts[1] = right[1];
        alts[2] = right[2];
        alts[3] = 0;
        sep_line(L_chat_sep, "chat", sep_fit("chat", alts),
                 COLOR_PAIR(P_WARN) | A_BOLD);
    } else {
        sep_line(L_chat_sep, "chat", sep_fit("chat", keys),
                 COLOR_PAIR(P_DIM));
    }
    /* rows[] runs newest-first: the bottom of the window is
     * rows[scroll], the top rows[scroll + L_chat_n - 1] */
    first = T.scroll;
    for (i = 0; i < L_chat_n; i++) {
        int idx = first + (L_chat_n - 1 - i);
        if (idx < total)
            draw_chat_row(L_chat0 + i, rows[idx].l, rows[idx].r,
                          rows[idx].s, COLS);
    }
}

/* the rule over the input: the keys, and a chat line's size against
 * the message limit */
static void draw_in_rule(void)
{
    static const char *const keys[] = {
        "Enter sends  Ctrl-J or Alt-Enter: new line",
        "Enter sends  Ctrl-J: new line", "Enter sends", 0 };
    char right[96] = "";
    const char *left = 0;
    attr_t ra = COLOR_PAIR(P_DIM);
    int i;
    if (L_in_rule < 0)
        return;
    if (T.pasting) {
        snprintf(right, sizeof(right), "pasting ...");
    } else if (T.in_len && !in_is_cmd()) {
        int n = in_bytes(), lim = T.limit > 0 ? T.limit : IN_MAX;
        snprintf(right, sizeof(right), "%d / %d bytes%s", n, lim,
                 n > lim ? ": too long to send" : "");
        if (n > lim)
            ra = COLOR_PAIR(P_ERR) | A_BOLD;
        else if (n * 10 >= lim * 9)
            ra = COLOR_PAIR(P_WARN) | A_BOLD;
    }
    /* the byte count matters more than the hint: the hint shortens,
     * then goes */
    for (i = 0; keys[i] && !left; i++)
        if ((int)(strlen(keys[i]) + strlen(right)) + 12 <= COLS)
            left = keys[i];
    sep_line(L_in_rule, left, right[0] ? right : 0, ra);
}

/* one character of the input at (y, x); its width */
static int in_draw_char(int y, int x, wchar_t c)
{
    if (x >= COLS)
        return 0;
    if (c == L'\t') {
        mvaddnstr(y, x, "    ", COLS - x);
        return 4;
    }
    if (is_ph(c)) {
        char b[96];
        int n = ph_label(c, b, (int)sizeof(b));
        attron(COLOR_PAIR(P_TX));
        mvaddnstr(y, x, b, COLS - x);
        attroff(COLOR_PAIR(P_TX));
        return n;
    }
    if (x + cw(c) > COLS)
        return cw(c);
    mvaddnwstr(y, x, &c, 1);
    return cw(c);
}

static void draw_input(void)
{
    int i, cr, cx;
    draw_in_rule();
    move(L_input, 0);
    attron(A_BOLD | COLOR_PAIR(P_TX));
    addstr("> ");
    attroff(A_BOLD | COLOR_PAIR(P_TX));
    if (!T.in_len) {
        attron(COLOR_PAIR(P_DIM));
        addstr("type a message, or /help for commands");
        attroff(COLOR_PAIR(P_DIM));
        move(L_input, 2);
        return;
    }
    /* keep the cursor's row in view */
    cr = in_row_of(T.in_cur);
    if (T.in_top > cr)
        T.in_top = cr;
    if (cr >= T.in_top + L_input_n)
        T.in_top = cr - L_input_n + 1;
    if (T.in_top > g_in_n - L_input_n)
        T.in_top = g_in_n - L_input_n;
    if (T.in_top < 0)
        T.in_top = 0;
    for (i = 0; i < L_input_n && T.in_top + i < g_in_n; i++) {
        int r = T.in_top + i, y = L_input + i, x = 2, p;
        if (r > 0) {
            /* the first row has the prompt; a row with more of the
             * input hidden above or below it says so */
            const char *m = "  ";
            if (i == 0)
                m = T.utf8 ? "\xe2\x86\x91 " : "^ ";
            else if (i == L_input_n - 1 && r < g_in_n - 1)
                m = T.utf8 ? "\xe2\x86\x93 " : "v ";
            attron(COLOR_PAIR(P_DIM));
            mvaddstr(y, 0, m);
            attroff(COLOR_PAIR(P_DIM));
        }
        for (p = g_irow[r].start; p < g_irow[r].end; p++)
            x += in_draw_char(y, x, T.in[p]);
    }
    cx = 2 + in_col(cr, T.in_cur);
    if (cx > COLS - 1)
        cx = COLS - 1;
    move(L_input + cr - T.in_top, cx);
}

static void draw(void)
{
    g_in_n = in_layout(COLS - 2);
    layout();
    erase();
    draw_title();
    draw_status();
    draw_events();
    draw_chat();
    draw_input();
    refresh();
    T.dirty = 0;
    T.last_draw = mono();
}

/* ---------------- the public face ---------------- */

static void on_term(int sig)
{
    (void)sig;
    g_term_sig = 1;
}

static void on_fatal(int sig)
{
    /* best effort: a crash must not leave the terminal raw */
    endwin();
    if (T.term_out
        && write(fileno(T.term_out), "\033[?2004l", 8) < 0) {
        /* nothing to be done about it here */
    }
    signal(sig, SIG_DFL);
    raise(sig);
}

int tui_init(const char *name, const char *where, const char *log_path,
             const char *const *commands)
{
    cookie_io_functions_t io = { 0, cap_write, 0, 0 };
    const char *ctype;
    int fd;

    if (T.active)
        return 0;
    /* LC_CTYPE only: LC_NUMERIC would turn "%.1f" into "1,5" under a
     * Russian locale and atof() would stop reading "tune 1.5" */
    ctype = setlocale(LC_CTYPE, "");
    T.utf8 = MB_CUR_MAX > 1 || (ctype && (strstr(ctype, "UTF-8")
                                          || strstr(ctype, "utf8")));
    fd = dup(1);
    if (fd < 0)
        return -1;
    T.term_out = fdopen(fd, "w");
    if (!T.term_out)
        return -1;
    T.scr = newterm(NULL, T.term_out, stdin);
    if (!T.scr) {
        fclose(T.term_out);
        return -1;
    }
    set_term(T.scr);
    raw();                          /* Ctrl-C is a key: clear, or leave */
    noecho();
    nonl();
    keypad(stdscr, TRUE);
    nodelay(stdscr, TRUE);
    set_escdelay(25);
    /* both spellings of the navigation keys: terminfo has the keypad-mode
     * one (ESC O A), and a terminal or multiplexer that ignores the keypad
     * switch sends the other (ESC [ A) */
    {
        static const struct { const char *s; int k; } K[] = {
            { "\033[A", KEY_UP }, { "\033[B", KEY_DOWN },
            { "\033[C", KEY_RIGHT }, { "\033[D", KEY_LEFT },
            { "\033OA", KEY_UP }, { "\033OB", KEY_DOWN },
            { "\033OC", KEY_RIGHT }, { "\033OD", KEY_LEFT },
            { "\033[H", KEY_HOME }, { "\033[F", KEY_END },
            { "\033OH", KEY_HOME }, { "\033OF", KEY_END },
            { "\033[1~", KEY_HOME }, { "\033[4~", KEY_END },
            { "\033[7~", KEY_HOME }, { "\033[8~", KEY_END },
            { "\033[3~", KEY_DC }, { "\033[5~", KEY_PPAGE },
            { "\033[6~", KEY_NPAGE }, { "\033OQ", KEY_F(2) },
            { "\033[12~", KEY_F(2) }, { "\033[[B", KEY_F(2) },
            /* bracketed paste (enabled below) */
            { "\033[200~", K_PASTE_BEGIN }, { "\033[201~", K_PASTE_END },
            /* a new line in the input: Alt-Enter, and Shift-Enter where
             * the terminal tells it from Enter (xterm's modifyOtherKeys,
             * the CSI-u protocol); most send a plain CR for it */
            { "\033\r", K_NEWLINE }, { "\033\n", K_NEWLINE },
            { "\033[27;2;13~", K_NEWLINE }, { "\033[13;2u", K_NEWLINE },
            { "\033[27;3;13~", K_NEWLINE }, { "\033[13;3u", K_NEWLINE } };
        size_t i;
        for (i = 0; i < sizeof(K) / sizeof(K[0]); i++)
            if (key_defined(K[i].s) != K[i].k)
                define_key(K[i].s, K[i].k);
    }
    if (has_colors()) {
        int dim;
        start_color();                  /* COLORS is 0 until this runs */
        dim = COLORS >= 16 ? 8 : COLOR_WHITE;       /* bright black */
        use_default_colors();
        init_pair(P_DIM, (short)dim, -1);
        init_pair(P_RX, COLOR_GREEN, -1);
        init_pair(P_TX, COLOR_CYAN, -1);
        init_pair(P_ERR, COLOR_RED, -1);
        init_pair(P_WARN, COLOR_YELLOW, -1);
        init_pair(P_TITLE, COLOR_BLACK, COLOR_CYAN);
        init_pair(P_EVT, COLOR_MAGENTA, -1);
    }

    snprintf(T.name, sizeof(T.name), "%s", name);
    snprintf(T.where, sizeof(T.where), "%s", where);
    T.cmds = commands;
    ring_init(&T.chat, CHAT_MAX);
    ring_init(&T.evt, EVT_MAX);
    hist_load();
    T.hist_pos = T.hist_n;
    T.want_col = -1;
    if (log_path)
        T.log = fopen(log_path, "a");

    /* from here on the app's printf lands in the panes */
    fflush(stdout);
    fflush(stderr);
    T.orig_out = stdout;
    T.orig_err = stderr;
    T.cap_err.is_err = 1;
    T.cap_out_f = fopencookie(&T.cap_out, "w", io);
    T.cap_err_f = fopencookie(&T.cap_err, "w", io);
    if (!T.cap_out_f || !T.cap_err_f) {
        endwin();
        delscreen(T.scr);
        return -1;
    }
    setvbuf(T.cap_out_f, 0, _IOLBF, 0);
    setvbuf(T.cap_err_f, 0, _IONBF, 0);
    stdout = T.cap_out_f;
    stderr = T.cap_err_f;
    T.active = 1;

    signal(SIGTERM, on_term);
    signal(SIGHUP, on_term);
    signal(SIGSEGV, on_fatal);
    signal(SIGABRT, on_fatal);
    signal(SIGBUS, on_fatal);
    signal(SIGFPE, on_fatal);
    atexit(tui_shutdown);
    T.dirty = 1;
    draw();
    /* bracketed paste: a paste arrives marked, so its newlines are text
     * and not Enter (undone in tui_shutdown and on_fatal) */
    fputs("\033[?2004h", T.term_out);
    fflush(T.term_out);
    return 0;
}

int tui_active(void)
{
    return T.active;
}

int tui_cols(void)
{
    return T.active ? COLS : 0;
}

void tui_kind(int kind)
{
    if (!T.active)
        return;
    fflush(stdout);                 /* lines already printed keep theirs */
    T.tag = kind;
}

/* A payload that is mostly not text (a `bulk` test pattern, binary sent
 * by an older tool) shows as its size, not as a row of '?'. */
static int mostly_binary(const uint8_t *t, int len)
{
    int i, bad = 0;
    for (i = 0; i < len; i++)
        if ((t[i] < 32 && t[i] != '\t' && t[i] != '\n') || t[i] == 127)
            bad++;
    return len > 0 && bad * 10 > len;
}

int tui_msg(int kind, const char *who, const uint8_t *text, int len,
            int mark)
{
    tline_t l;
    if (!T.active)
        return 0;
    fflush(stdout);
    memset(&l, 0, sizeof(l));
    l.kind = kind;
    now_ts(l.ts);
    if (mark > TUI_MS_NONE && mark <= TUI_MS_FAILED) {
        /* the mark is set BEFORE the line is added: it widens the
         * prefix, and add_line counts the line's rows for a reader
         * scrolled back */
        l.mark = mark;
        l.id = ++T.msg_id > 0 ? T.msg_id : (T.msg_id = 1);
    }
    l.who = to_wcs(who, (int)strlen(who));
    if (mostly_binary(text, len)) {
        char b[64];
        snprintf(b, sizeof(b), "(binary, %d bytes)", len);
        l.text = to_wcs(b, (int)strlen(b));
    } else {
        l.text = to_wcs_nl((const char *)text, len, 1);
    }
    if (l.text) {
        add_line(&l);
        return l.id;
    }
    line_free(&l);
    return 0;
}

void tui_msg_state(int id, int mark)
{
    int i;
    if (!T.active || id <= 0 || mark <= TUI_MS_NONE || mark > TUI_MS_FAILED)
        return;
    for (i = 0; i < T.chat.n; i++) {     /* newest first: it is recent */
        tline_t *l = ring_newest(&T.chat, i);
        if (l->id != id)
            continue;
        if (l->mark != mark) {
            l->mark = mark;              /* same width: rows unchanged */
            T.dirty = 1;
            if (T.log) {
                char ts[9], b[256], w[64];
                now_ts(ts);
                to_utf8(l->text, (int)wcslen(l->text), b, (int)sizeof(b));
                to_utf8(l->who, (int)wcslen(l->who), w, (int)sizeof(w));
                fprintf(T.log, "%s %s %s: %s\n", ts, MARK_WORD[mark], w, b);
                fflush(T.log);
            }
        }
        return;
    }
}

void tui_status(const char *const *lines, int n)
{
    int i, changed = n != T.status_n;
    if (!T.active)
        return;
    if (n > STATUS_MAX)
        n = STATUS_MAX;
    for (i = 0; i < n; i++)
        if (strncmp(T.status[i], lines[i], STATUS_LEN - 1)) {
            snprintf(T.status[i], STATUS_LEN, "%s", lines[i]);
            changed = 1;
        }
    T.status_n = n;
    if (changed) {
        T.dirty = 1;
        g_s_dirty = 1;              /* re-cut the panel's rows */
    }
}

void tui_input_limit(int bytes)
{
    if (bytes != T.limit) {
        T.limit = bytes;
        T.dirty = 1;
    }
}

void tui_poll(void)
{
    static kin_t b[512];
    int n, i, any = 0;
    if (!T.active)
        return;
    fflush(stdout);
    /* what has arrived, in batches: a batch is judged whole, because a
     * paste the terminal did not bracket is told from typing by a CR
     * with more keys behind it */
    do {
        wint_t ch;
        int r;
        for (n = 0; n < 512 && (r = wget_wch(stdscr, &ch)) != ERR; n++) {
            b[n].r = r;
            b[n].ch = ch;
        }
        if (!n)
            break;
        any = 1;
        if (!T.pasting && burst_is_paste(b, n))
            paste_begin(2);
        for (i = 0; i < n; i++)
            feed(b[i].r, b[i].ch);
        if (T.pasting == 2)
            paste_finish();
    } while (n == 512);
    /* a bracketed paste whose end never came */
    if (T.pasting == 1 && mono() - T.paste_t > 2.0)
        paste_finish();
    if (g_term_sig) {
        g_term_sig = 0;
        queue_line("/quit");
    }
    if (any)
        T.dirty = 1;
    if (time(0) != T.last_clock) {  /* the title bar's clock */
        T.last_clock = time(0);
        T.dirty = 1;
    }
    /* typing redraws at once; output is batched to ~30 frames/s */
    if (T.dirty && (any || mono() - T.last_draw > 0.03))
        draw();
}

int tui_line(char *out, int cap)
{
    char *s;
    if (!T.active || !T.q_n)
        return 0;
    s = T.queue[T.q_head];
    T.q_head = (T.q_head + 1) % QUEUE_MAX;
    T.q_n--;
    snprintf(out, (size_t)cap, "%s", s);
    free(s);
    return 1;
}

void tui_shutdown(void)
{
    int i, n;
    if (!T.active)
        return;
    fflush(stdout);
    fflush(stderr);
    T.active = 0;
    endwin();
    fputs("\033[?2004l", T.term_out);     /* bracketed paste off */
    fflush(T.term_out);
    stdout = T.orig_out;
    stderr = T.orig_err;
    /* leave the end of the conversation on the terminal */
    n = T.chat.n < TAIL_LINES ? T.chat.n : TAIL_LINES;
    for (i = n - 1; i >= 0; i--) {
        tline_t *l = ring_newest(&T.chat, i);
        char b[16384];
        to_utf8(l->text, (int)wcslen(l->text), b, (int)sizeof(b));
        if (l->who) {
            char w[256], m[16] = "";
            to_utf8(l->who, (int)wcslen(l->who), w, (int)sizeof(w));
            if (l->mark > TUI_MS_NONE && l->mark <= TUI_MS_FAILED) {
                if (T.utf8)
                    to_utf8(&MARK_W[l->mark], 1, m, (int)sizeof(m) - 1);
                else
                    m[0] = MARK_A[l->mark], m[1] = 0;
                strcat(m, " ");
            }
            printf("%s %s%s: %s\n", l->ts, m, w, b);
        } else {
            printf("%s%s%s\n", l->ts, l->ts[0] ? " " : "", b);
        }
    }
    fflush(stdout);
    if (T.log)
        fclose(T.log);
    T.log = 0;
}

#endif /* TUI_NONE */
