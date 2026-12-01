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
void tui_msg(int k, const char *w, const uint8_t *t, int n)
{
    (void)k; (void)w; (void)t; (void)n;
}
void tui_status(const char *const *l, int n) { (void)l; (void)n; }
void tui_poll(void) {}
int tui_line(char *o, int c) { (void)o; (void)c; return 0; }
void tui_shutdown(void) {}

#else

#include <curses.h>
#include <locale.h>
#include <signal.h>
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
#define IN_MAX 1000         /* input line, characters */
#define HIST_MAX 1000
#define QUEUE_MAX 32        /* entered lines not yet taken by the app */
#define ROW_MAX 400         /* rows one chat line may wrap to */
#define TAIL_LINES 40       /* chat lines printed after leaving */

/* colour pairs */
enum { P_DIM = 1, P_RX, P_TX, P_ERR, P_WARN, P_TITLE, P_EVT };

typedef struct {
    int kind;
    char ts[9];          /* "HH:MM:SS", or "" */
    wchar_t *who;        /* chat messages: the speaker; else NULL */
    wchar_t *text;
} tline_t;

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
    int evt_mode;                   /* 0 small, 1 large, 2 hidden */
    wchar_t in[IN_MAX + 1];
    int in_len, in_cur, in_off;
    char *hist[HIST_MAX];
    int hist_n, hist_pos;
    wchar_t draft[IN_MAX + 1];
    int draft_len;
    char hist_path[512];
    char *queue[QUEUE_MAX];
    int q_head, q_n;
    int dirty;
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
 * otherwise drive this terminal. */
static wchar_t *to_wcs(const char *s, int len)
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
        if (c == L'\t') {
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
    int w = l->ts[0] ? 9 : 0;
    if (l->who)
        w += wswidth(l->who, (int)wcslen(l->who)) + 2;
    return w;
}

static int line_rows(const tline_t *l, int width, span_t *rows, int max)
{
    int pw = prefix_width(l), indent, n = 0, pos = 0;
    int len = (int)wcslen(l->text);
    indent = pw <= width / 3 ? pw : 2;
    if (!l->ts[0] && !l->who)
        indent = 2;                 /* a reply's own text: a small hang */
    do {
        int avail = (n == 0 ? width - pw : width - indent), w = 0, end = pos,
            brk = -1;
        if (avail < 8)
            avail = 8;
        while (end < len && w + cw(l->text[end]) <= avail) {
            w += cw(l->text[end]);
            if (l->text[end] == L' ')
                brk = end;
            end++;
        }
        if (end < len && brk > pos && brk - pos >= avail / 2)
            end = brk + 1;          /* break after the space */
        if (rows && n < max) {
            rows[n].start = pos;
            rows[n].end = end;
        }
        n++;
        pos = end;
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
    int pw = prefix_width(l), x = 0;
    int indent = pw <= width / 3 ? pw : 2;
    if (!l->ts[0] && !l->who)
        indent = 2;
    if (r == 0) {
        if (l->ts[0]) {
            attron(COLOR_PAIR(P_DIM));
            mvaddstr(y, 0, l->ts);
            attroff(COLOR_PAIR(P_DIM));
            x = 9;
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
                l->kind == TUI_TXMSG ? ">>" : "<<", w, b);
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
        /* scrolled back: keep the view where the reader left it */
        T.scroll += line_rows(l, COLS > 0 ? COLS : 80, 0, ROW_MAX);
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

/* ---------------- input ---------------- */

static void queue_line(const char *s)
{
    if (T.q_n == QUEUE_MAX)
        return;
    T.queue[(T.q_head + T.q_n) % QUEUE_MAX] = strdup(s);
    T.q_n++;
}

static void hist_load(void)
{
    const char *home = getenv("HOME");
    const char *over = getenv("OFDM_CONSOLE_HISTORY");
    FILE *f;
    char line[4096];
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
    while (fgets(line, sizeof(line), f)) {
        size_t n = strcspn(line, "\n");
        line[n] = 0;
        if (!n)
            continue;
        if (T.hist_n == HIST_MAX) {
            free(T.hist[0]);
            memmove(T.hist, T.hist + 1, (HIST_MAX - 1) * sizeof(char *));
            T.hist_n--;
        }
        T.hist[T.hist_n++] = strdup(line);
    }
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

static void in_set(const wchar_t *w, int n)
{
    if (n > IN_MAX)
        n = IN_MAX;
    wmemcpy(T.in, w, (size_t)n);
    T.in_len = T.in_cur = n;
    T.in[n] = 0;
}

static void in_set_utf8(const char *s)
{
    wchar_t *w = to_wcs(s, (int)strlen(s));
    if (w) {
        in_set(w, (int)wcslen(w));
        free(w);
    }
}

/* Up/Down: history, filtered by what was typed before the first Up
 * (type "/send" then Up to walk only the sends) */
static void hist_move(int dir)
{
    char prefix[4096];
    int i;
    if (T.hist_pos == T.hist_n) {
        wmemcpy(T.draft, T.in, (size_t)T.in_len);
        T.draft_len = T.in_len;
    }
    to_utf8(T.draft, T.draft_len, prefix, (int)sizeof(prefix));
    for (i = T.hist_pos + dir; i >= 0 && i < T.hist_n; i += dir)
        if (!strncmp(T.hist[i], prefix, strlen(prefix)))
            break;
    if (i < 0)
        return;                     /* nothing older: stay */
    if (i >= T.hist_n) {
        T.hist_pos = T.hist_n;
        in_set(T.draft, T.draft_len);
        return;
    }
    T.hist_pos = i;
    in_set_utf8(T.hist[i]);
}

static void submit(void)
{
    char s[IN_MAX * 4 + 1];
    to_utf8(T.in, T.in_len, s, (int)sizeof(s));
    T.in_len = T.in_cur = T.in_off = 0;
    T.in[0] = 0;
    T.hist_pos = T.hist_n;
    T.scroll = 0;                   /* back to the conversation */
    T.unseen = 0;
    if (!s[0])
        return;
    hist_add(s);
    T.hist_pos = T.hist_n;
    queue_line(s);
}

static void complete(void)
{
    char word[64];
    const char *only = 0;
    int i, n = 0, wl, common = -1;
    if (!T.cmds || T.in_len < 1 || T.in[0] != L'/')
        return;
    for (i = 1; i < T.in_cur; i++)
        if (T.in[i] == L' ')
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
        wchar_t w[IN_MAX + 1];
        int k = 0, j;
        w[k++] = L'/';
        for (j = 0; j < common && k < IN_MAX; j++)
            w[k++] = (wchar_t)(unsigned char)only[j];
        if (n == 1 && k < IN_MAX)
            w[k++] = L' ';
        for (j = T.in_cur; j < T.in_len && k < IN_MAX; j++)
            w[k++] = T.in[j];
        in_set(w, k);
        T.in_cur = (n == 1 ? 2 : 1) + common;
        if (T.in_cur > T.in_len)
            T.in_cur = T.in_len;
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
            T.in_cur = 0;
        else
            T.scroll = 1 << 30;     /* empty line: the top of the chat */
        break;
    case KEY_END:
        if (T.in_len) {
            T.in_cur = T.in_len;
        } else {
            T.scroll = 0;           /* empty line: back to the bottom */
            T.unseen = 0;
        }
        break;
    case KEY_UP:
        hist_move(-1);
        break;
    case KEY_DOWN:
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
        if (T.in_cur > 0) {
            wmemmove(T.in + T.in_cur - 1, T.in + T.in_cur,
                     (size_t)(T.in_len - T.in_cur + 1));
            T.in_cur--;
            T.in_len--;
        }
        break;
    case KEY_DC:
        if (T.in_cur < T.in_len) {
            wmemmove(T.in + T.in_cur, T.in + T.in_cur + 1,
                     (size_t)(T.in_len - T.in_cur));
            T.in_len--;
        }
        break;
    case KEY_ENTER:
        submit();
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
    case L'\n':
        submit();
        return;
    case 3:                         /* Ctrl-C: clear the line, or leave */
        if (T.in_len) {
            T.in_len = T.in_cur = 0;
            T.in[0] = 0;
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
    case 1: T.in_cur = 0; return;                       /* Ctrl-A */
    case 5: T.in_cur = T.in_len; return;                /* Ctrl-E */
    case 2: key_special(KEY_LEFT); return;              /* Ctrl-B */
    case 6: key_special(KEY_RIGHT); return;             /* Ctrl-F */
    case 11:                                            /* Ctrl-K */
        T.in_len = T.in_cur;
        T.in[T.in_len] = 0;
        return;
    case 21:                                            /* Ctrl-U */
        wmemmove(T.in, T.in + T.in_cur, (size_t)(T.in_len - T.in_cur + 1));
        T.in_len -= T.in_cur;
        T.in_cur = 0;
        return;
    case 23: {                                          /* Ctrl-W */
        int k = T.in_cur;
        while (k > 0 && T.in[k - 1] == L' ')
            k--;
        while (k > 0 && T.in[k - 1] != L' ')
            k--;
        wmemmove(T.in + k, T.in + T.in_cur, (size_t)(T.in_len - T.in_cur + 1));
        T.in_len -= T.in_cur - k;
        T.in_cur = k;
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
    if (c < 32 || iswcntrl((wint_t)c) || T.in_len >= IN_MAX)
        return;
    wmemmove(T.in + T.in_cur + 1, T.in + T.in_cur,
             (size_t)(T.in_len - T.in_cur + 1));
    T.in[T.in_cur++] = c;
    T.in_len++;
}

/* ---------------- drawing ---------------- */

static int L_title, L_status0, L_status_n, L_evt_sep, L_evt0, L_evt_n,
    L_chat_sep, L_chat0, L_chat_n, L_input;

static void layout(void)
{
    int H = LINES, want_evt, rest;
    L_title = 0;
    L_status0 = 1;
    L_status_n = T.status_n;
    if (L_status_n > H / 3)
        L_status_n = H / 3;
    want_evt = T.evt_mode == 0 ? 5 : T.evt_mode == 1 ? H / 3 : 0;
    L_input = H - 1;
    /* rows left for the chat once title, status, the two separators and
     * the input line are placed; the events pane gives way first */
    rest = H - 1 - L_status_n - 1 - 1 - 1;
    if (want_evt > rest - 4)
        want_evt = rest - 4 > 0 ? rest - 4 : 0;
    L_evt_sep = L_status0 + L_status_n;
    L_evt0 = L_evt_sep + 1;
    L_evt_n = want_evt;
    L_chat_sep = L_evt0 + L_evt_n;
    L_chat0 = L_chat_sep + 1;
    L_chat_n = L_input - L_chat0;
    if (L_chat_n < 1) {             /* a tiny terminal: chat first */
        L_status_n = 0;
        L_evt_sep = 1;
        L_evt0 = 2;
        L_evt_n = 0;
        L_chat_sep = 2;
        L_chat0 = 3;
        L_chat_n = L_input - L_chat0;
    }
}

static int chat_rows_avail(void)
{
    return L_chat_n > 0 ? L_chat_n : 1;
}

static void sep_line(int y, const char *label, const char *right,
                     attr_t ra)
{
    attron(COLOR_PAIR(P_DIM));
    mvhline(y, 0, ACS_HLINE, COLS);
    if (label)
        mvprintw(y, 2, " %s ", label);
    attroff(COLOR_PAIR(P_DIM));
    if (right && (int)strlen(right) + 4 < COLS) {
        attron(ra);
        mvprintw(y, COLS - (int)strlen(right) - 3, " %s ", right);
        attroff(ra);
    }
}

static void draw_title(void)
{
    char left[512], clock[16];
    const char *dot = T.utf8 ? " \xc2\xb7 " : " | ";
    time_t t = time(0);
    struct tm tm;
    wchar_t *w;
    localtime_r(&t, &tm);
    snprintf(clock, sizeof(clock), "%02d:%02d:%02d ", tm.tm_hour, tm.tm_min,
             tm.tm_sec);
    snprintf(left, sizeof(left), " ofdm_console%s%s%s%s", dot, T.name, dot,
             T.where);
    attron(COLOR_PAIR(P_TITLE) | A_BOLD);
    mvhline(L_title, 0, ' ', COLS);
    w = to_wcs(left, (int)strlen(left));
    if (w) {
        put_wcs(L_title, 0, w, (int)wcslen(w), COLS - 10,
                COLOR_PAIR(P_TITLE) | A_BOLD);
        free(w);
    }
    attron(COLOR_PAIR(P_TITLE) | A_BOLD);
    if (COLS > 30)
        mvaddstr(L_title, COLS - (int)strlen(clock), clock);
    attroff(COLOR_PAIR(P_TITLE) | A_BOLD);
}

static void draw_status(void)
{
    int i;
    for (i = 0; i < L_status_n; i++) {
        const char *s = T.status[i];
        int x = 1;
        attr_t a = A_NORMAL;
        move(L_status0 + i, 0);
        while (*s && x < COLS) {
            const char *e;
            wchar_t *w;
            if (*s == '\x01' && s[1]) {
                switch (s[1]) {
                case 'l': a = COLOR_PAIR(P_DIM); break;
                case 'v': a = A_BOLD; break;
                case 'g': a = COLOR_PAIR(P_RX) | A_BOLD; break;
                case 'w': a = COLOR_PAIR(P_WARN) | A_BOLD; break;
                case 'e': a = COLOR_PAIR(P_ERR) | A_BOLD; break;
                case 'c': a = COLOR_PAIR(P_TX) | A_BOLD; break;
                default:  a = A_NORMAL; break;
                }
                s += 2;
                continue;
            }
            e = strchr(s, '\x01');
            if (!e)
                e = s + strlen(s);
            w = to_wcs(s, (int)(e - s));
            if (w) {
                int n = (int)wcslen(w);
                put_wcs(L_status0 + i, x, w, n, COLS - x, a);
                x += wswidth(w, n);
                free(w);
            }
            s = e;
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

static void draw_events(void)
{
    int i;
    char right[64];
    snprintf(right, sizeof(right), "%s",
             T.evt_mode == 2 ? "hidden: F2 or Ctrl-T shows it"
                             : "F2/Ctrl-T: size");
    sep_line(L_evt_sep, "events", right, COLOR_PAIR(P_DIM));
    for (i = 0; i < L_evt_n && i < T.evt.n; i++) {
        tline_t *l = ring_newest(&T.evt, i);
        int y = L_evt0 + L_evt_n - 1 - i, x = 0;
        attr_t a = l->kind == TUI_DEBUG ? COLOR_PAIR(P_DIM)
                                        : COLOR_PAIR(P_EVT);
        if (evt_warn(l->text))
            a = COLOR_PAIR(P_WARN);
        if (l->ts[0]) {
            attron(COLOR_PAIR(P_DIM));
            mvaddstr(y, 0, l->ts);
            attroff(COLOR_PAIR(P_DIM));
            x = 9;
        }
        put_wcs(y, x, l->text, (int)wcslen(l->text), COLS - x, a);
    }
}

typedef struct { const tline_t *l; int r; span_t s; } vrow_t;

static void draw_chat(void)
{
    static vrow_t *rows;
    static int rows_cap;
    span_t sp[ROW_MAX];
    int need, total = 0, i, first;
    char right[96];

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
        snprintf(right, sizeof(right), "scrolled back %d row%s%s%s",
                 T.scroll, T.scroll == 1 ? "" : "s",
                 T.unseen ? ", new below" : "", ": PgDn or End");
        sep_line(L_chat_sep, "chat", right, COLOR_PAIR(P_WARN) | A_BOLD);
    } else {
        sep_line(L_chat_sep, "chat",
                 "PgUp/PgDn scroll  Up/Down history  Tab completes",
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

static void draw_input(void)
{
    int avail = COLS - 3, w;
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
    /* keep the cursor in view */
    if (T.in_off > T.in_cur)
        T.in_off = T.in_cur;
    while (wswidth(T.in + T.in_off, T.in_cur - T.in_off) > avail)
        T.in_off++;
    put_wcs(L_input, 2, T.in + T.in_off, T.in_len - T.in_off, avail,
            A_NORMAL);
    w = wswidth(T.in + T.in_off, T.in_cur - T.in_off);
    move(L_input, 2 + w);
}

static void draw(void)
{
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
            { "\033[12~", KEY_F(2) }, { "\033[[B", KEY_F(2) } };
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
    return 0;
}

int tui_active(void)
{
    return T.active;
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

void tui_msg(int kind, const char *who, const uint8_t *text, int len)
{
    tline_t l;
    if (!T.active)
        return;
    fflush(stdout);
    memset(&l, 0, sizeof(l));
    l.kind = kind;
    now_ts(l.ts);
    l.who = to_wcs(who, (int)strlen(who));
    if (mostly_binary(text, len)) {
        char b[64];
        snprintf(b, sizeof(b), "(binary, %d bytes)", len);
        l.text = to_wcs(b, (int)strlen(b));
    } else {
        /* a newline in a message wraps like any other space */
        char *c = malloc((size_t)len + 1);
        int i;
        if (c) {
            for (i = 0; i < len; i++)
                c[i] = text[i] == '\n' ? ' ' : (char)text[i];
            l.text = to_wcs(c, len);
            free(c);
        }
    }
    if (l.text)
        add_line(&l);
    else
        line_free(&l);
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
    if (changed)
        T.dirty = 1;
}

void tui_poll(void)
{
    wint_t ch;
    int r, any = 0;
    if (!T.active)
        return;
    fflush(stdout);
    while ((r = wget_wch(stdscr, &ch)) != ERR) {
        if (r == KEY_CODE_YES)
            key_special((int)ch);
        else
            key_char((wchar_t)ch);
        any = 1;
    }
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
    stdout = T.orig_out;
    stderr = T.orig_err;
    /* leave the end of the conversation on the terminal */
    n = T.chat.n < TAIL_LINES ? T.chat.n : TAIL_LINES;
    for (i = n - 1; i >= 0; i--) {
        tline_t *l = ring_newest(&T.chat, i);
        char b[16384];
        to_utf8(l->text, (int)wcslen(l->text), b, (int)sizeof(b));
        if (l->who) {
            char w[256];
            to_utf8(l->who, (int)wcslen(l->who), w, (int)sizeof(w));
            printf("%s %s: %s\n", l->ts, w, b);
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
