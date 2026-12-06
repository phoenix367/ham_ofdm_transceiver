/* tui.h -- ofdm_console's full-screen mode (ncursesw).
 *
 * The screen is split in two: the upper part is the station's live
 * status (redrawn as it changes) over a pane of link events and debug
 * output; the lower part is the chat -- messages sent and received in
 * their own colours, with scrollback -- above a line editor with history.
 *
 * Only on a terminal. tui_init() is called only when stdin AND stdout
 * are TTYs, because scripts pipe the console and parse its plain output,
 * which must stay byte-identical (smoke_test.sh, the drive-boards runs).
 * Built without ncursesw (Makefile: no pkg-config ncursesw) this is a
 * stub whose tui_init() always refuses, and the console runs plain.
 *
 * How output reaches the panes: once active, stdout and stderr are
 * replaced by streams that cut what the app prints into lines and file
 * each line by the KIND set with tui_kind() when its first character
 * was printed (TUI_SYS when none was set). The app's "> " prompts are
 * dropped -- the input line is the prompt. So most of the app keeps
 * printing exactly what it prints in plain mode; only the classification
 * is added, plus tui_msg() for the chat messages themselves. */
#ifndef TUI_H
#define TUI_H

#include <stdint.h>

enum {
    TUI_SYS,    /* command replies and notices: chat pane, plain colour */
    TUI_EVENT,  /* link activity (frames keyed, board log): events pane */
    TUI_DEBUG,  /* the diagnostic stream: events pane, dim */
    TUI_RX,     /* something arrived (file, broadcast, beacon): chat */
    TUI_TX,     /* something queued or sent (file, broadcast): chat */
    TUI_ERR,    /* an error: chat, red. Everything on stderr is one */
    TUI_RXMSG,  /* a received chat message (tui_msg) */
    TUI_TXMSG   /* a sent chat message (tui_msg) */
};

/* Status-line markup: tui_status() lines may switch colour with these
 * (adjacent string literals: TUI_L "rung " TUI_V "%d"). OCTAL escapes on
 * purpose: a hex escape eats every hex digit after it, so "\x01c" is ONE
 * byte, 0x1C -- cyan and red drew as '?' and never coloured anything. */
#define TUI_N "\001n"   /* normal */
#define TUI_L "\001l"   /* a label: dim */
#define TUI_V "\001v"   /* a value: bold */
#define TUI_G "\001g"   /* good: green */
#define TUI_W "\001w"   /* attention: yellow */
#define TUI_E "\001e"   /* bad: red */
#define TUI_C "\001c"   /* ours / outgoing: cyan */

/* Take over the terminal. `name` and `where` go in the title bar;
 * `log_path` (may be NULL) receives every line, both panes, as plain
 * text; `commands` is the NULL-terminated list Tab completes after "/".
 * Returns 0 when active, -1 (nothing changed) when the terminal cannot
 * be driven or the build has no ncursesw. */
int tui_init(const char *name, const char *where, const char *log_path,
             const char *const *commands);
int tui_active(void);

/* Classify what is printed next (lines whose first character comes
 * after this call); TUI_SYS ends a classification. */
void tui_kind(int kind);

/* A sent message's delivery mark, shown right after its time the way a
 * messenger shows its ticks: queued (in the station's queue), sending
 * (on the air, awaiting the peer's acknowledgment), delivered (the peer
 * holds all of it), failed (given up on, or refused). One character
 * each -- see MARK_* in tui.c. */
enum {
    TUI_MS_NONE,        /* no mark (received messages, untracked ones) */
    TUI_MS_QUEUED,
    TUI_MS_SENDING,
    TUI_MS_DELIVERED,
    TUI_MS_FAILED
};

/* A chat message, sent (TUI_TXMSG) or received (TUI_RXMSG), from `who`.
 * The text is sanitised (control characters, invalid UTF-8) except that
 * a newline breaks the line; a payload that is mostly not text shows as
 * its size. `mark` (TUI_MS_*) is the delivery mark it starts with; with
 * one, the return value is an id for tui_msg_state(), else 0 (always 0
 * when the full-screen mode is not active). */
int tui_msg(int kind, const char *who, const uint8_t *text, int len,
            int mark);

/* Move message `id`'s mark to `mark`. An id no longer in the scrollback
 * is ignored. Written to the log file as its own line. */
void tui_msg_state(int id, int mark);

/* The longest line the input field holds: bytes of UTF-8 with every
 * collapsed paste expanded. A tui_line() buffer needs one more. */
#define TUI_INPUT_MAX 8192

/* The largest MESSAGE the station takes, in bytes. A chat line (one not
 * starting with '/') is held to it: typing stops there, a paste is cut
 * to fit, and Enter refuses a line that has outgrown it -- the limit can
 * shrink under typed text (a board learns its peer's). 0 = only
 * TUI_INPUT_MAX. Cheap: call it on every pass. */
void tui_input_limit(int bytes);

/* Replace the status panel: n lines with TUI_* markup. Redrawn only if
 * something changed. A line is a label padded to 8 columns, then fields
 * separated by two or more spaces: on a screen too narrow for it the
 * line wraps between fields, its next rows under the first field. Keep
 * double spaces out of a value (a "%3.0f" pad would be a field break). */
void tui_status(const char *const *lines, int n);

/* The screen's width in columns, which follows the terminal as it is
 * resized; 0 when the full-screen mode is not active. */
int tui_cols(void);

/* Read the keyboard and redraw; call on every pass of the main loop. */
void tui_poll(void);

/* The next line the user entered (UTF-8; it may hold newlines, and a
 * collapsed paste comes back whole): 1, or 0 for none. `cap` should be
 * TUI_INPUT_MAX + 1. Ctrl-C or Ctrl-D on an empty line, and
 * SIGTERM/SIGHUP, enter "/quit". */
int tui_line(char *out, int cap);

/* Give the terminal back (also runs at exit): the screen is restored and
 * the chat's last lines are printed so the conversation stays visible. */
void tui_shutdown(void);

#endif
