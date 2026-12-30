/*
 * phxwatch.c — zero-polling kqueue(EVFILT_VNODE) directory watcher for phxboot.sh.
 *
 * Blocks in the kernel with zero timer wakeups until a file is created, modified,
 * or removed in the target directory (e.g. /Library/Logs/DiagnosticReports), then
 * exits 0 so the caller can check for new WindowServer crash/hang reports.
 *
 * Exit codes:
 *   0  directory event observed (or dir temporarily absent after 1 s backoff)
 *   1  fatal error or terminated by SIGTERM/SIGINT
 *   2  usage error
 */
#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/event.h>
#include <unistd.h>

static volatile sig_atomic_t g_stop = 0;
static void on_sig(int sig) { (void)sig; g_stop = 1; }

int main(int argc, char **argv)
{
    if (argc != 2 || !argv[1][0]) {
        fprintf(stderr, "usage: %s <directory>\n", argv[0]);
        return 2;
    }

    struct sigaction sa;
    sa.sa_handler = on_sig;
    sigemptyset(&sa.sa_mask);
    sa.sa_flags = 0;
    sigaction(SIGTERM, &sa, NULL);
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGHUP, &sa, NULL);

    int fd = open(argv[1], O_EVTONLY);
    if (fd < 0) {
        if (errno == ENOENT) {
            /* Directory momentarily missing during rotation; back off without busy-looping */
            sleep(1);
            return g_stop ? 1 : 0;
        }
        perror("phxwatch: open");
        return 1;
    }

    int kq = kqueue();
    if (kq < 0) {
        perror("phxwatch: kqueue");
        close(fd);
        return 1;
    }

    struct kevent ev;
    EV_SET(&ev, (uintptr_t)fd, EVFILT_VNODE, EV_ADD | EV_CLEAR,
           NOTE_WRITE | NOTE_EXTEND | NOTE_RENAME | NOTE_DELETE | NOTE_REVOKE,
           0, NULL);

    int rc = 0;
    for (;;) {
        struct kevent out;
        int n = kevent(kq, &ev, 1, &out, 1, NULL);
        if (n > 0) {
            if (out.fflags & (NOTE_DELETE | NOTE_RENAME | NOTE_REVOKE)) {
                /* Brief settle if the directory itself was rotated */
                usleep(200000);
            }
            rc = 0;
            break;
        }
        if (n < 0) {
            if (errno == EINTR) {
                if (g_stop) { rc = 1; break; }
                continue;
            }
            perror("phxwatch: kevent");
            rc = 1;
            break;
        }
    }

    close(kq);
    close(fd);
    return rc;
}
