/* Board-side check of who feeds the watchdog when its owner closes it, exits or
 * crashes, also while a child or another process has the device open.
 * Build: make -f .../wdt_handoff_board.mk OUT=<dir>.
 *
 * wdt-handoff-board.elf safe       about 2 minutes, must not reset the board;
 *                                  ends with "WDT_HANDOFF failures=0"
 * wdt-handoff-board.elf reset-<n>  one case each, listed without an argument;
 *                                  must print WDT_EXPECT_RESET and then reset
 *                                  the board. "WDT_FAIL no reset" is a failure.
 * The same rules on a host: test_wdt_handoff.py. */
#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>
#include "drv_wdt.h"

#define DEVICE "/dev/watchdog1"
#define WDT_START            _IOW('W', 1, int)
#define WDT_KEEPALIVE        _IOW('W', 2, int)
#define WDT_SET_TIMEOUT      _IOW('W', 3, int)
#define WDT_GET_TIMEOUT      _IOW('W', 4, int)
#define WDT_SET_AUTO_HANDOFF _IOW('W', 7, int)
#define WDT_RELEASE          _IO('W', 8)

#define TIMEOUT 2        /* of the owner; the kernel has 20 */
#define PAST_TIMEOUT 4

static const char *program;
static int failures;
#define CHECK(x) do { if (!(x)) { failures++; printf("WDT_FAIL %s:%d %s errno=%d\n", __func__, __LINE__, #x, errno); } } while (0)

static double now(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec + t.tv_nsec / 1e9;
}
static void wait_s(double seconds)
{
    for (double end = now() + seconds; now() < end;) usleep(50000);
}
static void crash(void)
{
    fflush(stdout);
    kill(getpid(), SIGKILL);
    for (;;) pause();
}

static int own(int handoff)
{
    return wdt_set_timeout(TIMEOUT) || wdt_start() || wdt_set_auto_handoff(handoff) ? -1 : 0;
}
static int fails(int fd, int cmd, void *arg, int error)
{
    errno = 0;
    return ioctl(fd, cmd, arg) == -1 && errno == error;
}
/* None of this may restart the counter unless the caller can own the watchdog. */
static int all_refused(int fd)
{
    int on = 1, off = 0;
    uint32_t sec = 60;
    return fails(fd, WDT_START, NULL, EBUSY) && fails(fd, WDT_KEEPALIVE, NULL, EBUSY) &&
           fails(fd, WDT_SET_TIMEOUT, &sec, EBUSY) && fails(fd, WDT_SET_AUTO_HANDOFF, &on, EBUSY) &&
           fails(fd, WDT_SET_AUTO_HANDOFF, &off, EBUSY) && fails(fd, WDT_RELEASE, NULL, EBUSY);
}
static unsigned timeout_of(int fd)
{
    uint64_t sec = 0;
    return ioctl(fd, WDT_GET_TIMEOUT, &sec) == 0 ? (unsigned)sec : 0;
}

/* What an owner does, in a process of its own. */
static void closes(void) { CHECK(own(1) == 0); CHECK(wdt_close() == 0); wait_s(PAST_TIMEOUT); }
static void restores_and_closes(void)
{
    CHECK(own(0) == 0);
    CHECK(wdt_set_auto_handoff(2) == -1 && wdt_set_auto_handoff(-1) == -1);
    CHECK(wdt_set_auto_handoff(1) == 0 && wdt_close() == 0);
    wait_s(PAST_TIMEOUT);
}
static void crashes(void) { CHECK(own(1) == 0); if (failures) exit(1); crash(); }
static void exits(void) { CHECK(own(1) == 0); }
static void crashes_with_child(void)
{
    CHECK(own(1) == 0);
    pid_t child = fork();
    if (child == 0) { sleep(PAST_TIMEOUT + 1); _exit(0); }
    CHECK(child > 0);
    if (failures) exit(1);
    crash();
}
/* The child has the owner's HAL handle, but not the watchdog. */
static void has_child(void)
{
    int status = -1;
    CHECK(own(0) == 0);
    pid_t child = fork();
    if (child == 0) _exit(wdt_feed() == -1 && wdt_set_auto_handoff(1) == -1 && wdt_close() == 0 ? 0 : 1);
    CHECK(child > 0 && waitpid(child, &status, 0) == child && status == 0);
    for (int i = 0; i < PAST_TIMEOUT; ++i) { CHECK(wdt_feed() == 0); sleep(1); }
    CHECK(wdt_set_auto_handoff(1) == 0 && wdt_close() == 0);
}
/* The next program keeps the pid, but does not get the watchdog or its policy. */
static void execs(int handoff, const char *mode)
{
    CHECK(own(handoff) == 0);
    if (failures) exit(1);
    fflush(stdout);
    execl(program, "wdt", mode, (char *)NULL);
    CHECK(!"exec");
}
static void execs_idle(void) { execs(1, "idle"); }
static void execs_owner(void) { execs(1, "restart"); }
/* run() checks that the kernel feeds after the owner has gone, before and after
 * its parent waits for it. */
static void run(const char *name, void (*owner)(void), int shared)
{
    int before = failures, status = -1, fd = -1;

    if (shared) { fd = open(DEVICE, O_RDWR); CHECK(fd >= 0); }
    fflush(stdout);
    pid_t pid = fork();
    if (pid == 0) {
        if (shared) close(fd);
        failures = 0;
        owner();
        fflush(stdout);
        _exit(failures ? 1 : 0);
    }
    CHECK(pid > 0);
    wait_s(PAST_TIMEOUT);
    if (!shared) fd = open(DEVICE, O_RDWR);
    /* The one that feeds in this time has the watchdog until it closes. */
    if (owner != has_child) CHECK(timeout_of(fd) >= 20);
    CHECK(waitpid(pid, &status, 0) == pid);
    if (WIFEXITED(status)) CHECK(WEXITSTATUS(status) == 0);
    CHECK(timeout_of(fd) >= 20);
    /* It is free: this process can take it, and give it back. */
    CHECK(ioctl(fd, WDT_START, NULL) == 0 && ioctl(fd, WDT_RELEASE, NULL) == 0);
    close(fd);
    printf("%s %s%s\n", failures == before ? "WDT_PASS" : "WDT_FAIL", name, shared ? " (shared)" : "");
}

/* The last close is not the owner's, which goes on and may feed. */
static void foreign_close(int handoff)
{
    int before = failures, status = -1, other = open(DEVICE, O_RDWR), ready[2], closed[2];
    char c = 0;

    CHECK(other >= 0 && pipe(ready) == 0 && pipe(closed) == 0);
    fflush(stdout);
    pid_t pid = fork();
    if (pid == 0) {
        int on = 1, fd = open(DEVICE, O_RDWR);
        uint32_t sec = TIMEOUT;
        failures = 0;
        close(other); close(ready[0]); close(closed[1]);
        CHECK(ioctl(fd, WDT_SET_TIMEOUT, &sec) == 0 && ioctl(fd, WDT_START, NULL) == 0);
        CHECK(ioctl(fd, WDT_SET_AUTO_HANDOFF, &handoff) == 0);
        close(fd);
        CHECK(write(ready[1], "r", 1) == 1 && read(closed[0], &c, 1) == 1);
        fd = open(DEVICE, O_RDWR);
        for (int i = 0; i < PAST_TIMEOUT; ++i) { CHECK(ioctl(fd, WDT_KEEPALIVE, NULL) == 0); sleep(1); }
        CHECK(ioctl(fd, WDT_SET_AUTO_HANDOFF, &on) == 0 && ioctl(fd, WDT_RELEASE, NULL) == 0);
        close(fd);
        fflush(stdout);
        _exit(failures ? 1 : 0);
    }
    close(ready[1]); close(closed[0]);
    CHECK(pid > 0 && read(ready[0], &c, 1) == 1);
    CHECK(all_refused(other));
    close(other);
    other = open(DEVICE, O_RDWR);
    CHECK(all_refused(other));
    close(other);
    CHECK(write(closed[1], "c", 1) == 1);
    CHECK(waitpid(pid, &status, 0) == pid && WIFEXITED(status) && WEXITSTATUS(status) == 0);
    close(ready[0]); close(closed[1]);
    printf("%s foreign last close, handoff %d\n", failures == before ? "WDT_PASS" : "WDT_FAIL", handoff);
}

/* Kills an owner when the pid counter is just below its pid, and starts a
 * process that gets this pid before the driver looks for the owner. The caller
 * has the device open, so that no close tells the driver. */
static pid_t reuse_pid(int handoff, int fd, void (*heir)(int fd))
{
    int status;
    double start = now();
    pid_t pid, owner, before = fork();

    /* Its pid is free again when the counter comes round, unlike our own. */
    if (before == 0) _exit(0);
    CHECK(before > 0 && waitpid(before, &status, 0) == before);
    owner = fork();
    if (owner == 0) {
        if (own(handoff) != 0) _exit(1);
        for (;;) { wdt_feed(); usleep(200000); }
    }
    if (owner != before + 1) {
        CHECK(!"consecutive pids");
        if (owner > 0) kill(owner, SIGKILL);
        exit(1);
    }
    do {
        pid = fork();
        if (pid == 0) _exit(0);
        if (pid < 0 || waitpid(pid, &status, 0) != pid) { CHECK(!"fork"); break; }
    } while (pid != before);
    printf("pids went round in %.1f s\n", now() - start);
    fflush(stdout);
    CHECK(waitpid(owner, &status, WNOHANG) == 0 && all_refused(fd));

    kill(owner, SIGKILL);
    CHECK(waitpid(owner, &status, 0) == owner);
    pid = fork();
    if (pid == 0) { heir(fd); fflush(stdout); _exit(0); }
    CHECK(pid == owner);
    return pid;
}
static void lives_on(int fd) { (void)fd; wait_s(PAST_TIMEOUT); }
static void pid_reuse(void)
{
    int before = failures, status, fd = open(DEVICE, O_RDWR);
    pid_t pid = reuse_pid(1, fd, lives_on);

    CHECK(waitpid(pid, &status, 0) == pid && timeout_of(fd) >= 20);
    CHECK(ioctl(fd, WDT_START, NULL) == 0 && ioctl(fd, WDT_RELEASE, NULL) == 0);
    close(fd);
    printf("%s pid of a dead owner used again\n", failures == before ? "WDT_PASS" : "WDT_FAIL");
}

/* A timeout of 0 would reset the board within 3 ms. It is refused, and does not
 * make this process the owner. */
static void arguments(void)
{
    int before = failures, handoff = 2, fd = open(DEVICE, O_RDWR);
    uint32_t sec = 0;

    CHECK(fails(fd, WDT_SET_TIMEOUT, &sec, EINVAL) && wdt_set_timeout(0) == -1);
    CHECK(fails(fd, WDT_RELEASE, NULL, EBUSY));
    CHECK(fails(fd, WDT_SET_AUTO_HANDOFF, &handoff, EINVAL) && fails(fd, _IO('W', 99), NULL, EINVAL));
    CHECK(timeout_of(fd) >= 20 && wdt_close() == 0);
    close(fd);
    printf("%s arguments\n", failures == before ? "WDT_PASS" : "WDT_FAIL");
}

static int safe(void)
{
    arguments();
    for (int shared = 0; shared <= 1; ++shared) {
        run("close", closes, shared);
        run("handoff off, on, close", restores_and_closes, shared);
        run("crash", crashes, shared);
        run("exit without close", exits, shared);
        run("child of the owner", has_child, shared);
    }
    run("crash, child has the handle", crashes_with_child, 0);
    wait_s(2); /* until that child has gone */
    for (int shared = 0; shared <= 1; ++shared) {
        run("execve", execs_idle, shared);
        run("execve, starts it again", execs_owner, shared);
    }
    foreign_close(0);
    foreign_close(1);
    pid_reuse();
    wait_s(PAST_TIMEOUT);
    printf("WDT_HANDOFF failures=%d\n", failures);
    return failures != 0;
}

/* From here on, the countdown must go on whatever others do. */
static void observe(double start, int fd)
{
    printf("WDT_EXPECT_RESET within %d s\n", 2 * TIMEOUT);
    while (now() - start < 3 * TIMEOUT) {
        int own_fd = fd >= 0 ? -1 : open(DEVICE, O_RDWR);
        int refused = all_refused(fd >= 0 ? fd : own_fd);
        if (own_fd >= 0) close(own_fd);
        printf("%s at %.1f s\n", refused ? "refused" : "WDT_FAIL taken over", now() - start);
        fflush(stdout);
        usleep(500000);
    }
    printf("WDT_FAIL no reset\n");
}
static void hangs0(void) { CHECK(own(0) == 0); wait_s(1000); }
static void crashes0(void) { CHECK(own(0) == 0); crash(); }
static void closes0(void) { CHECK(own(0) == 0); CHECK(wdt_close() == 0); wait_s(1000); }
static void exits0(void) { CHECK(own(0) == 0); }
static void execs0(void) { execs(0, "refused"); }
static const struct { const char *name; void (*owner)(void); int shared; } resets[] = {
    { "reset-crash", crashes0, 0 }, { "reset-crash-shared", crashes0, 1 },
    { "reset-close", closes0, 0 },  { "reset-close-shared", closes0, 1 },
    { "reset-exec", execs0, 0 },   { "reset-exec-shared", execs0, 1 },
    { "reset-exit", exits0, 0 },    { "reset-hang", hangs0, 0 },
};

static int reset(unsigned i)
{
    int fd = resets[i].shared ? open(DEVICE, O_RDWR) : -1, status;
    double start = now();
    pid_t pid = fork();
    if (pid == 0) {
        if (fd >= 0) close(fd);
        resets[i].owner();
        fflush(stdout);
        _exit(0);
    }
    if (resets[i].owner == crashes0 || resets[i].owner == exits0) waitpid(pid, &status, 0);
    else usleep(500000);
    observe(start, fd);
    return 1;
}

static void takes_over(int fd) { observe(now(), fd); }
static int reset_pid_reuse(void)
{
    int fd = open(DEVICE, O_RDWR), status;
    waitpid(reuse_pid(0, fd, takes_over), &status, 0);
    return 1;
}

int main(int argc, char **argv)
{
    setvbuf(stdout, NULL, _IOLBF, 0);
    program = argv[0];
    if (argc == 2 && !strcmp(argv[1], "idle")) {
        wait_s(PAST_TIMEOUT);
        return 0;
    }
    if (argc == 2 && !strcmp(argv[1], "restart")) {
        CHECK(wdt_set_timeout(TIMEOUT) == 0 && wdt_start() == 0 && wdt_close() == 0);
        wait_s(PAST_TIMEOUT);
        return failures != 0;
    }
    if (argc == 2 && !strcmp(argv[1], "refused")) {
        int fd = open(DEVICE, O_RDWR);
        printf("%s\n", all_refused(fd) ? "refused after execve" : "WDT_FAIL taken over after execve");
        close(fd);
        wait_s(1000);
    }
    if (argc == 2 && !strcmp(argv[1], "safe")) return safe();
    for (unsigned i = 0; i < sizeof(resets) / sizeof(resets[0]); ++i) {
        if (argc == 2 && !strcmp(argv[1], resets[i].name)) return reset(i);
        if (argc != 2) printf("%s\n", resets[i].name);
    }
    if (argc == 2 && !strcmp(argv[1], "reset-pid-reuse")) return reset_pid_reuse();
    if (argc != 2) printf("reset-pid-reuse\n");
    return 2;
}
