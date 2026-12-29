/*
 * everest_relay.c — Minimal framing-aware /tmp/everest_sock <-> LAN TCP relay
 * for the rooted Eufy RoboVac L60 (T2267, armv7l, Linux 4.9.84).
 *
 * Replaces vendor /oem/bin/systemApp (+ stubbed cloud_cli) so l60_bridge.py on
 * Home Assistant can talk directly to everest-server's native Unix socket
 * protocol (DevAppMessages protobuf over 32-byte CMsgHead frames) without
 * Tuya :6668, cloud_cli hangs, FTP upload spam, or MRPT :6000 idle chatter.
 *
 * Single-threaded non-blocking poll() loop:
 *   - Listens on Unix stream socket /tmp/everest_sock (everest-server connects)
 *   - Listens on TCP 0.0.0.0:6669 (l60_bridge connects)
 *   - Never blocks everest-server even if LAN client is down or slow
 *   - Caches latest WorkStatus (400), Pose (80), Map (78/79), Consumables (505)
 *     and replays them on LAN client connect
 *   - cmd=0 len=0 from LAN client is answered locally with cmd=0 len=4
 *     containing uint32_t everest_connected (0 or 1)
 */

#define _GNU_SOURCE
#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <signal.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>

#define MSG_MAGIC       0x5867A9B0u
#define HEAD_LEN        32
#define MAX_UNIX_PAY    (1024 * 1024)   /* everest -> LAN (compressed maps ~10-100 KB) */
#define MAX_TCP_PAY     4064            /* LAN -> everest (everest recv buf is 4096 B) */
#define OUTBUF_CAP      (512 * 1024)
#define LOG_MAX_BYTES   65536

#define DEFAULT_SOCK    "/tmp/everest_sock"
#define DEFAULT_PORT    6669
#define DEFAULT_LOG     "/userdata/log/everest_relay.log"

struct __attribute__((packed)) cmsg_head {
    uint32_t magic;
    int32_t  cmd;
    int32_t  len;
    int32_t  serialno;
    uint64_t ts;
    uint32_t buf_ptr;
    uint32_t pad;
};

struct frame_buf {
    uint8_t *data;
    size_t   len;
    size_t   cap;
};

struct out_queue {
    uint8_t *data;
    size_t   len;
    size_t   cap;
};

struct rx_state {
    uint8_t *buf;
    size_t   len;
    size_t   cap;
};

static volatile sig_atomic_t g_stop = 0;
static const char *g_sock_path = DEFAULT_SOCK;
static const char *g_log_path = DEFAULT_LOG;
static int g_log_stderr = 0;

/* Cached latest frames from everest-server for instant replay on LAN reconnect */
static struct frame_buf g_cache_400 = {0};
static struct frame_buf g_cache_80  = {0};
static struct frame_buf g_cache_78  = {0};
static struct frame_buf g_cache_79  = {0};
static struct frame_buf g_cache_505 = {0};

static void on_sig(int sig) {
    (void)sig;
    g_stop = 1;
}

static void rlog(const char *fmt, ...) {
    char tbuf[32];
    time_t now = time(NULL);
    struct tm tm;
    localtime_r(&now, &tm);
    strftime(tbuf, sizeof(tbuf), "%Y-%m-%d %H:%M:%S", &tm);

    char msg[512];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(msg, sizeof(msg), fmt, ap);
    va_end(ap);

    if (g_log_stderr) {
        fprintf(stderr, "%s relay: %s\n", tbuf, msg);
    }
    if (g_log_path && g_log_path[0]) {
        struct stat st;
        if (stat(g_log_path, &st) == 0 && st.st_size > LOG_MAX_BYTES) {
            char bak[256];
            snprintf(bak, sizeof(bak), "%s.1", g_log_path);
            rename(g_log_path, bak);
        }
        FILE *f = fopen(g_log_path, "a");
        if (f) {
            fprintf(f, "%s relay: %s\n", tbuf, msg);
            fclose(f);
        }
    }
}

static int set_nonblock(int fd) {
    int fl = fcntl(fd, F_GETFL, 0);
    if (fl < 0) return -1;
    return fcntl(fd, F_SETFL, fl | O_NONBLOCK);
}

static void cache_store(struct frame_buf *c, const uint8_t *frame, size_t n) {
    if (n > c->cap) {
        uint8_t *p = realloc(c->data, n);
        if (!p) return;
        c->data = p;
        c->cap = n;
    }
    memcpy(c->data, frame, n);
    c->len = n;
}

static int outq_push(struct out_queue *q, const uint8_t *data, size_t n) {
    if (q->len + n > q->cap) {
        return -1;
    }
    memcpy(q->data + q->len, data, n);
    q->len += n;
    return 0;
}

static int outq_flush(int fd, struct out_queue *q) {
    while (q->len > 0) {
        ssize_t w = send(fd, q->data, q->len, MSG_NOSIGNAL);
        if (w > 0) {
            if ((size_t)w < q->len) {
                memmove(q->data, q->data + w, q->len - (size_t)w);
            }
            q->len -= (size_t)w;
        } else if (w < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
            return 0;
        } else if (w < 0 && errno == EINTR) {
            continue;
        } else {
            return -1;
        }
    }
    return 0;
}

static int make_unix_listener(const char *path) {
    int fd = socket(AF_UNIX, SOCK_STREAM, 0);
    if (fd < 0) return -1;
    unlink(path);
    struct sockaddr_un su;
    memset(&su, 0, sizeof(su));
    su.sun_family = AF_UNIX;
    strncpy(su.sun_path, path, sizeof(su.sun_path) - 1);
    if (bind(fd, (struct sockaddr *)&su, sizeof(su)) < 0) {
        close(fd);
        return -1;
    }
    chmod(path, 0666);
    if (listen(fd, 4) < 0) {
        close(fd);
        return -1;
    }
    set_nonblock(fd);
    return fd;
}

static int make_tcp_listener(int port) {
    int fd = socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) return -1;
    int one = 1;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    struct sockaddr_in sa;
    memset(&sa, 0, sizeof(sa));
    sa.sin_family = AF_INET;
    sa.sin_addr.s_addr = htonl(INADDR_ANY);
    sa.sin_port = htons((uint16_t)port);
    if (bind(fd, (struct sockaddr *)&sa, sizeof(sa)) < 0) {
        close(fd);
        return -1;
    }
    if (listen(fd, 4) < 0) {
        close(fd);
        return -1;
    }
    set_nonblock(fd);
    return fd;
}

static void send_relay_status(struct out_queue *tcp_out, int unix_connected, int32_t serialno) {
    uint8_t pkt[HEAD_LEN + 4];
    struct cmsg_head h;
    memset(&h, 0, sizeof(h));
    h.magic = MSG_MAGIC;
    h.cmd = 0;
    h.len = 4;
    h.serialno = serialno;
    h.ts = (uint64_t)time(NULL);
    uint32_t st = unix_connected ? 1u : 0u;
    memcpy(pkt, &h, HEAD_LEN);
    memcpy(pkt + HEAD_LEN, &st, 4);
    outq_push(tcp_out, pkt, sizeof(pkt));
}

/*
 * Send cmd=401 (DeviceHeartBeatCmd) to everest-server so CManagerSocket's
 * 60-second CCountDownOnce keepalive timer stays reset even if LAN is idle.
 * Fields: 1=net_status(1), 2=ota_status(0), 3=system_time_status(1), 4=voice_upgrade_status(0)
 */
static void send_everest_heartbeat(struct out_queue *unix_out) {
    static const uint8_t hb_pb[8] = { 0x08, 0x01, 0x10, 0x00, 0x18, 0x01, 0x20, 0x00 };
    static int32_t hb_seq = 1;
    uint8_t pkt[HEAD_LEN + sizeof(hb_pb)];
    struct cmsg_head h;
    memset(&h, 0, sizeof(h));
    h.magic = MSG_MAGIC;
    h.cmd = 401;
    h.len = (int32_t)sizeof(hb_pb);
    h.serialno = hb_seq++;
    h.ts = (uint64_t)time(NULL) * 1000ULL;
    memcpy(pkt, &h, HEAD_LEN);
    memcpy(pkt + HEAD_LEN, hb_pb, sizeof(hb_pb));
    outq_push(unix_out, pkt, sizeof(pkt));
}

/*
 * Parse complete CMsgHead + payload frames out of rx->buf.
 * Returns 0 on OK, -1 on fatal framing desync.
 */
static int drain_frames(struct rx_state *rx, size_t max_pay,
                        int from_unix,
                        int *peer_fd, struct out_queue *peer_out,
                        struct out_queue *self_out, int unix_connected) {
    size_t off = 0;
    while (rx->len - off >= HEAD_LEN) {
        struct cmsg_head h;
        memcpy(&h, rx->buf + off, HEAD_LEN);
        if (h.magic != MSG_MAGIC || h.len < 0 || (size_t)h.len > max_pay) {
            /* Attempt magic resync if from unix; fail hard if from TCP */
            if (!from_unix) {
                rlog("tcp bad frame magic=0x%08x cmd=%d len=%d", h.magic, h.cmd, h.len);
                return -1;
            }
            uint8_t mbytes[4];
            uint32_t mag = MSG_MAGIC;
            memcpy(mbytes, &mag, 4);
            size_t scan = off + 1;
            int found = 0;
            while (scan + 4 <= rx->len) {
                if (memcmp(rx->buf + scan, mbytes, 4) == 0) {
                    found = 1;
                    break;
                }
                scan++;
            }
            rlog("unix framing resync: magic=0x%08x cmd=%d len=%d skip=%zu",
                 h.magic, h.cmd, h.len, scan - off);
            off = scan;
            if (!found) break;
            continue;
        }
        size_t flen = HEAD_LEN + (size_t)h.len;
        if (rx->len - off < flen) {
            break; /* wait for more bytes */
        }

        const uint8_t *frame = rx->buf + off;
        if (from_unix) {
            if (h.cmd == 400) {
                cache_store(&g_cache_400, frame, flen);
                /* Reply with cmd=401 heartbeat to keep everest-server's 60s timer alive */
                send_everest_heartbeat(self_out);
            }
            else if (h.cmd == 80)  cache_store(&g_cache_80,  frame, flen);
            else if (h.cmd == 78)  cache_store(&g_cache_78,  frame, flen);
            else if (h.cmd == 79)  cache_store(&g_cache_79,  frame, flen);
            else if (h.cmd == 505) cache_store(&g_cache_505, frame, flen);

            if (*peer_fd >= 0) {
                if (outq_push(peer_out, frame, flen) < 0) {
                    rlog("tcp client backpressure overflow — dropping LAN client");
                    close(*peer_fd);
                    *peer_fd = -1;
                    peer_out->len = 0;
                }
            }
        } else {
            if (h.cmd == 0 && h.len == 0) {
                /* Relay-local health probe */
                send_relay_status(self_out, unix_connected, h.serialno);
            } else if (*peer_fd >= 0) {
                if (outq_push(peer_out, frame, flen) < 0) {
                    rlog("unix outq full — dropping cmd=%d", h.cmd);
                }
            }
        }
        off += flen;
    }

    if (off > 0) {
        if (off < rx->len) {
            memmove(rx->buf, rx->buf + off, rx->len - off);
        }
        rx->len -= off;
    }
    return 0;
}

static int read_into(int fd, struct rx_state *rx) {
    for (;;) {
        if (rx->len == rx->cap) {
            return 1; /* buffer full; drain first */
        }
        ssize_t r = recv(fd, rx->buf + rx->len, rx->cap - rx->len, 0);
        if (r > 0) {
            rx->len += (size_t)r;
        } else if (r == 0) {
            return -1; /* EOF */
        } else if (errno == EAGAIN || errno == EWOULDBLOCK) {
            return 0;
        } else if (errno == EINTR) {
            continue;
        } else {
            return -1;
        }
    }
}

int main(int argc, char **argv) {
    int port = DEFAULT_PORT;
    const char *env_port = getenv("EVEREST_RELAY_PORT");
    if (env_port && atoi(env_port) > 0) port = atoi(env_port);
    const char *env_sock = getenv("EVEREST_SOCK");
    if (env_sock && env_sock[0]) g_sock_path = env_sock;

    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "-p") == 0 && i + 1 < argc) {
            port = atoi(argv[++i]);
        } else if (strcmp(argv[i], "-u") == 0 && i + 1 < argc) {
            g_sock_path = argv[++i];
        } else if (strcmp(argv[i], "-l") == 0 && i + 1 < argc) {
            g_log_path = argv[++i];
        } else if (strcmp(argv[i], "-v") == 0) {
            g_log_stderr = 1;
        }
    }

    signal(SIGPIPE, SIG_IGN);
    signal(SIGTERM, on_sig);
    signal(SIGINT, on_sig);

    int u_listen = make_unix_listener(g_sock_path);
    if (u_listen < 0) {
        rlog("FATAL: bind unix %s failed: %s", g_sock_path, strerror(errno));
        return 1;
    }
    int t_listen = make_tcp_listener(port);
    if (t_listen < 0) {
        rlog("FATAL: bind tcp :%d failed: %s", port, strerror(errno));
        close(u_listen);
        unlink(g_sock_path);
        return 1;
    }

    struct rx_state u_rx = { malloc(MAX_UNIX_PAY + HEAD_LEN + 4096), 0, MAX_UNIX_PAY + HEAD_LEN + 4096 };
    struct rx_state t_rx = { malloc(65536), 0, 65536 };
    struct out_queue u_out = { malloc(65536), 0, 65536 };
    struct out_queue t_out = { malloc(OUTBUF_CAP), 0, OUTBUF_CAP };
    if (!u_rx.buf || !t_rx.buf || !u_out.data || !t_out.data) {
        rlog("FATAL: malloc failed");
        return 1;
    }

    int u_fd = -1;
    int t_fd = -1;

    rlog("started pid=%d unix=%s tcp=:%d", (int)getpid(), g_sock_path, port);

    while (!g_stop) {
        struct pollfd pfds[4];
        int nfds = 0;
        int idx_ul = nfds++; pfds[idx_ul].fd = u_listen; pfds[idx_ul].events = POLLIN;
        int idx_tl = nfds++; pfds[idx_tl].fd = t_listen; pfds[idx_tl].events = POLLIN;
        int idx_u = -1, idx_t = -1;
        if (u_fd >= 0) {
            idx_u = nfds++;
            pfds[idx_u].fd = u_fd;
            pfds[idx_u].events = POLLIN | (u_out.len > 0 ? POLLOUT : 0);
        }
        if (t_fd >= 0) {
            idx_t = nfds++;
            pfds[idx_t].fd = t_fd;
            pfds[idx_t].events = POLLIN | (t_out.len > 0 ? POLLOUT : 0);
        }

        int rc = poll(pfds, (nfds_t)nfds, 1000);
        if (rc < 0) {
            if (errno == EINTR) continue;
            rlog("poll error: %s", strerror(errno));
            break;
        }
        if (rc == 0) continue;

        /* 1. Accept everest-server on Unix socket */
        if (pfds[idx_ul].revents & POLLIN) {
            int cfd = accept(u_listen, NULL, NULL);
            if (cfd >= 0) {
                set_nonblock(cfd);
                if (u_fd >= 0) {
                    rlog("everest-server reconnected (replacing fd=%d)", u_fd);
                    close(u_fd);
                } else {
                    rlog("everest-server connected (fd=%d)", cfd);
                }
                u_fd = cfd;
                u_rx.len = 0;
                u_out.len = 0;
                send_everest_heartbeat(&u_out);
                if (t_fd >= 0) {
                    send_relay_status(&t_out, 1, 0);
                }
            }
        }

        /* 2. Accept LAN bridge on TCP */
        if (pfds[idx_tl].revents & POLLIN) {
            struct sockaddr_in peer;
            socklen_t plen = sizeof(peer);
            int cfd = accept(t_listen, (struct sockaddr *)&peer, &plen);
            if (cfd >= 0) {
                set_nonblock(cfd);
                int one = 1;
                setsockopt(cfd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
                setsockopt(cfd, SOL_SOCKET, SO_KEEPALIVE, &one, sizeof(one));
                if (t_fd >= 0) {
                    close(t_fd);
                }
                t_fd = cfd;
                t_rx.len = 0;
                t_out.len = 0;
                rlog("LAN client connected from %s:%d (everest=%d)",
                     inet_ntoa(peer.sin_addr), ntohs(peer.sin_port), u_fd >= 0 ? 1 : 0);
                send_relay_status(&t_out, u_fd >= 0, 0);
                if (g_cache_400.len) outq_push(&t_out, g_cache_400.data, g_cache_400.len);
                if (g_cache_80.len)  outq_push(&t_out, g_cache_80.data,  g_cache_80.len);
                if (g_cache_78.len)  outq_push(&t_out, g_cache_78.data,  g_cache_78.len);
                if (g_cache_79.len)  outq_push(&t_out, g_cache_79.data,  g_cache_79.len);
                if (g_cache_505.len) outq_push(&t_out, g_cache_505.data, g_cache_505.len);
            }
        }

        /* 3. Read from everest-server */
        if (idx_u >= 0 && u_fd >= 0 && (pfds[idx_u].revents & (POLLIN | POLLHUP | POLLERR))) {
            int rr = read_into(u_fd, &u_rx);
            if (u_rx.len > 0) {
                drain_frames(&u_rx, MAX_UNIX_PAY, 1, &t_fd, &t_out, &u_out, 1);
            }
            if (rr < 0 || (pfds[idx_u].revents & (POLLHUP | POLLERR))) {
                rlog("everest-server disconnected");
                close(u_fd);
                u_fd = -1;
                u_rx.len = 0;
                u_out.len = 0;
                if (t_fd >= 0) {
                    send_relay_status(&t_out, 0, 0);
                }
            }
        }

        /* 4. Read from LAN client */
        if (idx_t >= 0 && t_fd >= 0 && (pfds[idx_t].revents & (POLLIN | POLLHUP | POLLERR))) {
            int rr = read_into(t_fd, &t_rx);
            int dr = 0;
            if (t_rx.len > 0) {
                dr = drain_frames(&t_rx, MAX_TCP_PAY, 0, &u_fd, &u_out, &t_out, u_fd >= 0);
            }
            if (rr < 0 || dr < 0 || (pfds[idx_t].revents & (POLLHUP | POLLERR))) {
                rlog("LAN client disconnected");
                close(t_fd);
                t_fd = -1;
                t_rx.len = 0;
                t_out.len = 0;
            }
        }

        /* 5. Flush outbound queues */
        if (u_fd >= 0 && u_out.len > 0) {
            if (outq_flush(u_fd, &u_out) < 0) {
                rlog("everest-server write error — closing");
                close(u_fd);
                u_fd = -1;
                u_rx.len = 0;
                u_out.len = 0;
                if (t_fd >= 0) send_relay_status(&t_out, 0, 0);
            }
        }
        if (t_fd >= 0 && t_out.len > 0) {
            if (outq_flush(t_fd, &t_out) < 0) {
                rlog("LAN client write error — closing");
                close(t_fd);
                t_fd = -1;
                t_rx.len = 0;
                t_out.len = 0;
            }
        }
    }

    rlog("stopping");
    if (u_fd >= 0) close(u_fd);
    if (t_fd >= 0) close(t_fd);
    close(u_listen);
    close(t_listen);
    unlink(g_sock_path);
    return 0;
}
