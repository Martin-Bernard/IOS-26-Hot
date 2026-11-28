/*
 * adsp_relay.c - davinci (Mi 9T, SM7150) "capteurs": QRTR relay from local clients to the ADSP (node 5).
 *
 * adspd owns the ADSP's GLINK "IPCRTR" channel (adsp_glink.c), so no other process can reach the ADSP's QMI
 * services (sensors svc 0x190 = SNS client, ...). wland's /var/run/hot-qrtr.sock only reaches the modem (node 0).
 * This file adds a second, ADSP-only multiplexer with the SAME wire format as wland's (phone/wifi/hot_qrtr.h:
 * 24-byte header {type, node, port, service, instance, len} + len bytes) on /var/run/hot-qrtr-adsp.sock:
 *   client -> adspd : DATA {node, port, data}   = one QMI message sent from the client's own QRTR port
 *   adspd -> client : DATA {node, port, data}   = one QMI message from ADSP node:port to the client's port
 *                     NEW_SERVER / DEL_SERVER   = the ADSP's service table (replayed on connect, then live)
 * Each client gets its own QRTR port (0x4000 + slot); on disconnect a DEL_CLIENT goes to the ADSP so its services
 * forget the client (the SNS service frees its sensor streams).
 * It also starts the separate sensors daemon /var/local/bin/sensord (when present; davincisensord=0 skips it),
 * because the v14 overlay has no launchd job for it: stdout/stderr -> /var/local/sensord.log, relaunched by
 * adsp_relay_service() at most every 30 s if it exits.
 * Non-blocking everywhere: a slow client loses packets (counted), never stalls the ADSP services.
 */
#ifdef ADSPD_BOARD_DAVINCI

#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <spawn.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/time.h>
#include <sys/un.h>
#include <sys/wait.h>
#include <unistd.h>

#include "adspd.h"

extern char **environ;

#define RELAY_SOCK          "/var/run/hot-qrtr-adsp.sock"
#define RELAY_MAX_CLIENTS   4
#define RELAY_PORT0         0x4000u
#define RELAY_MAX_DATA      16384u
#define RELAY_MAX_SERVERS   48
#define SENSORD_PATH        "/var/local/bin/sensord"
#define SENSORD_LOG         "/var/local/sensord.log"

#define T_DATA       1u
#define T_NEW_SERVER 4u
#define T_DEL_SERVER 5u
#define T_DEL_CLIENT 6u

struct relay_hdr {
	uint32_t type, node, port, service, instance, len;
};

struct relay_client {
	int      fd;
	uint32_t qport;
	uint8_t  rx[sizeof(struct relay_hdr) + RELAY_MAX_DATA];
	size_t   rx_len;
	unsigned to_adsp, from_adsp, dropped;
};

struct relay_server {
	uint32_t service, instance, node, port;
};

static int listen_fd = -1;
static struct relay_client clients[RELAY_MAX_CLIENTS];
static struct relay_server servers[RELAY_MAX_SERVERS];
static unsigned nservers;
static bool sensord_wanted;
static pid_t sensord_pid = -1;
static uint64_t sensord_last_spawn_ms;
static unsigned sensord_spawns;
static uint64_t last_report_ms;

static uint64_t
relay_now_ms(void)
{
	struct timeval tv;
	gettimeofday(&tv, NULL);
	return (uint64_t)tv.tv_sec * 1000ULL + (uint64_t)tv.tv_usec / 1000ULL;
}

static void
relay_send_client(struct relay_client *c, uint32_t type, uint32_t node, uint32_t port, uint32_t svc,
    uint32_t inst, const void *data, uint32_t len)
{
	uint8_t buf[sizeof(struct relay_hdr) + RELAY_MAX_DATA];
	struct relay_hdr h = { type, node, port, svc, inst, len };
	ssize_t w;

	if (listen_fd < 0 || c->fd < 0 || len > RELAY_MAX_DATA) {   /* clients[] is set up by adsp_relay_start */
		return;
	}
	memcpy(buf, &h, sizeof(h));
	if (len > 0) {
		memcpy(buf + sizeof(h), data, len);
	}
	w = send(c->fd, buf, sizeof(h) + len, 0);
	if (w != (ssize_t)(sizeof(h) + len)) {
		/* partial write would desynchronise the stream: drop the client */
		c->dropped++;
		if (w > 0 || (errno != EAGAIN && errno != EWOULDBLOCK)) {
			adsp_log("qrtr-relay: client port 0x%x write failed (%zd, errno %d): closed", c->qport, w, errno);
			close(c->fd);
			c->fd = -1;
		}
	}
}

static void
relay_client_gone(struct relay_client *c)
{
	uint32_t del[5] = { T_DEL_CLIENT, 1u /* APPS node */, c->qport, 0, 0 };

	adsp_log("qrtr-relay: client port 0x%x closed (%u to ADSP, %u from ADSP, %u dropped)",
	    c->qport, c->to_adsp, c->from_adsp, c->dropped);
	close(c->fd);
	c->fd = -1;
	c->rx_len = 0;
	(void)adsp_relay_qrtr_send(T_DEL_CLIENT, c->qport, adsp_relay_peer_node(), 0xfffffffeu, del, sizeof(del));
}

static void
relay_spawn_sensord(void)
{
	posix_spawn_file_actions_t fa;
	char *argv[] = { (char *)SENSORD_PATH, NULL };
	pid_t pid;
	int rc;

	if (access(SENSORD_PATH, X_OK) != 0) {
		if (sensord_spawns == 0) {
			adsp_log("qrtr-relay: %s absent: no sensors daemon started", SENSORD_PATH);
		}
		sensord_spawns++;
		sensord_wanted = false;
		return;
	}
	posix_spawn_file_actions_init(&fa);
	posix_spawn_file_actions_addopen(&fa, STDIN_FILENO, "/dev/null", O_RDONLY, 0);
	posix_spawn_file_actions_addopen(&fa, STDOUT_FILENO, SENSORD_LOG, O_WRONLY | O_CREAT | O_APPEND, 0644);
	posix_spawn_file_actions_adddup2(&fa, STDOUT_FILENO, STDERR_FILENO);
	rc = posix_spawn(&pid, SENSORD_PATH, &fa, NULL, argv, environ);
	posix_spawn_file_actions_destroy(&fa);
	sensord_last_spawn_ms = relay_now_ms();
	sensord_spawns++;
	if (rc != 0) {
		adsp_log("qrtr-relay: posix_spawn(%s) failed: %d", SENSORD_PATH, rc);
		return;
	}
	sensord_pid = pid;
	adsp_log("qrtr-relay: started %s pid %d (spawn #%u, log %s)", SENSORD_PATH, (int)pid, sensord_spawns, SENSORD_LOG);
}

int
adsp_relay_start(const char *bootargs)
{
	struct sockaddr_un a;
	int fd;

	for (unsigned i = 0; i < RELAY_MAX_CLIENTS; i++) {
		clients[i].fd = -1;
		clients[i].qport = RELAY_PORT0 + i;
	}
	(void)unlink(RELAY_SOCK);
	fd = socket(AF_UNIX, SOCK_STREAM, 0);
	if (fd < 0) {
		adsp_log("qrtr-relay: socket failed: errno %d", errno);
		return -1;
	}
	memset(&a, 0, sizeof(a));
	a.sun_family = AF_UNIX;
	strlcpy(a.sun_path, RELAY_SOCK, sizeof(a.sun_path));
	if (bind(fd, (struct sockaddr *)&a, sizeof(a)) != 0 || listen(fd, 4) != 0) {
		adsp_log("qrtr-relay: bind/listen %s failed: errno %d", RELAY_SOCK, errno);
		close(fd);
		return -1;
	}
	(void)chmod(RELAY_SOCK, 0600);
	(void)fcntl(fd, F_SETFL, fcntl(fd, F_GETFL) | O_NONBLOCK);
	(void)fcntl(fd, F_SETFD, FD_CLOEXEC);
	listen_fd = fd;
	signal(SIGPIPE, SIG_IGN);
	adsp_log("qrtr-relay: listening on %s (ADSP node %u, %u servers known, client ports 0x%x..0x%x)",
	    RELAY_SOCK, adsp_relay_peer_node(), nservers, RELAY_PORT0, RELAY_PORT0 + RELAY_MAX_CLIENTS - 1);
	sensord_wanted = (bootargs == NULL || strstr(bootargs, "davincisensord=0") == NULL);
	if (sensord_wanted) {
		relay_spawn_sensord();
	} else {
		adsp_log("qrtr-relay: davincisensord=0: sensord not started");
	}
	return 0;
}

/* Called for every DATA packet from the ADSP; true = it was for a relay client. */
bool
adsp_relay_on_data(uint32_t src_node, uint32_t src_port, uint32_t dst_port, const uint8_t *body, uint32_t len)
{
	if (dst_port < RELAY_PORT0 || dst_port >= RELAY_PORT0 + RELAY_MAX_CLIENTS) {
		return false;
	}
	struct relay_client *c = &clients[dst_port - RELAY_PORT0];
	if (c->fd >= 0) {
		c->from_adsp++;
		relay_send_client(c, T_DATA, src_node, src_port, 0, 0, body, len);
	}
	return true;
}

/* Called for every control packet from the ADSP (w = 5 little-endian words of the payload). */
void
adsp_relay_on_ctrl(const uint32_t *w)
{
	if (w[0] == T_NEW_SERVER) {
		unsigned i;
		for (i = 0; i < nservers; i++) {
			if (servers[i].service == w[1] && servers[i].instance == w[2]) {
				break;
			}
		}
		if (i == nservers && nservers < RELAY_MAX_SERVERS) {
			nservers++;
		}
		if (i < RELAY_MAX_SERVERS) {
			servers[i] = (struct relay_server){ w[1], w[2], w[3], w[4] };
		}
		for (unsigned k = 0; k < RELAY_MAX_CLIENTS; k++) {
			relay_send_client(&clients[k], T_NEW_SERVER, w[3], w[4], w[1], w[2], NULL, 0);
		}
	} else if (w[0] == T_DEL_SERVER) {
		for (unsigned i = 0; i < nservers; i++) {
			if (servers[i].service == w[1] && servers[i].instance == w[2]) {
				servers[i] = servers[--nservers];
				break;
			}
		}
		for (unsigned k = 0; k < RELAY_MAX_CLIENTS; k++) {
			relay_send_client(&clients[k], T_DEL_SERVER, w[3], w[4], w[1], w[2], NULL, 0);
		}
	}
}

static void
relay_client_read(struct relay_client *c)
{
	for (;;) {
		ssize_t r = recv(c->fd, c->rx + c->rx_len, sizeof(c->rx) - c->rx_len, 0);
		if (r == 0 || (r < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR)) {
			relay_client_gone(c);
			return;
		}
		if (r < 0) {
			return;
		}
		c->rx_len += (size_t)r;
		while (c->rx_len >= sizeof(struct relay_hdr)) {
			struct relay_hdr h;
			memcpy(&h, c->rx, sizeof(h));
			if (h.len > RELAY_MAX_DATA) {
				adsp_log("qrtr-relay: client port 0x%x sent len %u: closed", c->qport, h.len);
				relay_client_gone(c);
				return;
			}
			if (c->rx_len < sizeof(h) + h.len) {
				break;
			}
			if (h.type == T_DATA) {
				if (adsp_relay_qrtr_send(T_DATA, c->qport, h.node, h.port, c->rx + sizeof(h), h.len) == 0) {
					c->to_adsp++;
				} else {
					c->dropped++;
				}
			}
			memmove(c->rx, c->rx + sizeof(h) + h.len, c->rx_len - sizeof(h) - h.len);
			c->rx_len -= sizeof(h) + h.len;
		}
	}
}

/* Called from adsp_glink_poll(): accept, read clients, keep sensord running. Never blocks. */
void
adsp_relay_service(void)
{
	int fd;

	if (listen_fd < 0) {
		return;
	}
	while ((fd = accept(listen_fd, NULL, NULL)) >= 0) {
		unsigned k;
		for (k = 0; k < RELAY_MAX_CLIENTS && clients[k].fd >= 0; k++) {
		}
		if (k == RELAY_MAX_CLIENTS) {
			adsp_log("qrtr-relay: too many clients: refused");
			close(fd);
			continue;
		}
		(void)fcntl(fd, F_SETFL, fcntl(fd, F_GETFL) | O_NONBLOCK);
		(void)fcntl(fd, F_SETFD, FD_CLOEXEC);
		{
			int sz = 256 * 1024;
			(void)setsockopt(fd, SOL_SOCKET, SO_SNDBUF, &sz, sizeof(sz));
		}
		clients[k].fd = fd;
		clients[k].rx_len = 0;
		clients[k].to_adsp = clients[k].from_adsp = clients[k].dropped = 0;
		adsp_log("qrtr-relay: client connected -> QRTR port 1:0x%x, replaying %u ADSP servers", clients[k].qport, nservers);
		for (unsigned i = 0; i < nservers; i++) {
			relay_send_client(&clients[k], T_NEW_SERVER, servers[i].node, servers[i].port,
			    servers[i].service, servers[i].instance, NULL, 0);
		}
	}
	for (unsigned k = 0; k < RELAY_MAX_CLIENTS; k++) {
		if (clients[k].fd >= 0) {
			relay_client_read(&clients[k]);
		}
	}
	if (sensord_pid > 0) {
		int st;
		pid_t r = waitpid(sensord_pid, &st, WNOHANG);
		if (r == sensord_pid) {
			adsp_log("qrtr-relay: sensord pid %d exited (status 0x%x)", (int)sensord_pid, st);
			sensord_pid = -1;
		}
	}
	if (sensord_wanted && sensord_pid <= 0 && relay_now_ms() - sensord_last_spawn_ms > 30000ULL && sensord_spawns < 20u) {
		relay_spawn_sensord();
	}
	if (relay_now_ms() - last_report_ms > 60000ULL) {
		last_report_ms = relay_now_ms();
		for (unsigned k = 0; k < RELAY_MAX_CLIENTS; k++) {
			if (clients[k].fd >= 0) {
				adsp_log_level(2, "qrtr-relay: port 0x%x: %u to ADSP, %u from ADSP, %u dropped",
				    clients[k].qport, clients[k].to_adsp, clients[k].from_adsp, clients[k].dropped);
			}
		}
	}
}

#endif /* ADSPD_BOARD_DAVINCI */
