#include "sim_link.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// Use the compiler's own _WIN32, not host.mk's -DWIN: when host.mk is run from
// Git Bash / MSYS, uname reports MINGW64_NT and the makefile picks the unix
// branch even though we are building a Windows binary.
#if defined(_WIN32)
    #include <winsock2.h>
    #include <ws2tcpip.h>
    typedef SOCKET sim_sock_t;
    typedef int sim_socklen_t;
    #define SIM_INVALID_SOCK   INVALID_SOCKET
    #define sim_close_sock(s)  closesocket(s)
    #define sim_sock_errno()   WSAGetLastError()
    #define SIM_ERR_TIMEDOUT   WSAETIMEDOUT
#else
    #include <sys/socket.h>
    #include <netinet/in.h>
    #include <arpa/inet.h>
    #include <unistd.h>
    #include <errno.h>
    #include <sys/time.h>
    typedef int sim_sock_t;
    typedef socklen_t sim_socklen_t;
    #define SIM_INVALID_SOCK   (-1)
    #define sim_close_sock(s)  close(s)
    #define sim_sock_errno()   errno
    #define SIM_ERR_TIMEDOUT   EAGAIN
#endif

// How long to wait on one recvfrom before printing a "still waiting" notice.
// Only a liveness hint -- we keep waiting, we do not give up on the sim.
#define SIM_LINK_RECV_TIMEOUT_MS 2000

static sim_sock_t sock = SIM_INVALID_SOCK;
static struct sockaddr_in sim_addr;      // where the last state packet came from
static sim_socklen_t sim_addr_len = 0;
static bool connected = false;

static SimToFcPacket last_state;
static FcToSimPacket out_command;

static bool set_recv_timeout(sim_sock_t s, int ms) {
#if defined(_WIN32)
    DWORD tv = (DWORD)ms;
    return setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, (const char*)&tv, sizeof(tv)) == 0;
#else
    struct timeval tv;
    tv.tv_sec  = ms / 1000;
    tv.tv_usec = (ms % 1000) * 1000;
    return setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv)) == 0;
#endif
}

bool sim_link_init(uint16_t port) {
    if (port == 0) {
        const char* env = getenv("SIM_LINK_PORT");
        port = (env != NULL) ? (uint16_t)atoi(env) : (uint16_t)SIM_LINK_FC_PORT;
        if (port == 0) port = (uint16_t)SIM_LINK_FC_PORT;
    }

#if defined(_WIN32)
    WSADATA wsa;
    int wsa_err = WSAStartup(MAKEWORD(2, 2), &wsa);
    if (wsa_err != 0) {
        fprintf(stderr, "sim_link: WSAStartup failed (%d)\r\n", wsa_err);
        return false;
    }
#endif

    sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (sock == SIM_INVALID_SOCK) {
        fprintf(stderr, "sim_link: socket() failed (%d)\r\n", sim_sock_errno());
        return false;
    }

    struct sockaddr_in bind_addr;
    memset(&bind_addr, 0, sizeof(bind_addr));
    bind_addr.sin_family      = AF_INET;
    bind_addr.sin_addr.s_addr = htonl(INADDR_ANY);
    bind_addr.sin_port        = htons(port);

    if (bind(sock, (struct sockaddr*)&bind_addr, sizeof(bind_addr)) != 0) {
        fprintf(stderr, "sim_link: bind on port %u failed (%d) -- is another "
                        "copy of the flight software already running?\r\n",
                (unsigned)port, sim_sock_errno());
        sim_close_sock(sock);
        sock = SIM_INVALID_SOCK;
        return false;
    }

    set_recv_timeout(sock, SIM_LINK_RECV_TIMEOUT_MS);

    memset(&last_state,  0, sizeof(last_state));
    memset(&out_command, 0, sizeof(out_command));
    connected = false;

    printf("sim_link: listening for simulator on UDP %u\r\n", (unsigned)port);
    return true;
}

bool sim_link_recv_state(void) {
    if (sock == SIM_INVALID_SOCK) return false;

    for (;;) {
        SimToFcPacket pkt;
        struct sockaddr_in from;
        sim_socklen_t from_len = (sim_socklen_t)sizeof(from);

        int n = (int)recvfrom(sock, (char*)&pkt, (int)sizeof(pkt), 0,
                              (struct sockaddr*)&from, &from_len);

        if (n < 0) {
            int err = sim_sock_errno();
#if !defined(_WIN32)
            if (err == EINTR) continue;
            if (err == EWOULDBLOCK) err = SIM_ERR_TIMEDOUT;
#endif
            if (err == SIM_ERR_TIMEDOUT) {
                printf("sim_link: waiting for simulator...\r\n");
                fflush(stdout);
                continue;
            }
            fprintf(stderr, "sim_link: recvfrom failed (%d)\r\n", err);
            return false;
        }

        // Size is the only check left on the wire, so a wrong-sized datagram is
        // noise on the port -- drop it, do not hand it to the algorithms.
        if (n != (int)sizeof(pkt)) {
            fprintf(stderr, "sim_link: dropping %d byte datagram (expected %d) "
                            "-- resync sim_link_protocol.h between the two repos?\r\n",
                    n, (int)sizeof(pkt));
            continue;
        }

        sim_addr     = from;
        sim_addr_len = from_len;

        if (!connected) {
            connected = true;
            printf("sim_link: simulator connected (t=%.3fs)\r\n", pkt.sim_time_s);
        }

        last_state = pkt;

        // Start each tick's reply from zero so stale fields never go out.
        memset(&out_command, 0, sizeof(out_command));

        if (pkt.sim_flags & SIM_FLAG_SHUTDOWN) {
            printf("sim_link: simulator requested shutdown at t=%.3fs\r\n",
                   pkt.sim_time_s);
            sim_link_send_command();   // courtesy ack so the sim is not left blocking
            return false;
        }

        return true;
    }
}

bool sim_link_send_command(void) {
    if (sock == SIM_INVALID_SOCK || !connected) return false;

    int n = (int)sendto(sock, (const char*)&out_command, (int)sizeof(out_command), 0,
                        (struct sockaddr*)&sim_addr, sim_addr_len);
    if (n != (int)sizeof(out_command)) {
        fprintf(stderr, "sim_link: sendto failed (%d)\r\n", sim_sock_errno());
        return false;
    }
    return true;
}

const SimToFcPacket* sim_link_state(void) {
    return &last_state;
}

FcToSimPacket* sim_link_command(void) {
    return &out_command;
}

bool sim_link_is_connected(void) {
    return connected;
}

void sim_link_shutdown(void) {
    if (sock != SIM_INVALID_SOCK) {
        sim_close_sock(sock);
        sock = SIM_INVALID_SOCK;
    }
#if defined(_WIN32)
    WSACleanup();
#endif
    connected = false;
}
