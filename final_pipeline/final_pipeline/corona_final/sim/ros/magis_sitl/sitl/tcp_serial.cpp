
#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cstdio>
#include <cstring>
#include <deque>

#include "platform.h"
#include "drivers/serial.h"
#include "tcp_serial.h"

#include <chrono>
#include <utility>

namespace {

struct TcpPort {
  serialPort_t port;
  int listen_fd = -1;
  int client_fd = -1;
  std::deque<std::pair<uint8_t, double>> rx;
  std::deque<std::pair<uint8_t, double>> tx;
};

TcpPort g_tcp;
int g_tcp_port_number = 0;

double g_rx_delay_s = 0.0;
double g_tx_delay_s = 0.0;
double wall_now() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
size_t rx_ready() {
  const double now = wall_now();
  size_t n = 0;
  for (const auto &b : g_tcp.rx) {
    if (b.second > now) break;
    ++n;
  }
  return n;
}


void close_client() {
  if (g_tcp.client_fd >= 0) {
    close(g_tcp.client_fd);
    std::fprintf(stderr, "[magis_sitl] MSP TCP client disconnected\n");
  }
  g_tcp.client_fd = -1;
  g_tcp.rx.clear();
  g_tcp.tx.clear();
}

void poll_socket() {
  if (g_tcp.listen_fd < 0) return;
  sockaddr_in peer{};
  socklen_t len = sizeof(peer);
  int fd = accept(g_tcp.listen_fd, reinterpret_cast<sockaddr *>(&peer), &len);
  if (fd >= 0) {
    if (g_tcp.client_fd >= 0) {
      std::fprintf(stderr, "[magis_sitl] new MSP TCP client from %s replaces the previous one\n",
                   inet_ntoa(peer.sin_addr));
      close_client();
    }
    fcntl(fd, F_SETFL, fcntl(fd, F_GETFL) | O_NONBLOCK);
    int one = 1;
    setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
    g_tcp.client_fd = fd;
    std::fprintf(stderr, "[magis_sitl] MSP TCP client connected from %s\n", inet_ntoa(peer.sin_addr));
  }
  if (g_tcp.client_fd < 0) return;
  uint8_t buf[1024];
  for (;;) {
    ssize_t n = recv(g_tcp.client_fd, buf, sizeof(buf), 0);
    if (n > 0) {
      const double t_release = wall_now() + g_rx_delay_s;
      for (ssize_t i = 0; i < n; i++) g_tcp.rx.emplace_back(buf[i], t_release);
      continue;
    }
    if (n == 0 || (errno != EAGAIN && errno != EWOULDBLOCK)) close_client();
    break;
  }
}

void flush_tx() {
  const double now = wall_now();
  while (g_tcp.client_fd >= 0 && !g_tcp.tx.empty() && g_tcp.tx.front().second <= now) {
    uint8_t buf[1024];
    size_t n = 0;
    for (auto it = g_tcp.tx.begin(); it != g_tcp.tx.end() && n < sizeof(buf) && it->second <= now; ++it) buf[n++] = it->first;
    ssize_t sent = send(g_tcp.client_fd, buf, n, MSG_NOSIGNAL);
    if (sent > 0) {
      g_tcp.tx.erase(g_tcp.tx.begin(), g_tcp.tx.begin() + sent);
      continue;
    }
    if (sent < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) return;
    close_client();
  }
  if (g_tcp.client_fd < 0) g_tcp.tx.clear();
}

void tcpWrite(serialPort_t *, uint8_t ch) {
  g_tcp.tx.emplace_back(ch, wall_now() + g_tx_delay_s);
  if (g_tcp.tx.size() >= 64) flush_tx();
}
uint8_t tcpRxWaiting(serialPort_t *) {
  flush_tx();
  poll_socket();
  const size_t ready = rx_ready();
  return static_cast<uint8_t>(ready > 255 ? 255 : ready);
}
uint8_t tcpTxFree(serialPort_t *) { return 255; }
uint8_t tcpRead(serialPort_t *) {
  if (g_tcp.rx.empty() || g_tcp.rx.front().second > wall_now()) return 0;
  uint8_t c = g_tcp.rx.front().first;
  g_tcp.rx.pop_front();
  return c;
}
void tcpSetBaud(serialPort_t *p, uint32_t baud) { p->baudRate = baud; }
bool tcpTxEmpty(serialPort_t *) {
  flush_tx();
  return g_tcp.tx.empty();
}
void tcpSetMode(serialPort_t *p, portMode_t mode) { p->mode = mode; }

const struct serialPortVTable kTcpVTable = {
  tcpWrite, tcpRxWaiting, tcpTxFree, tcpRead, tcpSetBaud, tcpTxEmpty, tcpSetMode,
};

}

void tcp_serial_configure(int port_number) { g_tcp_port_number = port_number; }

void tcp_serial_set_rx_delay(double seconds) { g_rx_delay_s = seconds > 0.0 ? seconds : 0.0; }

void tcp_serial_set_tx_delay(double seconds) { g_tx_delay_s = seconds > 0.0 ? seconds : 0.0; }

bool tcp_serial_ok() { return g_tcp_port_number <= 0 || g_tcp.listen_fd >= 0; }

serialPort_t *tcp_serial_open(uint32_t baud, portMode_t mode, portOptions_t options) {
  if (g_tcp_port_number <= 0) return nullptr;
  if (g_tcp.listen_fd < 0) {
    int fd = socket(AF_INET, SOCK_STREAM, 0);
    int one = 1;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port = htons(static_cast<uint16_t>(g_tcp_port_number));
    if (bind(fd, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) != 0 || listen(fd, 1) != 0) {
      std::fprintf(stderr, "[magis_sitl] cannot listen on TCP port %d: %s\n", g_tcp_port_number,
                   std::strerror(errno));
      close(fd);
      return nullptr;
    }
    fcntl(fd, F_SETFL, fcntl(fd, F_GETFL) | O_NONBLOCK);
    g_tcp.listen_fd = fd;
    std::fprintf(stderr, "[magis_sitl] USART1 (ESP/MSP) listening on TCP port %d\n", g_tcp_port_number);
  }
  std::memset(&g_tcp.port, 0, sizeof(g_tcp.port));
  g_tcp.port.vTable = &kTcpVTable;
  g_tcp.port.baudRate = baud;
  g_tcp.port.mode = mode;
  g_tcp.port.options = options;
  return &g_tcp.port;
}
