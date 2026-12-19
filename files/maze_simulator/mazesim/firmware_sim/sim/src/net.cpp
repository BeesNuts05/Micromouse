// Sockets + sleeping, kept away from Arduino.h (Windows headers clash with Arduino names like INPUT).
#include "net.h"
#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <winsock2.h>
#include <ws2tcpip.h>
#include <windows.h>
#include <mmsystem.h>
static SOCKET s = INVALID_SOCKET;
#else
#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>
static int s = -1;
#endif
#include <cstring>
static sockaddr_in viewer{};

bool net_open(int cmd_port, int viewer_port) {
#ifdef _WIN32
  WSADATA w; WSAStartup(MAKEWORD(2, 2), &w);
  timeBeginPeriod(1);                       // 1 ms sleep resolution
#endif
  s = socket(AF_INET, SOCK_DGRAM, 0);
  sockaddr_in me{}; me.sin_family = AF_INET; me.sin_port = htons((unsigned short)cmd_port); me.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  if (bind(s, (sockaddr*)&me, sizeof me) != 0) return false;
#ifdef _WIN32
  u_long m = 1; ioctlsocket(s, FIONBIO, &m);
#else
  fcntl(s, F_SETFL, fcntl(s, F_GETFL, 0) | O_NONBLOCK);
#endif
  viewer.sin_family = AF_INET; viewer.sin_port = htons((unsigned short)viewer_port); viewer.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  return true;
}
void net_send(const char* data, int len) { sendto(s, data, len, 0, (sockaddr*)&viewer, sizeof viewer); }
int net_recv(char* buf, int cap) { int n = (int)recv(s, buf, cap, 0); return n > 0 ? n : 0; }
void sleep_us(long long us) {
  if (us <= 0) return;
#ifdef _WIN32
  Sleep((DWORD)((us + 999) / 1000));
#else
  timespec t{(time_t)(us / 1000000), (long)(us % 1000000) * 1000}; nanosleep(&t, nullptr);
#endif
}
