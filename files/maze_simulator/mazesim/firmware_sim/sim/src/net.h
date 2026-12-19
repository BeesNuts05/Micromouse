#pragma once
bool net_open(int cmd_port, int viewer_port);
void net_send(const char* data, int len);
int net_recv(char* buf, int cap);
void sleep_us(long long us);
