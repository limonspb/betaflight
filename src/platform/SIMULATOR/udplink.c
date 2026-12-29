/**
 * Copyright (c) 2017 cs8425
 *
 * This library is free software; you can redistribute it and/or modify it
 * under the terms of the MIT license.
 */

#include <string.h>

#ifndef _WIN32
#include <fcntl.h>
#include <sys/socket.h>
#include <sys/time.h>
#endif

#include "udplink.h"

#ifdef SITL_REPLAY_WALLCLOCK
// Test only: the replay waits until a thread is done with its packet (sitl.c)
void sitlReplayPacketDone(int port);
static __thread int replayDonePort;
#endif

int udpInit(udpLink_t* link, const char* addr, int port, bool isServer)
{
    int one = 1;

    if ((link->fd = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP)) == -1) {
        return -2;
    }

    setsockopt(link->fd, SOL_SOCKET, SO_REUSEADDR, (const void *)&one, sizeof(one)); // can multi-bind
#ifdef _WIN32
    u_long nonBlocking = 1;
    ioctlsocket(link->fd, FIONBIO, &nonBlocking);
#else
    fcntl(link->fd, F_SETFL, fcntl(link->fd, F_GETFL, 0) | O_NONBLOCK); // nonblock
#endif

    link->isServer = isServer;
    memset(&link->si, 0, sizeof(link->si));
    link->si.sin_family = AF_INET;
    link->si.sin_port = htons(port);
    link->port = port;

    if (addr == NULL) {
        link->si.sin_addr.s_addr = htonl(INADDR_ANY);
    }else{
        link->si.sin_addr.s_addr = inet_addr(addr);
    }

    if (isServer) {
        if (bind(link->fd, (const struct sockaddr *)&link->si, sizeof(link->si)) == -1) {
            return -1;
        }
    }
    return 0;
}

int udpSend(udpLink_t* link, const void* data, size_t size)
{
    return sendto(link->fd, (const char *)data, size, 0, (struct sockaddr *)&link->si, sizeof(link->si));
}

static int recvNow(udpLink_t* link, void* data, size_t size)
{
    socklen_t len = sizeof(link->si);
    int ret = recvfrom(link->fd, (char *)data, size, 0, (struct sockaddr *)&link->si, &len);
#ifdef _WIN32
    // Windows fails a datagram larger than the buffer, POSIX truncates it
    if (ret < 0 && WSAGetLastError() == WSAEMSGSIZE) {
        ret = size;
    }
#endif
    return ret;
}

int udpRecv(udpLink_t* link, void* data, size_t size, uint32_t timeout_ms)
{
#ifdef SITL_REPLAY_WALLCLOCK
    // Back for the next packet: done with the last one
    if (replayDonePort) {
        sitlReplayPacketDone(replayDonePort);
        replayDonePort = 0;
    }
#endif

    // Queued already: no wait. Else wait for it, unless timeout_ms is 0
    int ret = recvNow(link, data, size);
    if (ret < 0 && timeout_ms > 0) {
        fd_set fds;
        struct timeval tv;
        FD_ZERO(&fds);
        FD_SET(link->fd, &fds);

        tv.tv_sec = timeout_ms / 1000;
        tv.tv_usec = (timeout_ms % 1000) * 1000UL;

        if (select(link->fd+1, &fds, NULL, NULL, &tv) != 1) {
            return -1;
        }
        ret = recvNow(link, data, size);
    }
#ifdef SITL_REPLAY_WALLCLOCK
    if (ret >= 0) {
        replayDonePort = link->port;
    }
#endif
    return ret;
}
