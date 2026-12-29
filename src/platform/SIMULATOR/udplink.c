/**
 * Copyright (c) 2017 cs8425
 *
 * This library is free software; you can redistribute it and/or modify it
 * under the terms of the MIT license.
 */

#include <stddef.h>
#include <stdio.h>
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

#ifdef _WIN32
// One ring per port carries the same bytes as UDP. Bump the name version for layout changes.
// Before select(), the receiver sets asleep and rechecks head. The sender publishes head
// before checking asleep, so either the receiver sees the packet or the sender wakes it via UDP.
#define RING_NAME "Local\\betaflight-sitl-ring1-%d"
#define RING_SLOTS 256
#define RING_LOOKS 64   // Poll UDP every 64 empty ring polls during a busy wait.

typedef struct {
    uint32_t size;
    uint8_t data[UDP_RING_BYTES];
} udpRingSlot_t;

typedef struct udpRing_s {
    uint32_t head;      // the sender's: messages put in so far
    uint32_t pad0;
    double answered;    // udpShareAnswered
    uint8_t pad1[48];
    uint32_t tail;      // the receiver's: messages taken so far
    uint32_t asleep;
    uint8_t pad2[56];
    udpRingSlot_t slots[RING_SLOTS];
} udpRing_t;

_Static_assert(sizeof(udpRingSlot_t) == 256 && offsetof(udpRingSlot_t, data) == 4, "ring layout: slot");
_Static_assert(offsetof(udpRing_t, head) == 0 && offsetof(udpRing_t, answered) == 8 && offsetof(udpRing_t, tail) == 64
    && offsetof(udpRing_t, asleep) == 68 && offsetof(udpRing_t, slots) == 128
    && sizeof(udpRing_t) == 128 + 256 * RING_SLOTS, "ring layout: ring");

// Keep the handles open: views keep the memory alive, but only handles keep the names available.
void udpShare(udpLink_t *const links[], int count)
{
    int opened = 0;
    for (; opened < count; opened++) {
        udpLink_t *link = links[opened];
        char name[64];
        snprintf(name, sizeof(name), RING_NAME, link->port);
        HANDLE map = CreateFileMappingA(INVALID_HANDLE_VALUE, NULL, PAGE_READWRITE, 0, sizeof(udpRing_t), name);
        if (!map) {
            break;
        }
        // Each ring has a single producer and consumer. Never join another instance's rings.
        if (GetLastError() == ERROR_ALREADY_EXISTS) {
            CloseHandle(map);
            break;
        }
        link->ring = MapViewOfFile(map, FILE_MAP_ALL_ACCESS, 0, 0, sizeof(udpRing_t));
        if (!link->ring) {
            CloseHandle(map);
            break;
        }
        link->ringHandle = map;
    }

    if (opened != count) {
        for (int i = 0; i < opened; i++) {
            UnmapViewOfFile(links[i]->ring);
            CloseHandle(links[i]->ringHandle);
            links[i]->ring = NULL;
            links[i]->ringHandle = NULL;
        }
    }
}

void udpShareAnswered(udpLink_t *link, double stamp)
{
    if (link->ring) {
        __atomic_store(&link->ring->answered, &stamp, __ATOMIC_SEQ_CST);
    }
}

static bool ringEmpty(const udpRing_t *ring)
{
    return __atomic_load_n(&ring->head, __ATOMIC_SEQ_CST) == ring->tail;
}

static int ringTake(udpRing_t *ring, void *data, size_t size)
{
    if (ringEmpty(ring)) {
        return -1;
    }
    const udpRingSlot_t *slot = &ring->slots[ring->tail % RING_SLOTS];
    const size_t n = slot->size < size ? slot->size : size;
    memcpy(data, slot->data, n);
    __atomic_store_n(&ring->tail, ring->tail + 1, __ATOMIC_RELEASE);
    return n;
}

// Full: dropped, as a datagram. Returns true when the receiver sleeps
static bool ringPut(udpRing_t *ring, const void *data, size_t size)
{
    if (size <= sizeof(ring->slots[0].data) && ring->head - __atomic_load_n(&ring->tail, __ATOMIC_ACQUIRE) < RING_SLOTS) {
        udpRingSlot_t *slot = &ring->slots[ring->head % RING_SLOTS];
        slot->size = size;
        memcpy(slot->data, data, size);
        __atomic_store_n(&ring->head, ring->head + 1, __ATOMIC_SEQ_CST);
    }
    return __atomic_load_n(&ring->asleep, __ATOMIC_SEQ_CST) != 0;
}
#else
void udpShare(udpLink_t *const links[], int count)
{
    (void)links;
    (void)count;
}

void udpShareAnswered(udpLink_t *link, double stamp)
{
    (void)link;
    (void)stamp;
}
#endif

int udpInit(udpLink_t* link, const char* addr, int port, bool isServer)
{
    int one = 1;

    *link = (udpLink_t){0};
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
#ifdef _WIN32
    if (link->ring && link->viaRing) {
        if (!ringPut(link->ring, data, size)) {
            return size;
        }
        data = "";
        size = 1;
    }
#endif
    return sendto(link->fd, (const char *)data, size, 0, (struct sockaddr *)&link->si, sizeof(link->si));
}

// Blocking waits must check both transports before sleeping.
static int recvNow(udpLink_t* link, void* data, size_t size, bool everywhere)
{
#ifdef _WIN32
    if (link->ring) {
        const int n = ringTake(link->ring, data, size);
        if (n >= 0) {
            link->fromRing = true;
            return n;
        }
        static unsigned looks;
        if (link->viaRing && !everywhere && ++looks % RING_LOOKS) {
            YieldProcessor();
            return -1;
        }
    }
#else
    (void)everywhere;
#endif
    socklen_t len = sizeof(link->si);
    int ret = recvfrom(link->fd, (char *)data, size, 0, (struct sockaddr *)&link->si, &len);
#ifdef _WIN32
    // Windows fails a datagram larger than the buffer, POSIX truncates it
    if (ret < 0 && WSAGetLastError() == WSAEMSGSIZE) {
        ret = size;
    }
    if (link->ring && ret >= 0) {
        if (ret <= 1) {
            return -1;  // the ring's alarm
        }
        link->fromRing = false;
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
    int ret = recvNow(link, data, size, timeout_ms > 0);
    if (ret < 0 && timeout_ms > 0) {
        fd_set fds;
        struct timeval tv;
        FD_ZERO(&fds);
        FD_SET(link->fd, &fds);

        tv.tv_sec = timeout_ms / 1000;
        tv.tv_usec = (timeout_ms % 1000) * 1000UL;

#ifdef _WIN32
        if (link->ring) {
            __atomic_store_n(&link->ring->asleep, 1, __ATOMIC_SEQ_CST);
            if (!ringEmpty(link->ring)) {
                tv.tv_sec = tv.tv_usec = 0;
            }
        }
#endif
        const int ready = select(link->fd+1, &fds, NULL, NULL, &tv);
#ifdef _WIN32
        if (link->ring) {
            __atomic_store_n(&link->ring->asleep, 0, __ATOMIC_SEQ_CST);
        } else
#endif
        if (ready != 1) {
            return -1;
        }
        ret = recvNow(link, data, size, true);
    }
#ifdef SITL_REPLAY_WALLCLOCK
    if (ret >= 0) {
        replayDonePort = link->port;
    }
#endif
    return ret;
}
