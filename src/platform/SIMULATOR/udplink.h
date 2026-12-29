/**
 * Copyright (c) 2017 cs8425
 *
 * This library is free software; you can redistribute it and/or modify it
 * under the terms of the MIT license.
 */

#ifndef __UDPLINK_H
#define __UDPLINK_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

#ifdef _WIN32
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <arpa/inet.h>
#include <netinet/in.h>
#endif

#ifdef __cplusplus
extern "C" {
#endif

#if (defined(__linux__) || defined(__APPLE__)) && __GCC_ATOMIC_INT_LOCK_FREE == 2 && __GCC_ATOMIC_LLONG_LOCK_FREE == 2
#define UDP_POSIX_SHM 1
#else
#define UDP_POSIX_SHM 0
#endif

struct udpRing_s;

typedef struct {
    int fd;
    struct sockaddr_in si;
    struct sockaddr_in recv;
    int port;
    char* addr;
    bool isServer;
    struct udpRing_s *ring;
    void *ringHandle;
    bool fromRing;          // Transport of the last received packet
    bool viaRing;           // Transport selected by the last accepted FDM packet
} udpLink_t;

#define UDP_RING_BYTES 252  // the largest message a ring takes

int udpInit(udpLink_t* link, const char* addr, int port, bool isServer);
int udpRecv(udpLink_t* link, void* data, size_t size, uint32_t timeout_ms);
int udpSend(udpLink_t* link, const void* data, size_t size);
// Offer shared memory for all lockstep links together, or keep using UDP.
void udpShare(udpLink_t *const links[], int count);
// Publish the echoed timestamp so a UDP peer can identify the active ring.
void udpShareAnswered(udpLink_t *link, double stamp);

#ifdef __cplusplus
} // extern "C"
#endif

#endif
