/*
 * This file is part of Betaflight.
 *
 * Betaflight is free software. You can redistribute this software
 * and/or modify this software under the terms of the GNU General
 * Public License as published by the Free Software Foundation,
 * either version 3 of the License, or (at your option) any later
 * version.
 *
 * Betaflight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 *
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public
 * License along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

// The log files are written by a thread of their own: opening a file or a write can take tens of milliseconds, and the
// main loop must not wait for the disk. The main loop queues what it logs and goes on.

#include "platform.h"
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <dirent.h>
#include <common/maths.h>

#define LOGFILE_PREFIX "LOG"
#define LOGFILE_SUFFIX "BFL"
#define NAME_BUFFER_LENGTH 13   //file name template: LOG00001.BFL, 13 = 12 symbols + \0

#define STAGED_BYTES 4096
#define QUEUE_MAX_BYTES (64 * 1024 * 1024)  // a queue this long makes the main loop wait for the disk: nothing is lost

typedef enum {
    LOG_BEGIN,
    LOG_DATA,
    LOG_END,
} logItemType_e;

typedef struct logItem_s {
    struct logItem_s *next;
    logItemType_e type;
    size_t length;
    uint8_t data[];
} logItem_t;

// Main loop only
static bool logOpen = false;
static uint8_t staged[STAGED_BYTES];
static size_t stagedLength = 0;

// Shared, under queueLock
static pthread_mutex_t queueLock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t queueChanged = PTHREAD_COND_INITIALIZER;
static logItem_t *queueHead = NULL;
static logItem_t **queueTail = &queueHead;
static size_t queueBytes = 0;
static bool writerStop = false;

static pthread_t writer;
static bool writerStarted = false;
static int32_t largestLogFileNumber = 0;    // written by the writer thread

static void queueItem(logItemType_e type, const uint8_t *data, size_t length)
{
    logItem_t *item = malloc(sizeof(*item) + length);
    if (!item) {
        return;
    }
    item->next = NULL;
    item->type = type;
    item->length = length;
    if (length) {
        memcpy(item->data, data, length);
    }

    pthread_mutex_lock(&queueLock);
    while (queueBytes > QUEUE_MAX_BYTES) {
        pthread_cond_wait(&queueChanged, &queueLock);
    }
    *queueTail = item;
    queueTail = &item->next;
    queueBytes += length;
    pthread_cond_broadcast(&queueChanged);
    pthread_mutex_unlock(&queueLock);
}

static void queueStaged(void)
{
    if (stagedLength) {
        queueItem(LOG_DATA, staged, stagedLength);
        stagedLength = 0;
    }
}

static int32_t findLargestLogFileNumber(void)
{
    int32_t largest = 0;
    DIR *dir = opendir(".");
    if (!dir) {
        return largest;
    }

    struct dirent *entry;
    while ((entry = readdir(dir)) != NULL) {
        if (strlen(entry->d_name) == NAME_BUFFER_LENGTH - 1
            && strncmp(entry->d_name, LOGFILE_PREFIX, strlen(LOGFILE_PREFIX)) == 0
            && strncmp(entry->d_name + 9, LOGFILE_SUFFIX, strlen(LOGFILE_SUFFIX)) == 0) {

            char logSequenceNumberString[6];
            memcpy(logSequenceNumberString, entry->d_name + 3, 5);
            logSequenceNumberString[5] = '\0';
            largest = MAX((int32_t)atoi(logSequenceNumberString), largest);
        }
    }
    closedir(dir);
    return largest;
}

static FILE *createLogFile(void)
{
    // Numbers go on from the highest one, also when its file has been moved away since
    const int32_t number = MAX(findLargestLogFileNumber(), largestLogFileNumber) + 1;
    char filename[NAME_BUFFER_LENGTH];
    snprintf(filename, NAME_BUFFER_LENGTH, "%s%05u.%s", LOGFILE_PREFIX, (unsigned)number % 100000, LOGFILE_SUFFIX);
    FILE *file = fopen(filename, "wb");
    if (file) {
        __atomic_store_n(&largestLogFileNumber, number, __ATOMIC_RELAXED);
    } else {
        fprintf(stderr, "[blackbox] cannot create %s: this log is lost\n", filename);
    }
    return file;
}

static void *writerThread(void *arg)
{
    UNUSED(arg);
    FILE *file = NULL;

    pthread_mutex_lock(&queueLock);
    while (true) {
        while (!queueHead && !writerStop) {
            pthread_cond_wait(&queueChanged, &queueLock);
        }
        logItem_t *item = queueHead;
        if (!item) {
            break;  // stopped, and everything is written
        }
        queueHead = NULL;
        queueTail = &queueHead;
        queueBytes = 0;
        pthread_cond_broadcast(&queueChanged);
        pthread_mutex_unlock(&queueLock);

        while (item) {
            if (file && item->type != LOG_DATA) {
                fclose(file);
                file = NULL;
            }
            if (item->type == LOG_BEGIN) {
                file = createLogFile();
            } else if (item->type == LOG_DATA && file) {
                fwrite(item->data, item->length, 1, file);
            }
            logItem_t *next = item->next;
            free(item);
            item = next;
        }
        if (file) {
            fflush(file);
        }
        pthread_mutex_lock(&queueLock);
    }
    pthread_mutex_unlock(&queueLock);

    if (file) {
        fclose(file);
    }
    return NULL;
}

// At exit: the rest of the queue goes to the file
static void stopWriter(void)
{
    queueStaged();
    pthread_mutex_lock(&queueLock);
    writerStop = true;
    pthread_cond_broadcast(&queueChanged);
    pthread_mutex_unlock(&queueLock);
    pthread_join(writer, NULL);
}

bool blackboxVirtualOpen(void)
{
    if (!writerStarted && pthread_create(&writer, NULL, writerThread, NULL) == 0) {
        writerStarted = true;
        atexit(stopWriter);
    }
    return writerStarted;
}

void blackboxVirtualWrite(const uint8_t *buffer, uint32_t len)
{
    if (!logOpen) {
        return;
    }
    while (len) {
        const size_t part = MIN(len, STAGED_BYTES - stagedLength);
        memcpy(staged + stagedLength, buffer, part);
        stagedLength += part;
        buffer += part;
        len -= part;
        if (stagedLength == STAGED_BYTES) {
            queueStaged();
        }
    }
}

void blackboxVirtualPutChar(uint8_t value)
{
    blackboxVirtualWrite(&value, 1);
}

bool blackboxVirtualFlush(void)
{
    if (logOpen) {
        queueStaged();
    }
    return logOpen;
}

bool blackboxVirtualBeginLog(void)
{
    if (logOpen || !writerStarted) {
        return false;
    }
    queueItem(LOG_BEGIN, NULL, 0);
    logOpen = true;
    return true;
}

bool blackboxVirtualEndLog(void)
{
    if (logOpen) {
        queueStaged();
        queueItem(LOG_END, NULL, 0);
        logOpen = false;
    }
    return true;
}

void blackboxVirtualClose(void)
{
    blackboxVirtualEndLog();
}

int32_t blackboxVirtualLogFileNumber(void)
{
    return __atomic_load_n(&largestLogFileNumber, __ATOMIC_RELAXED);
}
