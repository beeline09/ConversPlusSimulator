/*
 * hal_live.c — the STM32F407 of the virtual adapter: everything Core/Src/main.c calls, in real time.
 *
 * The firmware of convers-plus-adapter runs here on the computer in real time — the same code as on the
 * board; only the HAL layer is replaced:
 *
 *   time      the clock of the computer. HAL_Delay and __WFI() really wait: the loop turns on every event
 *             and on the tick interrupt once a millisecond, as on the board
 *   CAN1      the MM-CAN of the car. The emulator of the cluster writes every frame of the bus to our stdin
 *             ("RX 1 …"), and we write every frame the firmware transmits to stdout ("TX 1 …") for the
 *             emulator. The controller hears its own frames, as it does on a real bus
 *   CAN2      the bus on the head unit side: nobody else is on it
 *   USB CDC   a TCP port. The Android application connects to it as to the adapter over USB: packets of
 *             64 bytes; a client on the port is the host that has configured the device
 *   USART1    a TCP port too — the Bluetooth module, one interrupt per byte
 *   USART2    a third TCP port — the way to the Arduino (MCP2515)
 *
 * Four threads: the main one runs the firmware (the HAL calls back into it only from this thread, as the
 * interrupts do on the board); the reader of stdin and the keeper of the sockets only put what came into a
 * queue and wake the main thread; the writer of the journal alone writes to stdout, so that a slow or stuck
 * reader of the pipe can never stop the firmware.
 *
 * stdin, from the emulator:      RX <bus 1|2> <id hex> <dlc> <bytes hex…>   a frame of another node on the bus
 *                                ACK <bus 1|2> <0|1>                          there is somebody on the bus, or nobody
 *                                KEY <code> <1|0>                              a key of the head unit, pressed or released: the keys
 *                                                                             "Мультимедиа" of the page; the firmware hands it to the application
 * stdout, for the emulator:      TX <bus 1|2> <id hex> <dlc> <bytes hex…>   a frame the firmware has transmitted
 *                                U> <text>, U< <text>                       USB: to the host, from the host
 *                                B> <text>, B< <text>                       USART1, the same;  2>, 2< — USART2
 *                                PEER <usb|bt|u2> <0|1> <ip:port>           a client left a port, or came to it
 *                                DROP <bus> <id>                            no free mailbox: the frame is refused
 *                                READY                                     the firmware is initialised
 *                                TICK                                      once a second while the main loop turns
 *                                !! журнал: потеряно N строк                the reader of the journal lagged
 * Bytes that are not printable ASCII are written as \r, \n, \t or \xNN.
 *
 * Protocol v2 of the application (Core/Src/link_v2.c of the firmware): frames 0x00 <COBS> 0x00. From its first
 * valid frame a port is shown decoded, one line per frame, in the words of the old protocol where they exist:
 * SET_FRAME as "P<id> <period> <bytes>", SEND_FRAME as "T<id> <bytes>", SEND_MSG as the first frame of the message
 * and the number of frames that follow, ASBUILT as "A<addr>=<value>", a cluster frame as "CH <id> <bytes>" - so the
 * rest of the stand (the as-built of the configuration, the journal of the page) reads it as before.
 *
 * usage: adapter_sim <usb port> <bluetooth port> <arduino port> [all interfaces: 0|1]
 */
#include <arpa/inet.h>
#include <errno.h>
#include <inttypes.h>
#include <pthread.h>
#include <signal.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/select.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <unistd.h>
#include <time.h>

#include "stm32f4xx_hal.h"
#include "usb_device.h"
#include "main.h"
#include "hal_live.h"

#define MAX_BYTES 2048
#define V2_FRAME_MAX 518          /* type, number, length (2), up to 512 bytes of data, CRC (2) */

GPIO_TypeDef *GPIOA, *GPIOB, *GPIOC, *GPIOD, *GPIOE, *GPIOH, *GPIOG, *GPIOI;

static IWDG_TypeDef watchdogRegisters;
IWDG_TypeDef *IWDG = &watchdogRegisters;

void simWatchdogFrozen(void) {}

/* ---------- the clock, the lock, the output ---------- */

static struct timespec t0;

static int64_t micros(const struct timespec *ts) { return (int64_t) ts->tv_sec * 1000000 + ts->tv_nsec / 1000; }

static uint64_t nowUs(void) {
	struct timespec ts;
	clock_gettime(CLOCK_MONOTONIC, &ts);
	return (uint64_t) (micros(&ts) - micros(&t0));   /* со знаком: наносекунды нового отсчёта бывают меньше стартовых */
}

/* Guards the queue of items, the event table's use flags and the client descriptors. The condvar waits on
 * the clock of the system: a jump of that clock spoils one wait at most. */
static pthread_mutex_t mu = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t cv;                  /* signalled when an item comes in */

/* ---------- stdout: the journal ---------- */

/* Only the thread of the journal writes to stdout. Whoever reads it (the emulator) may lag or get stuck, the pipe
 * fills up and write blocks for a long time. On 25.12.2026 the whole stand stopped that way: the main thread of the
 * firmware hung in write under a lock, the keeper of the sockets on the same lock, and the application was no
 * longer heard. On the board there is no journal, and the firmware must work without it: the lines go into a ring,
 * when it overflows the oldest are dropped (a counter), and in the worst case only this thread blocks. */
#define MAX_LINES 1024
static char *lines[MAX_LINES];
static int lineHead, lineCount;
static uint64_t linesLost;
static pthread_mutex_t lineMu = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t lineCv;

static void out(const char *format, ...) __attribute__((format(printf, 1, 2)));
static void out(const char *format, ...) {
	va_list ap;
	va_start(ap, format);
	char *text = NULL;
	if (vasprintf(&text, format, ap) < 0) text = NULL;
	va_end(ap);
	if (!text) return;
	pthread_mutex_lock(&lineMu);
	if (lineCount == MAX_LINES) {
		free(lines[lineHead]);
		lineHead = (lineHead + 1) % MAX_LINES;
		lineCount--;
		linesLost++;
	}
	lines[(lineHead + lineCount) % MAX_LINES] = text;
	lineCount++;
	pthread_cond_signal(&lineCv);
	pthread_mutex_unlock(&lineMu);
}

static void *lineWriter(void *argument) {
	(void) argument;
	for (;;) {
		pthread_mutex_lock(&lineMu);
		while (lineCount == 0) pthread_cond_wait(&lineCv, &lineMu);
		char *text = lines[lineHead];
		lineHead = (lineHead + 1) % MAX_LINES;
		lineCount--;
		uint64_t lost = linesLost;
		linesLost = 0;
		pthread_mutex_unlock(&lineMu);
		fputs(text, stdout);
		fputc('\n', stdout);
		free(text);
		if (lost) fprintf(stdout, "!! журнал: потеряно %llu строк — читатель отстал\n", (unsigned long long) lost);
		fflush(stdout);
		pthread_mutex_lock(&lineMu);
		pthread_cond_broadcast(&lineCv);        /* outFlush waits until the ring is empty */
		pthread_mutex_unlock(&lineMu);
	}
	return NULL;
}

/* Before the exit: write out what is still in the ring (not longer than two seconds). */
static void outFlush(void) {
	uint64_t end = nowUs() + 2000000;
	pthread_mutex_lock(&lineMu);
	while (lineCount && nowUs() < end) {
		struct timespec ts;
		clock_gettime(CLOCK_REALTIME, &ts);
		ts.tv_nsec += 20000000L;                /* 20 ms: in case the signal came before the wait */
		if (ts.tv_nsec >= 1000000000L) {
			ts.tv_nsec -= 1000000000L;
			ts.tv_sec++;
		}
		pthread_cond_timedwait(&lineCv, &lineMu, &ts);
	}
	pthread_mutex_unlock(&lineMu);
}

static void hexBytes(char *text, size_t size, const uint8_t *data, uint16_t length) {
	size_t used = 0;
	for (uint16_t i = 0; i < length && used + 4 < size; i++) used += (size_t) snprintf(text + used, size - used, " %02X", data[i]);
}

static void outText(const char *tag, const uint8_t *data, uint16_t length);

/* ---------- protocol v2: frames of the application and the firmware, decoded for the journal ---------- */

enum { S_U_IN, S_U_OUT, S_B_IN, S_B_OUT, S_2_IN, S_2_OUT, STREAMS };

typedef struct {
	int active;                     /* the stream speaks v2: since its first valid frame */
	int started;                    /* a delimiter came: the bytes up to the next one are a frame */
	uint8_t code, run, zeroPending, overflow;
	uint16_t length;
	uint8_t frame[V2_FRAME_MAX];
} FrameDecoder;
static FrameDecoder decoders[STREAMS];

static uint16_t crcStep(uint16_t crc, const uint8_t *data, uint16_t length) {
	for (uint16_t i = 0; i < length; i++) {
		crc = (uint16_t) (crc ^ (uint16_t) (data[i] << 8));
		for (int bit = 0; bit < 8; bit++) crc = (crc & 0x8000) ? (uint16_t) ((crc << 1) ^ 0x1021) : (uint16_t) (crc << 1);
	}
	return crc;
}

static void frameText(char *text, size_t size, const uint8_t *frame, uint16_t length) {
	const uint8_t *p = frame + 4;
	uint16_t n = (uint16_t) (length - 6);
	uint16_t id = (uint16_t) (n >= 2 ? p[0] | (p[1] << 8) : 0);
	char hex[V2_FRAME_MAX * 3 + 1];
	size_t used = 0;
	hex[0] = 0;
	for (uint16_t i = 0; i < n && used + 4 < sizeof hex; i++) used += (size_t) snprintf(hex + used, sizeof hex - used, " %02X", p[i]);
	switch (frame[0]) {
	case 0x80: snprintf(text, size, "HELLO%s", hex); return;
	case 0x81: snprintf(text, size, "PING%s", hex); return;
	case 0x82: snprintf(text, size, "M%u%s", n >= 1 ? p[0] : 0, n > 1 ? hex + 3 : ""); return;
	case 0x83:
		if (n == 12) snprintf(text, size, "P%03X %u %02X %02X %02X %02X %02X %02X %02X %02X", id, p[2] | (p[3] << 8), p[4], p[5], p[6], p[7], p[8], p[9], p[10], p[11]);
		else snprintf(text, size, "SET_FRAME%s", hex);
		return;
	case 0x84: snprintf(text, size, "P%03X 0", id); return;
	case 0x85: snprintf(text, size, "P- clear all"); return;
	case 0x86: snprintf(text, size, "Q%03X%s", id, n >= 3 && p[2] == 0 ? " 0" : ""); return;
	case 0x87:
		if (n >= 3 && n == 3 + p[2] && p[2] <= 8) {
			char bytes[32];
			hexBytes(bytes, sizeof bytes, p + 3, p[2]);
			snprintf(text, size, "T%03X%s", id, bytes);
		} else snprintf(text, size, "SEND_FRAME%s", hex);
		return;
	case 0x88:
		if (n >= 3) {
			uint16_t len = (uint16_t) (n - 3);
			char first[32];
			uint8_t frame1[8];
			if (len <= 7) {
				memset(frame1, 0, 8);
				frame1[0] = (uint8_t) (len & 0xF);
				memcpy(frame1 + 1, p + 3, len);
				hexBytes(first, sizeof first, frame1, 8);
				snprintf(text, size, "T%03X%s", id, first);
			} else {
				uint16_t rest = (uint16_t) (len - 6);
				frame1[0] = (uint8_t) (0x10 | (len >> 8));
				frame1[1] = (uint8_t) len;
				memcpy(frame1 + 2, p + 3, 6);
				hexBytes(first, sizeof first, frame1, 8);
				snprintf(text, size, "T%03X%s  (+%u frames)  MSG%03X%s", id, first, (unsigned) ((rest + 6) / 7), id, hex + 6);
			}
		} else snprintf(text, size, "SEND_MSG%s", hex);
		return;
	case 0x89: if (n == 3) snprintf(text, size, "A%03X=%u", id, p[2]); else snprintf(text, size, "ASBUILT%s", hex); return;
	case 0x8A: {
		/* Команда встроенного режима: в журнале — теми же короткими именами, что были у строк старого протокола */
		if (n == 0) { snprintf(text, size, "MODE_CMD%s", hex); return; }
		uint32_t v = (uint32_t) (n >= 3 ? p[1] | (p[2] << 8) : n >= 2 ? p[1] : 0);
		const char *textArg = (const char *) p + (p[0] == 0x12 ? 2 : 1);
		int textLen = (int) (n - (p[0] == 0x12 ? 2 : 1));
		if (textLen < 0) textLen = 0;
		static const char * const mp3Kind = "PFTAB";
		switch (p[0]) {
		case 0x01: snprintf(text, size, "RM%lu", (unsigned long) v); return;
		case 0x02: snprintf(text, size, "RT%lu", (unsigned long) v); return;
		case 0x03: snprintf(text, size, "RC%lu", (unsigned long) v); return;
		case 0x04: snprintf(text, size, "RFF%lu.%02lu", (unsigned long) (v / 100), (unsigned long) (v % 100)); return;
		case 0x05: snprintf(text, size, "RFA%lu", (unsigned long) v); return;
		case 0x06: snprintf(text, size, "RR%.*s", textLen, textArg); return;
		case 0x10: snprintf(text, size, "CN%lu", (unsigned long) v); return;
		case 0x11: snprintf(text, size, "CC%lu", (unsigned long) v); return;
		case 0x12:
			if (n >= 2 && p[1] < 5) snprintf(text, size, "CT%c%.*s", mp3Kind[p[1]], textLen, textArg);
			else snprintf(text, size, "MODE_CMD 12%s", hex);
			return;
		case 0x13: snprintf(text, size, "CTC"); return;
		case 0x20: snprintf(text, size, "NE%lu", (unsigned long) v); return;
		case 0x21: snprintf(text, size, "NM%lu", (unsigned long) v); return;
		case 0x22: snprintf(text, size, "NB%lu.%02lu", (unsigned long) (v / 100), (unsigned long) (v % 100)); return;
		case 0x23: snprintf(text, size, "ND%lu.%lu", (unsigned long) (v / 10), (unsigned long) (v % 10)); return;
		case 0x24: snprintf(text, size, "NP%lu", (unsigned long) v); return;
		case 0x25: snprintf(text, size, "NA%lu", (unsigned long) v); return;
		case 0x26: snprintf(text, size, "NT%.*s", textLen, textArg); return;
		case 0x30: case 0x31: case 0x32: case 0x33: case 0x34:
			snprintf(text, size, "V%c%lu", "MNPVT"[p[0] - 0x30], (unsigned long) v); return;
		default: snprintf(text, size, "MODE_CMD %02X%s", p[0], hex); return;
		}
	}
	case 0x8B:
		if (n == 4 || n == 5) {
			//Пятый байт — пауза между сообщениями на одном id; без него она не меняется
			int used = snprintf(text, size, "CONFIG autofc=%u stmin=%u gap=%ums wait=%ums", p[0], p[1], p[2], p[3]);
			if (n == 5 && used > 0 && (size_t) used < size) {
				snprintf(text + used, size - used, " msggap=%ums", p[4]);
			}
		} else {
			snprintf(text, size, "CONFIG%s", hex);
		}
		return;
	case 0x00: if (n >= 14) snprintf(text, size, "HELLO proto=%u fw=%.*s up=%us mode=%u cyclic=%u caps=%u", p[0], 5, (const char *) p + 1,
			(unsigned) (p[6] | (p[7] << 8) | (p[8] << 16) | ((uint32_t) p[9] << 24)), p[10], p[11], p[12] | (p[13] << 8));
		else snprintf(text, size, "HELLO%s", hex); return;
	case 0x01: snprintf(text, size, "PONG%s", hex); return;
	case 0x02: {
		static const char * const status[] = { "ok", "bad arguments", "table full", "busy", "unknown type", "bad frame" };
		if (frame[5] == 1 && n >= 3 && p[2] != 0) snprintf(text, size, "ACK #%u bad arguments (command %02X)", p[0], p[2]);
		else if (frame[5] == 5) snprintf(text, size, "ACK #%u bad frame: %u bytes", p[0], p[2]);
		else snprintf(text, size, "ACK #%u %s", p[0], frame[5] < 6 ? status[frame[5]] : "?");
		return;
	}
	case 0x03: {
		/* метка (4), id (2), число байтов (1), 8 байтов кадра */
		char bytes[32];
		id = (uint16_t) (n >= 6 ? p[4] | (p[5] << 8) : 0);
		hexBytes(bytes, sizeof bytes, p + 7, n >= 15 ? 8 : 0);
		snprintf(text, size, "CH %03X%s", id, bytes);
		return;
	}
	case 0x04: {
		/* метка (4), id (2), длина (2), сообщение */
		id = (uint16_t) (n >= 6 ? p[4] | (p[5] << 8) : 0);
		snprintf(text, size, "MSG %03X%s", id, n >= 8 ? hex + 24 : hex);
		return;
	}
	case 0x05: {
		static const char * const status[] = { "sent", "no flow control", "no flow control after a block", "overflow", "aborted" };
		id = (uint16_t) (n >= 4 ? p[2] | (p[3] << 8) : 0);
		snprintf(text, size, "TX_RESULT #%u %s %03X", p[0], p[1] < 5 ? status[p[1]] : "?", id);
		return;
	}
	case 0x06: snprintf(text, size, "EVENT %u %u %u", p[0], n >= 3 ? p[1] | (p[2] << 8) : 0, n >= 5 ? p[3] | (p[4] << 8) : 0); return;
	case 0x07: {
		//Клавиша магнитолы: код и «нажата/отпущена»
		static const char *names[] = { "?", "VOL_UP", "VOL_DOWN", "TRACK_NEXT", "TRACK_PREV", "MODE" };
		const char *name = n >= 1 && p[0] <= 5 ? names[p[0]] : "?";
		snprintf(text, size, "KEY %s%s", name, n >= 2 && p[1] ? " down" : " up");
		return;
	}
	default: break;
	}
	snprintf(text, size, "type %02X%s", frame[0], hex);
}

/* A chunk of bytes that went through a port: decoded frames, one journal line each, or - for a port that speaks
   the old text protocol - the chunk as text, as before. Each stream is read by one thread only. */
static void outStream(int stream, const char *tag, const uint8_t *data, uint16_t length) {
	FrameDecoder *d = &decoders[stream];
	int atBoundary = d->length == 0 && d->code == 0;     /* nothing of a frame is being collected */
	if (!memchr(data, 0, length)) {
		/* No delimiter in the chunk: the old text protocol, or a line of it after v2 on the same port */
		uint16_t printable = 0;
		for (uint16_t i = 0; i < length; i++) if (data[i] >= 0x20 && data[i] < 0x7F) printable++;
		if ((!d->active && !d->started) || (atBoundary && printable + 2 >= length)) {
			outText(tag, data, length);
			if (d->active && (memchr(data, '\r', length) || memchr(data, '\n', length))) d->active = d->started = 0;
			return;
		}
	}
	for (uint16_t i = 0; i < length; i++) {
		uint8_t b = data[i];
		if (b == 0) {
			if (d->length) {
				int ok = !d->overflow && d->length >= 6 && (uint16_t) ((d->frame[2] | (d->frame[3] << 8)) + 6) == d->length
						&& crcStep(0xFFFF, d->frame, (uint16_t) (d->length - 2)) == (uint16_t) (d->frame[d->length - 2] | (d->frame[d->length - 1] << 8));
				if (ok) {
					char text[2048];
					frameText(text, sizeof text, d->frame, d->length);
					out("%s %s", tag, text);
					d->active = 1;
				}
				d->length = 0;
			}
			d->code = 0;
			d->run = 0;
			d->zeroPending = 0;
			d->overflow = 0;
			d->started = 1;
			continue;
		}
		if (!d->active && !d->started) continue;         /* a delimiter came, but no valid frame: the text is written below */
		if (d->run == 0) {
			if (d->zeroPending && d->length < V2_FRAME_MAX) d->frame[d->length++] = 0;
			d->code = b;
			d->run = (uint8_t) (b - 1);
			d->zeroPending = b != 0xFF;
			continue;
		}
		if (d->length < V2_FRAME_MAX) d->frame[d->length++] = b;
		else d->overflow = 1;
		d->run--;
	}
	if (!d->active) outText(tag, data, length);
}

static void outText(const char *tag, const uint8_t *data, uint16_t length) {
	char *text = malloc((size_t) length * 4 + 1);
	if (!text) return;
	size_t used = 0;
	for (uint16_t i = 0; i < length; i++) {
		uint8_t c = data[i];
		if (c == '\r' || c == '\n' || c == '\t') used += (size_t) sprintf(text + used, "\\%c", c == '\r' ? 'r' : c == '\n' ? 'n' : 't');
		else if (c >= 0x20 && c < 0x7F) text[used++] = (char) c;
		else used += (size_t) sprintf(text + used, "\\x%02X", c);
	}
	text[used] = 0;
	out("%s %s", tag, text);
	free(text);
}

/* ---------- what the other threads hand to the firmware ---------- */

enum { IT_CAN, IT_ACK, IT_USB, IT_UART, IT_HOST, IT_KEY, IT_QUIT };
typedef struct { int kind, a; uint32_t id; uint8_t dlc, data[8]; uint16_t len; uint8_t bytes[MAX_BYTES]; } Item;
#define MAX_ITEMS 1024
static Item items[MAX_ITEMS];
static int itemHead, itemCount;
static uint64_t itemsLost;                  /* the queue was full: on the board the overrun flag would be set */

static void itemPut(Item *it) {             /* fills the copy in the queue under the lock, then wakes the firmware */
	pthread_mutex_lock(&mu);
	if (itemCount == MAX_ITEMS) {
		itemsLost++;
	} else {
		items[(itemHead + itemCount) % MAX_ITEMS] = *it;
		itemCount++;
		pthread_cond_signal(&cv);
	}
	pthread_mutex_unlock(&mu);
}

static int itemGet(Item *it) {
	pthread_mutex_lock(&mu);
	int got = 0;
	if (itemCount > 0) {
		*it = items[itemHead];
		itemHead = (itemHead + 1) % MAX_ITEMS;
		itemCount--;
		got = 1;
	}
	pthread_mutex_unlock(&mu);
	return got;
}

/* The firmware waits here until something comes in or the moment passes. */
static void waitFor(uint64_t until) {
	pthread_mutex_lock(&mu);
	while (itemCount == 0) {
		uint64_t left = until > nowUs() ? until - nowUs() : 0;
		if (!left) break;
		struct timespec ts;
		clock_gettime(CLOCK_REALTIME, &ts);
		ts.tv_sec += (time_t) (left / 1000000);
		ts.tv_nsec += (long) (left % 1000000) * 1000;
		if (ts.tv_nsec >= 1000000000L) {
			ts.tv_nsec -= 1000000000L;
			ts.tv_sec++;
		}
		if (pthread_cond_timedwait(&cv, &mu, &ts) == ETIMEDOUT) break;
	}
	pthread_mutex_unlock(&mu);
}

/* ---------- the ports: USB, the Bluetooth module, the Arduino ---------- */

enum { P_USB, P_BT, P_U2, PORTS };
static const char *portName[PORTS] = {"usb", "bt", "u2"};
static struct { int listen, client; } ports[PORTS];
static int usbHost;                         /* a client is on the USB port: the host has configured the device */

/* Writes from the thread of the firmware; the keeper of the sockets closes a client only under the same lock — so
 * the descriptor is only looked up under it, never written to. A send that blocks with mu held stops the reader of
 * stdin (it waits for the same lock), the pipe from the emulator fills, and the whole stand with it. The socket does
 * not block: when the application does not read its port (busy, hung), the bytes are dropped — the controller of the
 * board answers "busy" just the same — and the firmware goes on; the loss is reported once a second. */
static uint32_t portDropped[PORTS];
static uint64_t portReport[PORTS];

static void portWrite(int port, const uint8_t *data, uint16_t length) {
	pthread_mutex_lock(&mu);
	int fd = ports[port].client;
	pthread_mutex_unlock(&mu);
	if (fd < 0) return;
	ssize_t sent = send(fd, data, length, MSG_DONTWAIT);
	if (sent >= 0 && (size_t) sent == length) return;
	portDropped[port] += (uint32_t) (sent < 0 ? length : length - sent);
	uint64_t n = nowUs();
	if (n >= portReport[port]) {
		portReport[port] = n + 1000000;
		out("!! %s: приложение не читает — потеряно %u байт", portName[port], (unsigned) portDropped[port]);
		portDropped[port] = 0;
	}
}

static void *sockets(void *argument) {
	(void) argument;
	for (;;) {
		fd_set readable;
		FD_ZERO(&readable);
		int top = -1;
		for (int p = 0; p < PORTS; p++) {
			FD_SET(ports[p].listen, &readable);
			if (ports[p].listen > top) top = ports[p].listen;
			pthread_mutex_lock(&mu);
			int client = ports[p].client;
			pthread_mutex_unlock(&mu);
			if (client >= 0) {
				FD_SET(client, &readable);
				if (client > top) top = client;
			}
		}
		int count = select(top + 1, &readable, NULL, NULL, NULL);
		if (count < 0) {
			if (errno == EINTR) continue;
			out("!! select: %s", strerror(errno));
			break;
		}
		for (int p = 0; p < PORTS; p++) {
			struct sockaddr_in peer = {0};
			socklen_t peerLength = sizeof peer;
			char where[64] = "?";
			if (FD_ISSET(ports[p].listen, &readable)) {
				int fd = accept(ports[p].listen, (struct sockaddr *) &peer, &peerLength);
				if (fd >= 0) {
					int one = 1;
					setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof one);
					setsockopt(fd, SOL_SOCKET, SO_NOSIGPIPE, &one, sizeof one);
					snprintf(where, sizeof where, "%s:%u", inet_ntoa(peer.sin_addr), (unsigned) ntohs(peer.sin_port));
					pthread_mutex_lock(&mu);
					if (ports[p].client >= 0) close(ports[p].client);   /* one application at a time, as one cable */
					ports[p].client = fd;
					pthread_mutex_unlock(&mu);
					out("PEER %s 1 %s", portName[p], where);
					if (p == P_USB) {
						Item it = {.kind = IT_HOST, .id = 1};
						itemPut(&it);
					}
				}
			}
			pthread_mutex_lock(&mu);
			int client = ports[p].client;
			pthread_mutex_unlock(&mu);
			if (client < 0 || !FD_ISSET(client, &readable)) continue;
			uint8_t buffer[MAX_BYTES];
			ssize_t got = recv(client, buffer, sizeof buffer, 0);
			if (got > 0) {
				outStream(p == P_USB ? S_U_IN : p == P_BT ? S_B_IN : S_2_IN, p == P_USB ? "U<" : p == P_BT ? "B<" : "2<", buffer, (uint16_t) got);
				Item it = {.kind = p == P_USB ? IT_USB : IT_UART, .a = p == P_U2 ? 1 : 0, .len = (uint16_t) got};
				memcpy(it.bytes, buffer, (size_t) got);
				itemPut(&it);
				continue;
			}
			pthread_mutex_lock(&mu);
			close(client);
			ports[p].client = -1;
			pthread_mutex_unlock(&mu);
			out("PEER %s 0 -", portName[p]);
			if (p == P_USB) {
				Item it = {.kind = IT_HOST, .id = 0};
				itemPut(&it);
			}
		}
	}
	return NULL;
}

static void *stdinReader(void *argument) {
	(void) argument;
	char *line = NULL;
	size_t capacity = 0;
	ssize_t length;
	while ((length = getline(&line, &capacity, stdin)) > 0) {
		int bus, dlc, after = 0;
		unsigned id, acked;
		if (sscanf(line, "RX %d %x %d%n", &bus, &id, &dlc, &after) == 3 && (bus == 1 || bus == 2)) {
			Item it = {.kind = IT_CAN, .a = bus - 1, .id = id, .dlc = (uint8_t) (dlc > 8 ? 8 : dlc < 0 ? 0 : dlc)};
			const char *p = line + after;
			for (int i = 0; i < it.dlc; i++) {
				int value;
				while (*p == ' ' || *p == '\t') p++;
				if (sscanf(p, "%x", &value) != 1) break;
				it.data[i] = (uint8_t) value;
				while (*p && !strchr(" \t\r\n", *p)) p++;
			}
			itemPut(&it);
		} else if (sscanf(line, "ACK %d %u", &bus, &acked) == 2 && (bus == 1 || bus == 2)) {
			Item it = {.kind = IT_ACK, .a = bus - 1, .id = acked ? 1 : 0};
			itemPut(&it);
		} else if (sscanf(line, "KEY %d %u", &bus, &acked) == 2 && bus >= 1 && bus <= 5) {
			Item it = {.kind = IT_KEY, .a = bus, .id = acked ? 1 : 0};   /* bus is the code of the key here */
			itemPut(&it);
		} else if (strncmp(line, "QUIT", 4) == 0) {
			Item it = {.kind = IT_QUIT};
			itemPut(&it);
		}
	}
	Item it = {.kind = IT_QUIT};             /* the emulator is gone: so are we */
	itemPut(&it);
	free(line);
	return NULL;
}

/* ---------- events on the clock: a frame transmitted, bytes out ---------- */

enum { EV_CAN_TX_DONE, EV_UART_TX_DONE, EV_USB_TX_DONE };
typedef struct { int used, kind, bus, index; uint64_t at; uint16_t len; uint8_t bytes[MAX_BYTES]; } Event;
#define MAX_EVENTS 64
static Event events[MAX_EVENTS];

static void fireEvent(Event *e);

static void schedule(uint64_t at, int kind, int bus, int index, const uint8_t *bytes, uint16_t len) {
	for (int i = 0; i < MAX_EVENTS; i++) {
		if (!events[i].used) {
			events[i].used = 1;
			events[i].kind = kind;
			events[i].bus = bus;
			events[i].index = index;
			events[i].at = at;
			events[i].len = len;
			if (len) memcpy(events[i].bytes, bytes, len);
			return;
		}
	}
	abort();
}

static int quitting;

static void deliverItem(Item *it) {
	switch (it->kind) {
	case IT_CAN: simCanFrame(it->a, it->id, it->dlc, it->data); break;
	case IT_ACK: simBus(it->a, it->id); break;
	case IT_USB:
		/* One transfer of the controller carries one packet of at most 64 bytes, and the library hands it to the firmware */
		for (uint16_t offset = 0; offset < it->len;) {
			uint16_t chunk = it->len - offset > 64 ? 64 : it->len - offset;
			cdc_received_data(it->bytes + offset, chunk);
			offset += chunk;
		}
		break;
	case IT_UART: simUartBytes(it->a, it->bytes, it->len); break;
	case IT_HOST: simUsbHost(it->id); break;
	case IT_KEY: linkV2Key((uint8_t) it->a, (uint8_t) it->id); break;
	case IT_QUIT: quitting = 1; break;
	}
}

/* Delivers what is due: the events whose moment has come and everything the other threads brought. The
 * firmware is called from here only — and it may call the HAL again from its callbacks, so a nested call
 * just returns: the outer one goes on with what became due meanwhile. */
static void pump(void) {
	static int inside;
	if (inside) return;
	inside = 1;
	for (;;) {
		uint64_t n = nowUs();
		int best = -1;
		for (int i = 0; i < MAX_EVENTS; i++) {
			if (events[i].used && events[i].at <= n && (best < 0 || events[i].at < events[best].at)) best = i;
		}
		Item it;
		int hasItem = itemGet(&it);
		if (best < 0 && !hasItem) break;
		if (best >= 0) {
			Event e = events[best];
			events[best].used = 0;
			fireEvent(&e);
		}
		if (hasItem) deliverItem(&it);
	}
	inside = 0;
}

/* ---------- CAN ---------- */

typedef struct { int used, completionScheduled; uint64_t done; uint32_t id; uint8_t dlc, data[8]; } Mailbox;
typedef struct { uint32_t id; uint8_t dlc, data[8]; } CanFrame;

typedef struct {
	CAN_HandleTypeDef *handle;
	Mailbox mailbox[3];
	uint64_t busFree;
	CanFrame rxFifo[3];      /* the receive FIFO of the bxCAN holds three messages */
	int rxCount;
	int echo, acked;
	uint64_t transmitted, refused, lost;
} CanBus;

static CanBus cans[2];

/* 47 bits around the data and up to 5 % of bit stuffing, at 125 kbit/s */
static uint64_t frameUs(uint8_t dlc) { return (uint64_t) ((47 + 8 * dlc) * 105 / 100) * 1000 / 125; }

/* The interrupt line of the receive FIFO stays active while there are messages, so the handler is entered again */
static void canReceiveInterrupt(int bus) {
	for (int guard = 0; guard < 16 && cans[bus].rxCount > 0; guard++) {
		HAL_CAN_RxFifo0MsgPendingCallback(cans[bus].handle);
	}
}

static void canPushReceived(int bus, uint32_t id, uint8_t dlc, const uint8_t *data) {
	CanBus *c = &cans[bus];
	if (c->rxCount >= 3) {
		c->lost++;
		return;
	}
	c->rxFifo[c->rxCount].id = id;
	c->rxFifo[c->rxCount].dlc = dlc;
	memcpy(c->rxFifo[c->rxCount].data, data, 8);
	c->rxCount++;
	canReceiveInterrupt(bus);
}

HAL_StatusTypeDef HAL_CAN_Init(CAN_HandleTypeDef *hcan) { (void) hcan; return HAL_OK; }
HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef *hcan, CAN_FilterTypeDef *filter) { (void) hcan; (void) filter; return HAL_OK; }
HAL_StatusTypeDef HAL_CAN_Start(CAN_HandleTypeDef *hcan) { (void) hcan; return HAL_OK; }
HAL_StatusTypeDef HAL_CAN_Stop(CAN_HandleTypeDef *hcan) { (void) hcan; return HAL_OK; }
HAL_StatusTypeDef HAL_CAN_Reset(CAN_HandleTypeDef *hcan) { (void) hcan; return HAL_OK; }
HAL_StatusTypeDef HAL_CAN_ActivateNotification(CAN_HandleTypeDef *hcan, uint32_t activeIts) { (void) hcan; (void) activeIts; return HAL_OK; }
uint32_t HAL_CAN_GetError(CAN_HandleTypeDef *hcan) { return hcan->ErrorCode; }

uint32_t HAL_CAN_GetTxMailboxesFreeLevel(CAN_HandleTypeDef *hcan) {
	pump();                                /* what has gone out since the last look is no longer in the mailboxes */
	int free = 0;
	for (int i = 0; i < 3; i++) if (!cans[hcan == cans[1].handle].mailbox[i].used) free++;
	return (uint32_t) free;
}

HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef *hcan, CAN_TxHeaderTypeDef *header, uint8_t data[], uint32_t *mailbox) {
	int bus = (hcan == cans[1].handle);
	CanBus *c = &cans[bus];
	int free = -1;
	for (int i = 0; i < 3; i++) {
		if (!c->mailbox[i].used) { free = i; break; }
	}
	uint8_t dlc = (uint8_t) (header->DLC > 8 ? 8 : header->DLC);
	if (free < 0) {
		c->refused++;
		out("DROP %d %03X", bus + 1, (unsigned) header->StdId);
		return HAL_ERROR;
	}
	uint64_t n = nowUs();
	uint64_t start = n > c->busFree ? n : c->busFree;
	c->busFree = start + frameUs(dlc);
	Mailbox *m = &c->mailbox[free];
	m->used = 1;
	m->completionScheduled = 0;
	m->done = c->busFree;
	m->id = header->StdId;
	m->dlc = dlc;
	for (int i = 0; i < 8; i++) m->data[i] = data[i];
	*mailbox = (uint32_t) free;
	if (c->acked) {
		m->completionScheduled = 1;
		schedule(m->done, EV_CAN_TX_DONE, bus, free, NULL, 0);
	}
	/* Without an acknowledgement the frame stays in its mailbox and is sent again and again */
	return HAL_OK;
}

HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef *hcan, uint32_t fifo, CAN_RxHeaderTypeDef *header, uint8_t data[]) {
	(void) fifo;
	CanBus *c = &cans[hcan == cans[1].handle];
	if (c->rxCount == 0) return HAL_ERROR;
	CanFrame first = c->rxFifo[0];
	for (int i = 1; i < c->rxCount; i++) c->rxFifo[i - 1] = c->rxFifo[i];
	c->rxCount--;
	memset(header, 0, sizeof *header);
	header->StdId = first.id;
	header->DLC = first.dlc;
	header->IDE = CAN_ID_STD;
	header->RTR = CAN_RTR_DATA;
	memcpy(data, first.data, 8);
	return HAL_OK;
}

void simCanFrame(int bus, uint32_t id, uint8_t dlc, const uint8_t *data) {
	canPushReceived(bus, id, dlc, data);
}

void simBus(int bus, int acked) {
	int wasAcked = cans[bus].acked;
	cans[bus].acked = acked;
	cans[bus].echo = 1;                    /* a node on a real bus hears its own frames */
	/* The bus answers again: the frames that waited in the mailboxes go out now, one after another */
	uint64_t n = nowUs(), at = n > cans[bus].busFree ? n : cans[bus].busFree;
	for (int i = 0; i < 3; i++) {
		Mailbox *m = &cans[bus].mailbox[i];
		if (!wasAcked && acked && m->used && !m->completionScheduled) {
			m->completionScheduled = 1;
			at += frameUs(m->dlc);
			m->done = at;
			schedule(at, EV_CAN_TX_DONE, bus, i, NULL, 0);
		}
	}
}

/* ---------- UART ---------- */

typedef struct {
	UART_HandleTypeDef *handle;
	uint8_t *rxPointer;
	int rxArmed;
	int txBusy;
	uint64_t bytesIn, bytesLostIn, bytesOut;
} Uart;

static Uart uarts[2];

/* Ten bits per byte at 115200 baud */
#define BYTE_US 87

HAL_StatusTypeDef HAL_UART_Init(UART_HandleTypeDef *huart) { huart->gState = HAL_UART_STATE_READY; huart->RxState = HAL_UART_STATE_READY; return HAL_OK; }

HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *huart, uint8_t *data, uint16_t length) {
	Uart *u = &uarts[huart == uarts[1].handle];
	(void) length;
	u->rxPointer = data;
	u->rxArmed = 1;
	huart->RxState = HAL_UART_STATE_BUSY_RX;
	return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_AbortReceive_IT(UART_HandleTypeDef *huart) {
	Uart *u = &uarts[huart == uarts[1].handle];
	u->rxArmed = 0;
	huart->RxState = HAL_UART_STATE_READY;
	return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *huart, uint8_t *data, uint16_t length, uint32_t timeout) {
	(void) timeout;
	/* The firmware waits here until every byte is out; what comes in meanwhile is delivered on the way */
	uint64_t end = nowUs() + (uint64_t) length * BYTE_US;
	while (nowUs() < end) {
		pump();
		waitFor(end);
	}
	pump();
	portWrite(huart == uarts[1].handle ? P_U2 : P_BT, data, length);
	uarts[huart == uarts[1].handle].bytesOut += length;
	outText(huart == uarts[1].handle ? "2>" : "B>", data, length);
	return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef *huart, uint8_t *data, uint16_t length) {
	int port = huart == uarts[1].handle ? 1 : 0;
	Uart *u = &uarts[port];
	if (u->txBusy) return HAL_BUSY;
	u->txBusy = 1;
	huart->gState = HAL_UART_STATE_BUSY_RX + 1;
	schedule(nowUs() + (uint64_t) length * BYTE_US, EV_UART_TX_DONE, port, 0, data, length);
	return HAL_OK;
}

void simUartBytes(int uart, const uint8_t *data, uint16_t length) {
	Uart *u = &uarts[uart];
	for (uint16_t i = 0; i < length; i++) {
		if (!u->rxArmed) {
			/* Nobody is waiting for the byte: in the hardware the overrun flag is set here */
			u->bytesLostIn++;
			continue;
		}
		*u->rxPointer = data[i];
		u->rxArmed = 0;
		u->handle->RxState = HAL_UART_STATE_READY;
		u->bytesIn++;
		HAL_UART_RxCpltCallback(u->handle);
	}
}

/* ---------- USB ---------- */

uint8_t CDC_Transmit_FS(uint8_t *Buf, uint16_t Len) {
	if (!usbHost || Len > MAX_BYTES) return USBD_FAIL;
	/* The controller reads the buffer by interrupt while the processor goes on; about one 64-byte packet
	 * leaves per frame of the bus, and then the library tells the firmware */
	schedule(nowUs() + (uint64_t) Len * 67 + 100, EV_USB_TX_DONE, 0, 0, Buf, Len);
	return USBD_OK;
}

void simUsbHost(int attached) {
	/* Plugging the host in ends with the configuration of the device, and the library tells the firmware */
	int wasAttached = usbHost;
	usbHost = attached;
	if (attached && !wasAttached) cdc_transmit_complete();
}

/* ---------- the rest of the HAL ---------- */

void HAL_GPIO_Init(GPIO_TypeDef *port, GPIO_InitTypeDef *init) { (void) port; (void) init; }
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState state) { (void) port; (void) pin; (void) state; }
void HAL_GPIO_TogglePin(GPIO_TypeDef *port, uint16_t pin) { (void) port; (void) pin; }
HAL_StatusTypeDef HAL_SPI_Init(SPI_HandleTypeDef *hspi) { (void) hspi; return HAL_OK; }
HAL_StatusTypeDef HAL_RCC_OscConfig(RCC_OscInitTypeDef *init) { (void) init; return HAL_OK; }
HAL_StatusTypeDef HAL_RCC_ClockConfig(RCC_ClkInitTypeDef *init, uint32_t latency) { (void) init; (void) latency; return HAL_OK; }
HAL_StatusTypeDef HAL_Init(void) { return HAL_OK; }

/* HAL adds one tick to the wait, and only the tick counter tells it that the time is over */
void HAL_Delay(uint32_t delay) {
	uint64_t end = nowUs() + (uint64_t) (delay + 1) * 1000;
	while (nowUs() < end) {
		pump();
		waitFor(end);
	}
	pump();
}

uint32_t HAL_GetTick(void) {
	pump();
	return (uint32_t) (nowUs() / 1000);
}

/* __WFI(): the processor sleeps until an interrupt comes — the tick every millisecond, the end of a transfer,
 * or a byte or a frame that the other threads brought. */
void simSleep(void) {
	pump();
	uint64_t n = nowUs(), wake = (n / 1000 + 1) * 1000;
	for (int i = 0; i < MAX_EVENTS; i++) {
		if (events[i].used && events[i].at < wake) wake = events[i].at;
	}
	if (wake > n) waitFor(wake);
	pump();
}

/* ---------- events ---------- */

static void fireEvent(Event *e) {
	if (e->kind == EV_CAN_TX_DONE) {
		Mailbox *m = &cans[e->bus].mailbox[e->index];
		cans[e->bus].transmitted++;
		char bytes[32];
		hexBytes(bytes, sizeof bytes, m->data, m->dlc);
		out("TX %d %03X %u%s", e->bus + 1, (unsigned) m->id, m->dlc, bytes);
		m->used = 0;
		if (cans[e->bus].echo) canPushReceived(e->bus, m->id, m->dlc, m->data);
	} else if (e->kind == EV_UART_TX_DONE) {
		Uart *u = &uarts[e->bus];
		u->txBusy = 0;
		u->bytesOut += e->len;
		portWrite(e->bus ? P_U2 : P_BT, e->bytes, e->len);
		outStream(e->bus ? S_2_OUT : S_B_OUT, e->bus ? "2>" : "B>", e->bytes, e->len);
		u->handle->gState = HAL_UART_STATE_READY;
		HAL_UART_TxCpltCallback(u->handle);
	} else {
		portWrite(P_USB, e->bytes, e->len);
		outStream(S_U_OUT, "U>", e->bytes, e->len);
		cdc_transmit_complete();
	}
}

/* ---------- the start ---------- */

void simAttach(CAN_HandleTypeDef *can1, CAN_HandleTypeDef *can2, UART_HandleTypeDef *uart1, UART_HandleTypeDef *uart2) {
	cans[0].handle = can1;
	cans[1].handle = can2;
	uarts[0].handle = uart1;
	uarts[1].handle = uart2;
	/* What MX_USARTx_UART_Init and HAL_UART_Init leave, as the firmware never gets there in the stand:
	 * the port of each handle, and both ports idle */
	uart1->Instance = USART1;
	uart2->Instance = USART2;
	can1->Instance = CAN1;
	can2->Instance = CAN2;
	uart1->gState = uart2->gState = HAL_UART_STATE_READY;
	uart1->RxState = uart2->RxState = HAL_UART_STATE_READY;
	cans[0].echo = cans[1].echo = 1;      /* the controller hears its own frames, as on a real bus */
	cans[0].acked = cans[1].acked = 1;    /* the emulator of the cluster and the head unit answer */
}

int main(int argc, char **argv) {
	if (argc < 5) {
		fprintf(stderr, "usage: adapter_sim <usb port> <bluetooth port> <arduino port> [all interfaces: 0|1]\n");
		return 2;
	}
	signal(SIGPIPE, SIG_IGN);
	clock_gettime(CLOCK_MONOTONIC, &t0);
	pthread_cond_init(&cv, NULL);
	pthread_cond_init(&lineCv, NULL);

	int all = atoi(argv[4]);
	for (int p = 0; p < PORTS; p++) {
		struct sockaddr_in address = {0};
		address.sin_family = AF_INET;
		address.sin_addr.s_addr = htonl(all ? INADDR_ANY : INADDR_LOOPBACK);
		address.sin_port = htons((uint16_t) atoi(argv[p + 1]));
		int fd = socket(AF_INET, SOCK_STREAM, 0), one = 1;
		if (fd < 0 || setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one) < 0 ||
			bind(fd, (struct sockaddr *) &address, sizeof address) < 0 || listen(fd, 4) < 0) {
			fprintf(stderr, "port %s: %s\n", portName[p], strerror(errno));
			return 3;
		}
		ports[p].listen = fd;
		ports[p].client = -1;
	}

	pthread_t thread;
	pthread_create(&thread, NULL, lineWriter, NULL);
	pthread_create(&thread, NULL, stdinReader, NULL);
	pthread_create(&thread, NULL, sockets, NULL);
	pthread_detach(thread);

	simSetup();
	out("READY");
	uint64_t tick = nowUs() + 1000000;
	while (!quitting) {
		simLoopBody();
		if (nowUs() >= tick) {                /* a sign of life: the main loop turns — the emulator sees the firmware stop */
			out("TICK");
			tick += 1000000;
		}
	}
	out("BYE");
	outFlush();
	return 0;
}

/* ---------- what the HAL declares __weak: empty unless the firmware defines it ---------- */

__attribute__((weak)) void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) { (void) huart; }
__attribute__((weak)) void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart) { (void) huart; }
__attribute__((weak)) void HAL_CAN_ErrorCallback(CAN_HandleTypeDef *hcan) { (void) hcan; }
__attribute__((weak)) void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan) { (void) hcan; }
__attribute__((weak)) void cdc_transmit_complete(void) {}
void MX_USB_DEVICE_Init(void) {}
