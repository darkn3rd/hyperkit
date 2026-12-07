/*-
 * Copyright (c) 2026 hyperkit contributors
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE AUTHOR AND CONTRIBUTORS ``AS IS'' AND
 * ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED.  IN NO EVENT SHALL THE AUTHOR OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS
 * OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
 * HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY
 * OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF
 * SUCH DAMAGE.
 */

/*
 * ARM PrimeCell PL011 UART connected to the host's stdin/stdout. Output is
 * written straight through, so the transmit FIFO always looks empty.
 */

#include <errno.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <termios.h>
#include <unistd.h>
#include <xhyve/arm64/arm64.h>

#define UARTDR		0x000
#define UARTRSR		0x004
#define UARTFR		0x018
#define UARTILPR	0x020
#define UARTIBRD	0x024
#define UARTFBRD	0x028
#define UARTLCR_H	0x02c
#define UARTCR		0x030
#define UARTIFLS	0x034
#define UARTIMSC	0x038
#define UARTRIS		0x03c
#define UARTMIS		0x040
#define UARTICR		0x044
#define UARTDMACR	0x048

#define FR_RXFE		(1u << 4)
#define FR_TXFF		(1u << 5)
#define FR_RXFF		(1u << 6)
#define FR_TXFE		(1u << 7)

#define INT_RX		(1u << 4)
#define INT_TX		(1u << 5)
#define INT_RT		(1u << 6)

#define RX_FIFO_SIZE	64u

static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t rx_space = PTHREAD_COND_INITIALIZER;
static uint8_t rx_fifo[RX_FIFO_SIZE];
static unsigned rx_head, rx_count;
static uint32_t ilpr, ibrd, fbrd, lcr_h, cr = 0x300, ifls = 0x12, imsc, dmacr;
static bool irq_level;
static pl011_irq_fn irq_fn;

static struct termios saved_tio;
static bool tio_saved;

/* PrimeCell peripheral and cell IDs at 0xfe0-0xffc identify a PL011 r1p5. */
static const uint8_t id_regs[8] = {
	0x11, 0x10, 0x14, 0x00, 0x0d, 0xf0, 0x05, 0xb1
};

static uint32_t
raw_status(void)
{
	uint32_t ris = INT_TX;

	if (rx_count > 0)
		ris |= INT_RX | INT_RT;
	return ris;
}

/* Called with lock held. */
static void
update_irq(void)
{
	bool level = (raw_status() & imsc) != 0;

	if (level != irq_level) {
		irq_level = level;
		irq_fn(level);
	}
}

static void
restore_tty(void)
{
	if (tio_saved)
		tcsetattr(STDIN_FILENO, TCSANOW, &saved_tio);
}

static void *
rx_thread(__attribute__((unused)) void *arg)
{
	uint8_t c;
	ssize_t n;

	for (;;) {
		n = read(STDIN_FILENO, &c, 1);
		if (n == 0)
			return NULL;
		if (n < 0) {
			if (errno == EINTR)
				continue;
			return NULL;
		}
		pthread_mutex_lock(&lock);
		while (rx_count == RX_FIFO_SIZE)
			pthread_cond_wait(&rx_space, &lock);
		rx_fifo[(rx_head + rx_count) % RX_FIFO_SIZE] = c;
		rx_count++;
		update_irq();
		pthread_mutex_unlock(&lock);
	}
}

int
pl011_init(pl011_irq_fn set_irq)
{
	struct termios tio;
	pthread_t tid;

	irq_fn = set_irq;

	if (isatty(STDIN_FILENO) && tcgetattr(STDIN_FILENO, &saved_tio) == 0) {
		tio_saved = true;
		atexit(restore_tty);
		tio = saved_tio;
		cfmakeraw(&tio);
		tcsetattr(STDIN_FILENO, TCSANOW, &tio);
	}
	if (pthread_create(&tid, NULL, rx_thread, NULL) != 0) {
		perror("hyperkit: uart thread");
		return -1;
	}
	pthread_detach(tid);
	return 0;
}

uint32_t
pl011_read(uint64_t offset)
{
	uint32_t v = 0;

	pthread_mutex_lock(&lock);
	switch (offset) {
	case UARTDR:
		if (rx_count > 0) {
			v = rx_fifo[rx_head];
			rx_head = (rx_head + 1) % RX_FIFO_SIZE;
			rx_count--;
			pthread_cond_signal(&rx_space);
			update_irq();
		}
		break;
	case UARTRSR:
		break;
	case UARTFR:
		v = FR_TXFE;
		if (rx_count == 0)
			v |= FR_RXFE;
		if (rx_count == RX_FIFO_SIZE)
			v |= FR_RXFF;
		break;
	case UARTILPR: v = ilpr; break;
	case UARTIBRD: v = ibrd; break;
	case UARTFBRD: v = fbrd; break;
	case UARTLCR_H: v = lcr_h; break;
	case UARTCR: v = cr; break;
	case UARTIFLS: v = ifls; break;
	case UARTIMSC: v = imsc; break;
	case UARTRIS: v = raw_status(); break;
	case UARTMIS: v = raw_status() & imsc; break;
	case UARTDMACR: v = dmacr; break;
	default:
		if (offset >= 0xfe0 && offset <= 0xffc && (offset & 3) == 0)
			v = id_regs[(offset - 0xfe0) / 4];
		break;
	}
	pthread_mutex_unlock(&lock);
	return v;
}

void
pl011_write(uint64_t offset, uint32_t value)
{
	uint8_t c;

	pthread_mutex_lock(&lock);
	switch (offset) {
	case UARTDR:
		c = (uint8_t)value;
		while (write(STDOUT_FILENO, &c, 1) < 0 && errno == EINTR)
			;
		break;
	case UARTILPR: ilpr = value; break;
	case UARTIBRD: ibrd = value; break;
	case UARTFBRD: fbrd = value; break;
	case UARTLCR_H: lcr_h = value; break;
	case UARTCR: cr = value; break;
	case UARTIFLS: ifls = value; break;
	case UARTIMSC:
		imsc = value & 0x7ff;
		update_irq();
		break;
	case UARTICR:
		/*
		 * RX and TX status follow the FIFO levels here, so there is
		 * nothing latched to clear.
		 */
		break;
	case UARTDMACR: dmacr = value; break;
	default:
		break;
	}
	pthread_mutex_unlock(&lock);
}
