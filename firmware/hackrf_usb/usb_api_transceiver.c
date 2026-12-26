/*
 * Copyright 2012-2022 Great Scott Gadgets <info@greatscottgadgets.com>
 * Copyright 2012 Jared Boone
 * Copyright 2013 Benjamin Vernoux
 *
 * This file is part of HackRF.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2, or (at your option)
 * any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program; see the file COPYING.  If not, write to
 * the Free Software Foundation, Inc., 51 Franklin Street,
 * Boston, MA 02110-1301, USA.
 */

#include "usb_api_transceiver.h"

#include <stdbool.h>
#include <stddef.h>
#include <string.h>

#include <libopencm3/cm3/nvic.h>
#include <libopencm3/lpc43xx/gpdma.h>
#include <libopencm3/lpc43xx/usb.h>

#include <clock_gen.h>
#include <fixed_point.h>
#include <gpdma.h>
#include <leds.h>
#include <m0_state.h>
#include <operacake_sctimer.h>
#include <platform_detect.h>
#include <radio.h>
#include <sgpio.h>
#include <streaming.h>
#include <transceiver_mode.h>
#include <usb.h>
#include <usb_queue.h>
#include <usb_request.h>
#include <usb_type.h>

#include "usb_buffer.h"
#include "usb_endpoint.h"
#include "sample_counter.h"

#define USB_TRANSFER_SIZE 0x4000
#define DMA_TRANSFER_SIZE 0x2000

#define RX_IQ_BLOCK_SHIFT 14U
#define RX_IQ_BLOCK_MASK (USB_TRANSFER_SIZE - 1U)
#define RX_METADATA_SIZE 512U
#define RX_METADATA_GROUP_BLOCKS 16U
#define RX_METADATA_GROUP_MAGIC 0x47525010U
#define RX_METADATA_MAX_EVENTS 96U
/* The last 24 of the 96 edge slots hold a list of RF events (retunes, gain
 * changes): magic | number in this header, gain now, sequence number of the
 * first, then info, start and end sample index of each. */
#define RX_METADATA_MAX_EDGES 72U
#define RX_METADATA_RF_WORD (3U + RX_METADATA_MAX_EDGES)
#define RX_METADATA_RF_MAGIC 0x52460000U
#define RX_METADATA_RF_EVENTS 7U
#define RX_METADATA_DROPPED_WORD (3U + RX_METADATA_MAX_EVENTS)
#define RX_METADATA_HIGH_WATER_WORD (RX_METADATA_DROPPED_WORD + 1U)
#define RX_METADATA_CAPACITY_WORD (RX_METADATA_HIGH_WATER_WORD + 1U)
#define RX_METADATA_GROUP_MAGIC_WORD (RX_METADATA_CAPACITY_WORD + 1U)
#define RX_METADATA_GROUP_COUNT_WORD (RX_METADATA_GROUP_MAGIC_WORD + 1U)
#define RX_METADATA_FIRST_SAMPLE_WORD (RX_METADATA_GROUP_COUNT_WORD + 1U)
#define RX_METADATA_SHORTFALL_COUNT_WORD \
	(RX_METADATA_FIRST_SAMPLE_WORD + RX_METADATA_GROUP_BLOCKS)
#define RX_METADATA_LONGEST_SHORTFALL_WORD \
	(RX_METADATA_SHORTFALL_COUNT_WORD + 1U)
#define RX_METADATA_FILTERED_SOURCE0_WORD \
	(RX_METADATA_LONGEST_SHORTFALL_WORD + 1U)
#define RX_METADATA_FILTERED_SOURCE1_WORD \
	(RX_METADATA_FILTERED_SOURCE0_WORD + 1U)
#define RX_METADATA_RETUNE_COUNT_WORD \
	(RX_METADATA_FILTERED_SOURCE1_WORD + 1U)
#define RX_METADATA_RETUNE_INFO_WORD (RX_METADATA_RETUNE_COUNT_WORD + 1U)
#define RX_METADATA_RETUNE_START_WORD (RX_METADATA_RETUNE_INFO_WORD + 1U)
#define RX_METADATA_RETUNE_END_WORD (RX_METADATA_RETUNE_START_WORD + 1U)
#define RX_METADATA_MAGIC 0xDEADBEEFU
#define RX_FIRST_SAMPLE_RING_BLOCKS (RX_METADATA_GROUP_BLOCKS * 2U)
#define RX_FIRST_SAMPLE_RING_MASK (RX_FIRST_SAMPLE_RING_BLOCKS - 1U)

typedef char rx_metadata_must_fit[
	(RX_METADATA_RETUNE_END_WORD <
	 (RX_METADATA_SIZE / sizeof(uint32_t))) ? 1 : -1];
typedef char rf_events_must_fit[
	(RX_METADATA_RF_WORD + 3U + 3U * RX_METADATA_RF_EVENTS <=
	 RX_METADATA_DROPPED_WORD) ? 1 : -1];

#define BUF_HALF_MASK (USB_SAMP_BUFFER_SIZE >> 1)

// Unless we know the host knows our buffer size, we'll avoid leaving TX
// until we've transmitted all bytes sent by the host. This flag is cleared
// when the host requests our buffer size.
bool auto_tx_flush = true;

volatile uint32_t dma_started, dma_pending, usb_started, usb_completed;

static uint32_t receiver_first_samples[RX_FIRST_SAMPLE_RING_BLOCKS];

/*
 * Timed retune queue (Trinam). The host queues "at sample N tune to F" entries
 * a little ahead of time; rx_mode() applies each one when the sample counter
 * reaches N and reports, in the RX metadata block, how many it has applied and
 * the sample indices at which the last one started and finished. Sample
 * indices are in the stream's 31-bit epoch (the same values as the metadata
 * first-sample words). Single producer (USB ISR), single consumer (rx_mode).
 */
#define RETUNE_QUEUE_LEN 32U
#define RETUNE_SAMPLE_MASK 0x7FFFFFFFU
#define RETUNE_LATE_SAMPLES 1000U
#define RETUNE_FLAG_LATE (1U << 0)
#define RETUNE_FLAG_OVERFLOW (1U << 1)

/* band: bits 0-9 id, 16-18 LNA gain / 8 dB, 19-23 VGA gain / 2 dB, 24 amplifier,
 * 31 the gain is valid. Without bit 31 the gain stays and bits 0-15 are the id. */
#define RETUNE_HAS_GAIN (1U << 31)

struct retune_entry {
	uint32_t sample;  /* apply when the sample counter reaches this index */
	uint32_t band;    /* host's band id, echoed in the metadata; with RETUNE_HAS_GAIN also the gain */
	uint64_t freq_hz; /* centre frequency, as for SET_FREQ */
};

static struct retune_entry retune_rx_buffer;
static struct retune_entry retune_queue[RETUNE_QUEUE_LEN];
static volatile uint32_t retune_head; /* written by the USB ISR */
static volatile uint32_t retune_tail; /* written by rx_mode */
static volatile uint32_t retune_flags;
static uint32_t retune_count;
static uint32_t retune_last_info;
static uint32_t retune_last_start;
static uint32_t retune_last_end;
/* Absolute sample index minus (m0_count >> 1): it includes the samples the M0
 * skipped in shortfalls. Updated at every 16 KiB block boundary. */
static volatile uint32_t rx_sample_offset;

static uint32_t rx_sample_now(void)
{
	return ((m0_state.m0_count >> 1) + rx_sample_offset) & RETUNE_SAMPLE_MASK;
}

/*
 * RF events for the RX metadata. Only rx_mode() and what it calls use these.
 * The ring keeps the newest events that no header has carried yet; the
 * sequence number shows the host when older ones were overwritten.
 */
#define RF_EVENT_RING_LEN 16U
#define RF_EVENT_RETUNE (1U << 28) /* | band | queue fill << 16 | flags << 24 */
#define RF_EVENT_GAIN (2U << 28)   /* | LNA dB | VGA dB << 8 | amplifier << 16 */
/* A retune that also set the gain, one event so that short dwells don't fill the
 * list: | band | queue fill << 10 | LNA / 8 << 15 | VGA / 2 << 18 |
 * amplifier << 23 | flags << 24. The gain is what the radio has afterwards. */
#define RF_EVENT_RETUNE_GAIN (3U << 28)

struct rf_event {
	uint32_t info;
	uint32_t start; /* sample index before the change */
	uint32_t end;   /* and when all registers were written */
};

static struct rf_event rf_events[RF_EVENT_RING_LEN];
static uint32_t rf_event_head;
static uint32_t rf_event_tail;
static uint32_t rf_gain;

static uint32_t rx_gain_now(void)
{
	uint32_t const lna =
		radio_reg_read(&radio, RADIO_BANK_APPLIED, RADIO_GAIN_RX_IF);
	uint32_t const vga =
		radio_reg_read(&radio, RADIO_BANK_APPLIED, RADIO_GAIN_RX_BB);
	uint32_t const amp =
		radio_reg_read(&radio, RADIO_BANK_APPLIED, RADIO_GAIN_RX_RF);
	return (lna & 0xFFU) | ((vga & 0xFFU) << 8) | ((amp & 0xFFU) << 16);
}

static void rf_event_push(uint32_t info, uint32_t start, uint32_t end)
{
	struct rf_event* const e = &rf_events[rf_event_head % RF_EVENT_RING_LEN];
	e->info = info;
	e->start = start;
	e->end = end;
	++rf_event_head;
	if (rf_event_head - rf_event_tail > RF_EVENT_RING_LEN) {
		rf_event_tail = rf_event_head - RF_EVENT_RING_LEN;
	}
}

static void rf_note_gain(uint32_t start)
{
	uint32_t const gain = rx_gain_now();
	if (gain != rf_gain) {
		rf_gain = gain;
		rf_event_push(RF_EVENT_GAIN | gain, start, rx_sample_now());
	}
}

/* radio_update() while receiving: records when a gain change took effect. */
static void rx_radio_update(void)
{
	uint32_t const start = rx_sample_now();
	if (radio_update(&radio)) {
		rf_note_gain(start);
	}
}

static void rf_events_to_header(uint32_t* const words)
{
	uint32_t n = rf_event_head - rf_event_tail;
	if (n > RX_METADATA_RF_EVENTS) {
		n = RX_METADATA_RF_EVENTS; /* the rest goes into the next header */
	}
	words[0] = RX_METADATA_RF_MAGIC | n;
	words[1] = rf_gain;
	words[2] = rf_event_tail;
	for (uint32_t i = 0; i < n; ++i) {
		struct rf_event const* const e =
			&rf_events[rf_event_tail % RF_EVENT_RING_LEN];
		words[3U + 3U * i] = e->info;
		words[4U + 3U * i] = e->start;
		words[5U + 3U * i] = e->end;
		++rf_event_tail;
	}
}

static void retune_queue_reset(void)
{
	rf_event_head = 0;
	rf_event_tail = 0;
	rf_gain = rx_gain_now();
	retune_tail = retune_head;
	retune_flags = 0;
	retune_count = 0;
	retune_last_info = 0;
	retune_last_start = 0;
	retune_last_end = 0;
}

usb_request_status_t usb_vendor_request_queue_retune(
	usb_endpoint_t* const endpoint,
	const usb_transfer_stage_t stage)
{
	/* wValue 1 clears the queue (no data stage); otherwise 16 bytes follow. */
	if (endpoint->setup.value == 1U) {
		if (stage == USB_TRANSFER_STAGE_SETUP) {
			retune_tail = retune_head;
			usb_transfer_schedule_ack(endpoint->in);
		}
		return USB_REQUEST_STATUS_OK;
	}
	if (endpoint->setup.length != sizeof(struct retune_entry)) {
		return USB_REQUEST_STATUS_STALL;
	}
	if (stage == USB_TRANSFER_STAGE_SETUP) {
		usb_transfer_schedule_block(
			endpoint->out,
			&retune_rx_buffer,
			sizeof(retune_rx_buffer),
			NULL,
			NULL);
	} else if (stage == USB_TRANSFER_STAGE_DATA) {
		uint32_t const head = retune_head;
		if (head - retune_tail >= RETUNE_QUEUE_LEN) {
			retune_flags |= RETUNE_FLAG_OVERFLOW;
		} else {
			retune_queue[head % RETUNE_QUEUE_LEN] = retune_rx_buffer;
			retune_head = head + 1U;
		}
		usb_transfer_schedule_ack(endpoint->in);
	}
	return USB_REQUEST_STATUS_OK;
}

/* Apply the next queued retune if its sample index has been reached. */
static void retune_queue_service(void)
{
	uint32_t const tail = retune_tail;
	if (tail == retune_head) {
		return;
	}
	struct retune_entry const* const e = &retune_queue[tail % RETUNE_QUEUE_LEN];
	uint32_t const now = rx_sample_now();
	uint32_t const late = (now - e->sample) & RETUNE_SAMPLE_MASK;
	if (late >= (RETUNE_SAMPLE_MASK >> 1)) {
		return; /* not yet: "late" is a negative distance */
	}
	radio_reg_write(&radio, RADIO_BANK_REQUESTED, RADIO_FREQUENCY_RF, e->freq_hz * FP_ONE_HZ);
	radio_reg_write(&radio, RADIO_BANK_REQUESTED, RADIO_FREQUENCY_IF, RADIO_UNSET);
	radio_reg_write(&radio, RADIO_BANK_REQUESTED, RADIO_FREQUENCY_LO, RADIO_UNSET);
	radio_reg_write(&radio, RADIO_BANK_REQUESTED, RADIO_IMAGE_REJECT, RADIO_UNSET);
	bool const has_gain = (e->band & RETUNE_HAS_GAIN) != 0U;
	if (has_gain) {
		radio_reg_write(&radio, RADIO_BANK_REQUESTED, RADIO_GAIN_RX_RF, (e->band >> 24) & 1U);
		radio_reg_write(&radio, RADIO_BANK_REQUESTED, RADIO_GAIN_RX_IF, ((e->band >> 16) & 7U) * 8U);
		radio_reg_write(&radio, RADIO_BANK_REQUESTED, RADIO_GAIN_RX_BB, ((e->band >> 19) & 31U) * 2U);
	}
	radio_update(&radio);
	retune_last_end = rx_sample_now();
	retune_last_start = now;
	if (late > RETUNE_LATE_SAMPLES) {
		retune_flags |= RETUNE_FLAG_LATE;
	}
	retune_last_info = (e->band & 0xFFFFU) |
		(((retune_head - tail - 1U) & 0xFFU) << 16) |
		((retune_flags & 0xFFU) << 24);
	retune_flags &= ~RETUNE_FLAG_LATE;
	++retune_count;
	if (has_gain) {
		rf_gain = rx_gain_now();
		rf_event_push(
			RF_EVENT_RETUNE_GAIN | (e->band & 0x3FFU) |
				(((retune_last_info >> 16) & 31U) << 10) |
				(((rf_gain >> 3) & 7U) << 15) |
				(((rf_gain >> 9) & 31U) << 18) |
				(((rf_gain >> 16) & 1U) << 23) |
				(retune_last_info & 0x0F000000U),
			retune_last_start,
			retune_last_end);
	} else {
		rf_event_push(
			RF_EVENT_RETUNE | (retune_last_info & 0x0FFFFFFFU),
			retune_last_start,
			retune_last_end);
		rf_note_gain(now); /* a gain change that the same radio_update() applied */
	}
	retune_tail = tail + 1U;
}
static uint32_t receiver_metadata_buffers[2][RX_METADATA_SIZE / sizeof(uint32_t)];
static volatile bool receiver_metadata_buffer_available[2] = {true, true};

static uint32_t block_first_sample(uint32_t block_index)
{
	return block_index == 0U ? m0_state.block0_first_sample :
		m0_state.block1_first_sample;
}

typedef struct {
	uint32_t freq_mhz;
	uint32_t freq_hz;
} set_freq_params_t;

set_freq_params_t set_freq_params;

struct set_freq_explicit_params {
	uint64_t if_freq_hz; /* intermediate frequency */
	uint64_t lo_freq_hz; /* front-end local oscillator frequency */
	uint8_t path;        /* image rejection filter path */
};

struct set_freq_explicit_params explicit_params;

typedef struct {
	uint32_t freq_hz;
	uint32_t divider;
} set_sample_r_params_t;

set_sample_r_params_t set_sample_r_params;

void transceiver_dma_setup(void);

usb_request_status_t usb_vendor_request_set_baseband_filter_bandwidth(
	usb_endpoint_t* const endpoint,
	const usb_transfer_stage_t stage)
{
	if (stage == USB_TRANSFER_STAGE_SETUP) {
		const uint32_t bandwidth =
			(endpoint->setup.index << 16) | endpoint->setup.value;
		radio_reg_write(
			&radio,
			RADIO_BANK_REQUESTED,
			RADIO_BB_BANDWIDTH_TX,
			bandwidth);
		radio_reg_write(
			&radio,
			RADIO_BANK_REQUESTED,
			RADIO_BB_BANDWIDTH_RX,
			bandwidth);
		usb_transfer_schedule_ack(endpoint->in);
	}
	return USB_REQUEST_STATUS_OK;
}

usb_request_status_t usb_vendor_request_set_freq(
	usb_endpoint_t* const endpoint,
	const usb_transfer_stage_t stage)
{
	if (stage == USB_TRANSFER_STAGE_SETUP) {
		usb_transfer_schedule_block(
			endpoint->out,
			&set_freq_params,
			sizeof(set_freq_params_t),
			NULL,
			NULL);
	} else if (stage == USB_TRANSFER_STAGE_DATA) {
		const uint64_t freq =
			set_freq_params.freq_mhz * 1000000ULL + set_freq_params.freq_hz;
		radio_reg_write(
			&radio,
			RADIO_BANK_REQUESTED,
			RADIO_FREQUENCY_RF,
			freq * FP_ONE_HZ);
		radio_reg_write(
			&radio,
			RADIO_BANK_REQUESTED,
			RADIO_FREQUENCY_IF,
			RADIO_UNSET);
		radio_reg_write(
			&radio,
			RADIO_BANK_REQUESTED,
			RADIO_FREQUENCY_LO,
			RADIO_UNSET);
		radio_reg_write(
			&radio,
			RADIO_BANK_REQUESTED,
			RADIO_IMAGE_REJECT,
			RADIO_UNSET);
		usb_transfer_schedule_ack(endpoint->in);
	}
	return USB_REQUEST_STATUS_OK;
}

usb_request_status_t usb_vendor_request_set_freq_explicit(
	usb_endpoint_t* const endpoint,
	const usb_transfer_stage_t stage)
{
	if (stage == USB_TRANSFER_STAGE_SETUP) {
		usb_transfer_schedule_block(
			endpoint->out,
			&explicit_params,
			sizeof(struct set_freq_explicit_params),
			NULL,
			NULL);
	} else if (stage == USB_TRANSFER_STAGE_DATA) {
		radio_reg_write(
			&radio,
			RADIO_BANK_REQUESTED,
			RADIO_FREQUENCY_IF,
			explicit_params.if_freq_hz * FP_ONE_HZ);
		radio_reg_write(
			&radio,
			RADIO_BANK_REQUESTED,
			RADIO_FREQUENCY_LO,
			explicit_params.lo_freq_hz * FP_ONE_HZ);
		radio_reg_write(
			&radio,
			RADIO_BANK_REQUESTED,
			RADIO_IMAGE_REJECT,
			explicit_params.path);
		usb_transfer_schedule_ack(endpoint->in);
	}
	return USB_REQUEST_STATUS_OK;
}

/*
 * Convert fractional sample rate to units of 1/(2**36) Hz.
 */
static inline fp_28_36_t round_sample_rate(uint64_t num, uint32_t denom)
{
	uint64_t q1, r1, q2, r2, q3;

	if (denom == 0) {
		denom = 1;
	}

	q1 = num / denom;
	r1 = num % denom;

	q2 = (r1 << 32) / denom;
	r2 = (r1 << 32) % denom;

	q3 = ((r2 << 4) + (denom >> 1)) / denom;

	return (q1 << 36) + (q2 << 4) + q3;
}

usb_request_status_t usb_vendor_request_set_sample_rate_frac(
	usb_endpoint_t* const endpoint,
	const usb_transfer_stage_t stage)
{
	if (stage == USB_TRANSFER_STAGE_SETUP) {
		usb_transfer_schedule_block(
			endpoint->out,
			&set_sample_r_params,
			sizeof(set_sample_r_params_t),
			NULL,
			NULL);
	} else if (stage == USB_TRANSFER_STAGE_DATA) {
		uint32_t numerator = set_sample_r_params.freq_hz;
		uint32_t denominator = set_sample_r_params.divider;
		uint64_t value = round_sample_rate(numerator, denominator);
		radio_reg_write(&radio, RADIO_BANK_REQUESTED, RADIO_SAMPLE_RATE, value);
		usb_transfer_schedule_ack(endpoint->in);
	}
	return USB_REQUEST_STATUS_OK;
}

usb_request_status_t usb_vendor_request_set_amp_enable(
	usb_endpoint_t* const endpoint,
	const usb_transfer_stage_t stage)
{
	if (stage == USB_TRANSFER_STAGE_SETUP) {
		radio_reg_write(
			&radio,
			RADIO_BANK_REQUESTED,
			RADIO_GAIN_TX_RF,
			endpoint->setup.value);
		radio_reg_write(
			&radio,
			RADIO_BANK_REQUESTED,
			RADIO_GAIN_RX_RF,
			endpoint->setup.value);
		usb_transfer_schedule_ack(endpoint->in);
	}
	return USB_REQUEST_STATUS_OK;
}

usb_request_status_t usb_vendor_request_set_lna_gain(
	usb_endpoint_t* const endpoint,
	const usb_transfer_stage_t stage)
{
	if (stage == USB_TRANSFER_STAGE_SETUP) {
		uint8_t gain = endpoint->setup.index;
		radio_reg_write(&radio, RADIO_BANK_REQUESTED, RADIO_GAIN_RX_IF, gain);
		endpoint->buffer[0] = RADIO_OK;
		usb_transfer_schedule_block(
			endpoint->in,
			&endpoint->buffer,
			1,
			NULL,
			NULL);
		usb_transfer_schedule_ack(endpoint->out);
	}
	return USB_REQUEST_STATUS_OK;
}

usb_request_status_t usb_vendor_request_set_vga_gain(
	usb_endpoint_t* const endpoint,
	const usb_transfer_stage_t stage)
{
	if (stage == USB_TRANSFER_STAGE_SETUP) {
		uint8_t gain = endpoint->setup.index;
		radio_reg_write(&radio, RADIO_BANK_REQUESTED, RADIO_GAIN_RX_BB, gain);
		endpoint->buffer[0] = RADIO_OK;
		usb_transfer_schedule_block(
			endpoint->in,
			&endpoint->buffer,
			1,
			NULL,
			NULL);
		usb_transfer_schedule_ack(endpoint->out);
	}
	return USB_REQUEST_STATUS_OK;
}

usb_request_status_t usb_vendor_request_set_txvga_gain(
	usb_endpoint_t* const endpoint,
	const usb_transfer_stage_t stage)
{
	if (stage == USB_TRANSFER_STAGE_SETUP) {
		uint8_t gain = endpoint->setup.index;
		radio_reg_write(&radio, RADIO_BANK_REQUESTED, RADIO_GAIN_TX_IF, gain);
		endpoint->buffer[0] = RADIO_OK;
		usb_transfer_schedule_block(
			endpoint->in,
			&endpoint->buffer,
			1,
			NULL,
			NULL);
		usb_transfer_schedule_ack(endpoint->out);
	}
	return USB_REQUEST_STATUS_OK;
}

usb_request_status_t usb_vendor_request_set_antenna_enable(
	usb_endpoint_t* const endpoint,
	const usb_transfer_stage_t stage)
{
	switch (detected_platform()) {
	case BOARD_ID_HACKRF1_OG:
	case BOARD_ID_HACKRF1_R9:
	case BOARD_ID_PRALINE:
		// supported
		break;
	default:
		return USB_REQUEST_STATUS_STALL;
	}

	if (stage == USB_TRANSFER_STAGE_SETUP) {
		radio_reg_write(
			&radio,
			RADIO_BANK_REQUESTED,
			RADIO_BIAS_TEE,
			endpoint->setup.value);
		usb_transfer_schedule_ack(endpoint->in);
	}
	return USB_REQUEST_STATUS_OK;
}

static volatile uint32_t _tx_underrun_limit;
static volatile uint32_t _rx_overrun_limit;

volatile transceiver_request_t transceiver_request = {
	.mode = TRANSCEIVER_MODE_OFF,
	.seq = 0,
};

void transceiver_usb_setup_complete(usb_endpoint_t* const endpoint)
{
	if (transceiver_request.mode == TRANSCEIVER_MODE_TX &&
	    endpoint->setup.request == 1 && auto_tx_flush) {
		// This is a request to leave TX mode. Do so but NAK for now.
		request_transceiver_mode(endpoint->setup.value);
	} else {
		usb_setup_complete(endpoint);
	}
}

// Must be called from an atomic context (normally USB ISR)
void request_transceiver_mode(transceiver_mode_t mode)
{
	/* The active mode loop observes seq and flushes from transceiver_shutdown(). */
	transceiver_request.mode = mode;
	transceiver_request.seq++;
}

void transceiver_shutdown(void)
{
	baseband_streaming_disable(&sgpio_config);
	operacake_sctimer_reset_state();

	usb_endpoint_flush(&usb_endpoint_bulk_in);
	usb_endpoint_flush(&usb_endpoint_bulk_out);

	led_off(LED2);
	led_off(LED3);
	radio_switch_opmode(&radio, TRANSCEIVER_MODE_OFF);
	m0_set_mode(M0_MODE_IDLE);
}

void transceiver_startup(const transceiver_mode_t mode)
{
	dma_started = 0;
	dma_pending = 0;
	usb_started = 0;
	usb_completed = 0;

	transceiver_dma_setup();

	radio_switch_opmode(&radio, mode);

	switch (mode) {
	case TRANSCEIVER_MODE_RX_SWEEP:
	case TRANSCEIVER_MODE_RX:
		led_off(LED3);
		led_on(LED2);
		m0_set_mode(M0_MODE_RX);
		m0_state.shortfall_limit = _rx_overrun_limit;
		break;
	case TRANSCEIVER_MODE_TX:
		led_off(LED2);
		led_on(LED3);
		m0_set_mode(M0_MODE_TX_START);
		m0_state.shortfall_limit = _tx_underrun_limit;
		break;
	default:
		break;
	}

	activate_best_clock_source();
}

usb_request_status_t usb_vendor_request_set_transceiver_mode(
	usb_endpoint_t* const endpoint,
	const usb_transfer_stage_t stage)
{
	if (stage == USB_TRANSFER_STAGE_SETUP) {
		switch (endpoint->setup.value) {
		case TRANSCEIVER_MODE_OFF:
		case TRANSCEIVER_MODE_RX:
		case TRANSCEIVER_MODE_TX:
		case TRANSCEIVER_MODE_RX_SWEEP:
		case TRANSCEIVER_MODE_CPLD_UPDATE:
			request_transceiver_mode(endpoint->setup.value);
			usb_transfer_schedule_ack(endpoint->in);
			return USB_REQUEST_STATUS_OK;
		default:
			return USB_REQUEST_STATUS_STALL;
		}
	} else {
		return USB_REQUEST_STATUS_OK;
	}
}

usb_request_status_t usb_vendor_request_set_hw_sync_mode(
	usb_endpoint_t* const endpoint,
	const usb_transfer_stage_t stage)
{
	if (stage == USB_TRANSFER_STAGE_SETUP) {
		radio_reg_write(
			&radio,
			RADIO_BANK_REQUESTED,
			RADIO_TRIGGER,
			endpoint->setup.value);
		usb_transfer_schedule_ack(endpoint->in);
	}
	return USB_REQUEST_STATUS_OK;
}

usb_request_status_t usb_vendor_request_set_tx_underrun_limit(
	usb_endpoint_t* const endpoint,
	const usb_transfer_stage_t stage)
{
	if (stage == USB_TRANSFER_STAGE_SETUP) {
		uint32_t value = (endpoint->setup.index << 16) + endpoint->setup.value;
		_tx_underrun_limit = value;
		usb_transfer_schedule_ack(endpoint->in);
	}
	return USB_REQUEST_STATUS_OK;
}

usb_request_status_t usb_vendor_request_set_rx_overrun_limit(
	usb_endpoint_t* const endpoint,
	const usb_transfer_stage_t stage)
{
	if (stage == USB_TRANSFER_STAGE_SETUP) {
		uint32_t value = (endpoint->setup.index << 16) + endpoint->setup.value;
		_rx_overrun_limit = value;
		usb_transfer_schedule_ack(endpoint->in);
	}
	return USB_REQUEST_STATUS_OK;
}

usb_request_status_t usb_vendor_request_get_buffer_size(
	usb_endpoint_t* const endpoint,
	const usb_transfer_stage_t stage)
{
	if (stage == USB_TRANSFER_STAGE_SETUP) {
		uint32_t value = USB_SAMP_BUFFER_SIZE + USB_BULK_BUFFER_SIZE;
		endpoint->buffer[0] = value & 0xff;
		endpoint->buffer[1] = (value & 0xff00) >> 8;
		endpoint->buffer[2] = (value & 0xff0000) >> 16;
		endpoint->buffer[3] = (value & 0xff000000) >> 24;
		usb_transfer_schedule_block(
			endpoint->in,
			&endpoint->buffer,
			4,
			NULL,
			NULL);
		usb_transfer_schedule_ack(endpoint->out);

		// We now know the host is aware of our buffer size, so it
		// can make its own decisions about flushing the buffer.
		auto_tx_flush = false;

		return USB_REQUEST_STATUS_OK;
	}
	return USB_REQUEST_STATUS_OK;
}

/* clang-format off */

// Which GPDMA channel to use.
const uint32_t DMA_CHANNEL = 1;

// GPDMA CCONFIG register setting.
const uint32_t DMA_CONFIG =
	  GPDMA_CCONFIG_FLOWCNTRL(0) // memory-to-memory
	| GPDMA_CCONFIG_IE(0)        // no error interrupt
	| GPDMA_CCONFIG_ITC(1)       // terminal count interrupt
	| GPDMA_CCONFIG_L(0)         // do not lock
	| GPDMA_CCONFIG_H(0);        // do not halt

// GPDMA CCONTROL register setting (excluding TRANSFERSIZE field).
const uint32_t DMA_CONTROL =
	  GPDMA_CCONTROL_SBSIZE(7) // 256-transfer src bursts
	| GPDMA_CCONTROL_DBSIZE(7) // 256-transfer dst bursts
	| GPDMA_CCONTROL_SWIDTH(2) // 32-bit src transfers
	| GPDMA_CCONTROL_DWIDTH(2) // 32-bit dst transfers
	| GPDMA_CCONTROL_S(0)      // AHB Master 0
	| GPDMA_CCONTROL_D(1)      // AHB Master 1
	| GPDMA_CCONTROL_SI(1)     // increment source
	| GPDMA_CCONTROL_DI(1)     // increment destination
	| GPDMA_CCONTROL_PROT1(0)  // user mode
	| GPDMA_CCONTROL_PROT2(0)  // not bufferable
	| GPDMA_CCONTROL_PROT3(0)  // not cacheable
	| GPDMA_CCONTROL_I(1);     // interrupt enabled

/* clang-format on */

// Called before any sequence of DMA transfers.
void transceiver_dma_setup(void)
{
	gpdma_controller_enable();
	GPDMA_CCONFIG(DMA_CHANNEL) = DMA_CONFIG;
	GPDMA_CCONTROL(DMA_CHANNEL) = DMA_CONTROL;
	GPDMA_CLLI(DMA_CHANNEL) = 0;
	GPDMA_INTTCCLEAR = (1 << DMA_CHANNEL);
	nvic_enable_irq(NVIC_DMA_IRQ);
}

// Called to start each DMA transfer.
void transceiver_start_dma(void* src, void* dest, size_t size)
{
	uint32_t num_transfers = size >> 2;
	GPDMA_CCONTROL(DMA_CHANNEL) = DMA_CONTROL | num_transfers;
	GPDMA_CSRCADDR(DMA_CHANNEL) = (uint32_t) src;
	GPDMA_CDESTADDR(DMA_CHANNEL) = (uint32_t) dest;
	dma_pending = size;
	gpdma_channel_enable(DMA_CHANNEL);
}

// Called when a DMA transfer completes.
void dma_isr(void)
{
	gpdma_channel_disable(DMA_CHANNEL);
	GPDMA_INTTCCLEAR = (1 << DMA_CHANNEL);
	m0_state.m4_count += dma_pending;
	dma_pending = 0;
}

void transceiver_bulk_transfer_complete(void* user_data, unsigned int bytes_transferred)
{
	(void) user_data;
	usb_completed += bytes_transferred;
}

static void receiver_metadata_transfer_complete(
	void* user_data,
	unsigned int bytes_transferred)
{
	(void) bytes_transferred;
	*((volatile bool*) user_data) = true;
}

static bool receiver_transfer_schedule(
	uint32_t seq,
	void* data,
	uint32_t length,
	transfer_completion_cb completion_cb,
	void* user_data)
{
	while (transceiver_request.seq == seq) {
		if (usb_transfer_schedule(
				&usb_endpoint_bulk_in,
				data,
				length,
				completion_cb,
				user_data) == 0) {
			return true;
		}
		/* Waiting for a free transfer takes up to 0.4 ms after every
		 * metadata block: retunes must not wait for it. */
		retune_queue_service();
		rx_radio_update();
	}
	return false;
}

typedef enum {
	DIRECTION_RX,
	DIRECTION_TX,
} direction_t;

void start_dma_if_possible(direction_t direction, size_t size)
{
	if (dma_pending) {
		return;
	}

	uint32_t sampling_completed = m0_state.m0_count;
	uint32_t dma_completed = m0_state.m4_count;
	uint32_t samp_offset = dma_started & USB_SAMP_BUFFER_MASK;
	uint32_t bulk_offset = dma_started & USB_BULK_BUFFER_MASK;
	uint32_t data_available, space_in_use, space_available, samp_buf_margin;
	uint8_t *dest, *src;

	if (direction == DIRECTION_RX) {
		data_available = sampling_completed - dma_started;
		space_in_use = usb_completed - dma_completed;
		space_available = USB_BULK_BUFFER_SIZE - space_in_use;
		samp_buf_margin = USB_SAMP_BUFFER_SIZE - data_available;
		src = &usb_samp_buffer[samp_offset];
		dest = &usb_bulk_buffer[bulk_offset];
	} else {
		data_available = usb_completed - dma_started;
		space_in_use = dma_completed - sampling_completed;
		space_available = USB_SAMP_BUFFER_SIZE - space_in_use;
		samp_buf_margin = space_in_use;
		src = &usb_bulk_buffer[bulk_offset];
		dest = &usb_samp_buffer[samp_offset];
	}

	if (data_available < size || size > space_available) {
		return;
	}

	uint32_t m0_buf_half = sampling_completed & BUF_HALF_MASK;
	uint32_t dma_buf_half = dma_started & BUF_HALF_MASK;
	bool same_buf_half = m0_buf_half == dma_buf_half;

	if (same_buf_half && samp_buf_margin >= (USB_SAMP_BUFFER_SIZE / 2)) {
		return;
	}

	if (direction == DIRECTION_RX &&
	    (dma_started & RX_IQ_BLOCK_MASK) == 0U) {
		uint32_t const block_number = dma_started >> RX_IQ_BLOCK_SHIFT;
		uint32_t const sample_buffer_block = block_number & 0x1U;
		uint32_t const first_sample = block_first_sample(sample_buffer_block);
		receiver_first_samples[block_number & RX_FIRST_SAMPLE_RING_MASK] =
			first_sample;
		rx_sample_offset = first_sample - (dma_started >> 1);
	}

	transceiver_start_dma(src, dest, size);

	dma_started += size;
}

static bool start_rx_usb_if_possible(uint32_t seq, uint32_t* metadata_sequence)
{
	uint32_t const dma_completed = m0_state.m4_count;
	if ((dma_completed - usb_started) < USB_TRANSFER_SIZE) {
		return true;
	}

	uint32_t const completed_block_count =
		(usb_started >> RX_IQ_BLOCK_SHIFT) + 1U;
	bool const completes_group =
		(completed_block_count % RX_METADATA_GROUP_BLOCKS) == 0U;
	uint32_t const metadata_index = *metadata_sequence & 0x1U;
	if (completes_group &&
	    !receiver_metadata_buffer_available[metadata_index]) {
		return true;
	}

	uint8_t* const iq = &usb_bulk_buffer[usb_started & USB_BULK_BUFFER_MASK];
	if (!receiver_transfer_schedule(
			seq,
			iq,
			USB_TRANSFER_SIZE,
			transceiver_bulk_transfer_complete,
			NULL)) {
		return false;
	}
	usb_started += USB_TRANSFER_SIZE;

	if (!completes_group) {
		return true;
	}

	uint32_t* const header = receiver_metadata_buffers[metadata_index];
	uint32_t const first_block_number =
		completed_block_count - RX_METADATA_GROUP_BLOCKS;
	memset(header, 0, RX_METADATA_SIZE);
	header[0] = RX_METADATA_MAGIC;
	for (uint32_t i = 0; i < RX_METADATA_GROUP_BLOCKS; ++i) {
		uint32_t const first_sample = receiver_first_samples[
			(first_block_number + i) & RX_FIRST_SAMPLE_RING_MASK];
		header[RX_METADATA_FIRST_SAMPLE_WORD + i] = first_sample;
		if (i == RX_METADATA_GROUP_BLOCKS - 1U) {
			header[1] = first_sample;
		}
	}
	header[2] = sample_counter_capture_drain_packed(
		&header[3],
		RX_METADATA_MAX_EDGES);
	rf_events_to_header(&header[RX_METADATA_RF_WORD]);
	header[RX_METADATA_DROPPED_WORD] = sample_counter_capture_dropped();
	header[RX_METADATA_HIGH_WATER_WORD] = sample_counter_capture_high_water();
	header[RX_METADATA_CAPACITY_WORD] = sample_counter_capture_capacity();
	header[RX_METADATA_GROUP_MAGIC_WORD] = RX_METADATA_GROUP_MAGIC;
	header[RX_METADATA_GROUP_COUNT_WORD] = RX_METADATA_GROUP_BLOCKS;
	header[RX_METADATA_SHORTFALL_COUNT_WORD] = m0_state.num_shortfalls;
	header[RX_METADATA_LONGEST_SHORTFALL_WORD] = m0_state.longest_shortfall;
	header[RX_METADATA_FILTERED_SOURCE0_WORD] =
		sample_counter_capture_filtered(0U);
	header[RX_METADATA_FILTERED_SOURCE1_WORD] =
		sample_counter_capture_filtered(1U);
	header[RX_METADATA_RETUNE_COUNT_WORD] = retune_count;
	header[RX_METADATA_RETUNE_INFO_WORD] = retune_last_info;
	header[RX_METADATA_RETUNE_START_WORD] = retune_last_start;
	header[RX_METADATA_RETUNE_END_WORD] = retune_last_end;
	receiver_metadata_buffer_available[metadata_index] = false;

	if (!receiver_transfer_schedule(
			seq,
			header,
			RX_METADATA_SIZE,
			receiver_metadata_transfer_complete,
			(void*) &receiver_metadata_buffer_available[metadata_index])) {
		return false;
	}
	++*metadata_sequence;
	return true;
}

void start_usb_if_possible(direction_t direction)
{
	uint32_t bulk_offset = usb_started & USB_BULK_BUFFER_MASK;
	uint32_t dma_completed = m0_state.m4_count;
	uint32_t bytes_available;
	usb_endpoint_t* usb_endpoint;

	if (direction == DIRECTION_RX) {
		bytes_available = dma_completed - usb_started;
		usb_endpoint = &usb_endpoint_bulk_in;
	} else {
		uint32_t space_used = usb_started - dma_completed;
		bytes_available = USB_BULK_BUFFER_SIZE - space_used;
		usb_endpoint = &usb_endpoint_bulk_out;
	}

	if (bytes_available < USB_TRANSFER_SIZE) {
		return;
	}

	usb_transfer_schedule_block(
		usb_endpoint,
		&usb_bulk_buffer[bulk_offset],
		USB_TRANSFER_SIZE,
		transceiver_bulk_transfer_complete,
		NULL);

	usb_started += USB_TRANSFER_SIZE;
}

void rx_mode(uint32_t seq)
{
	uint32_t metadata_sequence = 0;
	receiver_metadata_buffer_available[0] = true;
	receiver_metadata_buffer_available[1] = true;
	transceiver_startup(TRANSCEIVER_MODE_RX);
	retune_queue_reset();
	rx_sample_offset = 0;
	sample_counter_capture_enable();

	baseband_streaming_enable(&sgpio_config);

	while (transceiver_request.seq == seq) {
		start_dma_if_possible(DIRECTION_RX, DMA_TRANSFER_SIZE);
		if (!start_rx_usb_if_possible(seq, &metadata_sequence)) {
			break;
		}
		retune_queue_service();
		rx_radio_update();
	}

	sample_counter_capture_disable();
	transceiver_shutdown();
}

void tx_mode(uint32_t seq)
{
	transceiver_startup(TRANSCEIVER_MODE_TX);

	// First, make transfers directly into the sample buffer to fill it.
	for (int i = 0; i < (USB_SAMP_BUFFER_SIZE / USB_TRANSFER_SIZE); i++) {
		// Set up transfer.
		usb_transfer_schedule_block(
			&usb_endpoint_bulk_out,
			&usb_samp_buffer[usb_started],
			USB_TRANSFER_SIZE,
			transceiver_bulk_transfer_complete,
			NULL);
		usb_started += USB_TRANSFER_SIZE;

		// Wait for the transfer to complete.
		while (usb_completed < usb_started) {
			// Handle the host switching modes before filling the buffer.
			if (transceiver_request.seq != seq) {
				transceiver_shutdown();
				return;
			}

			radio_update(&radio);
		}
	}

	// Sample buffer is now full. Update DMA counters accordingly.
	dma_started = USB_SAMP_BUFFER_SIZE;
	m0_state.m4_count = USB_SAMP_BUFFER_SIZE;

	// Start transmitting samples.
	baseband_streaming_enable(&sgpio_config);

	// Continue feeding samples to the sample buffer.
	while (transceiver_request.seq == seq) {
		start_dma_if_possible(DIRECTION_TX, DMA_TRANSFER_SIZE);
		start_usb_if_possible(DIRECTION_TX);
		radio_update(&radio);
	}

	// Host has now requested to stop TX. If we're not auto-flushing, we
	// should now stop TX immediately.

	if (!auto_tx_flush) {
		transceiver_shutdown();
		return;
	}

	// Otherwise, we should now ensure all bytes sent by the host are
	// transmitted before we leave TX. First, we should make sure all data
	// currently in the USB bulk buffer reaches the sample buffer.

	if ((usb_started - usb_completed) > 0) {
		// We were part way through a 16KB firmware-side transfer when
		// the transceiver mode change request to stop TX was received.
		//
		// We want to include the contents of that partial transfer in
		// the data we move to the sample buffer.
		//
		// The transfer was already stopped by usb_endpoint_flush(),
		// which was called from request_transceiver_mode().
		//
		// We will not have had a callback, and the transfer descriptor
		// (dTD) will not have been updated, since the transfer did not
		// complete.
		//
		// However, as long as we haven't started a new transfer, we
		// can retrieve the partial byte count from the transfer
		// overlay in the endpoint queue head (dQH) (UM10503 25.9.1).

		usb_queue_head_t* const qh =
			usb_queue_head(usb_endpoint_bulk_out.address);
		unsigned int bytes_remaining =
			(qh->total_bytes & USB_TD_DTD_TOKEN_TOTAL_BYTES_MASK) >>
			USB_TD_DTD_TOKEN_TOTAL_BYTES_SHIFT;
		unsigned int bytes_transferred = USB_TRANSFER_SIZE - bytes_remaining;
		usb_completed += bytes_transferred;
	}

	// Feed the remaining data from the bulk buffer to the sample buffer.
	// At this point, we also need to handle the case where there is less data
	// to be transferred to the sample buffer than a full-sized DMA transfer.

	// Any remainder of less than 4 bytes will be ignored; this is the chunk
	// size of our DMA transfers.
	while ((usb_completed - m0_state.m4_count) >= 4) {
		uint32_t data_available = usb_completed - dma_started;
		if (data_available > DMA_TRANSFER_SIZE) {
			start_dma_if_possible(DIRECTION_TX, DMA_TRANSFER_SIZE);
		} else {
			start_dma_if_possible(DIRECTION_TX, data_available);
		}
		radio_update(&radio);
	}

	// Wait for the data in the sample buffer to be transmitted.

	// Any remainder of less than 32 bytes will be ignored; this is
	// the chunk size used by the M0 core to transfer samples to SGPIO.
	while ((m0_state.m4_count - m0_state.m0_count) >= 32) {
		radio_update(&radio);
	}

	// All data received from the host has now been transmitted.
	// Now we can ACK the control request that took us out of TX mode.
	usb_transfer_schedule_ack(usb_endpoint_control_in.in);

	transceiver_shutdown();
}

void off_mode(uint32_t seq)
{
	while (transceiver_request.seq == seq) {
		radio_update(&radio);
	}
}
