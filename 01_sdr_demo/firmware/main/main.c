#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <esp_sdr/esp_sdr.h>
#include <sdr_os.h>
#include "esp_system.h"

#define P(...) sdr_console_printf(__VA_ARGS__)
#define TX_BANK_SAMPLES 16000U
#define TX_AMP 380.0

static volatile bool g_tx_active = false;
static volatile bool g_tx_stop_req = false;
static volatile bool g_tx_stopped_ack = true;
static uint32_t g_tx_frames_sent = 0;

static uint32_t g_last_rx_count = 0;
static bool g_has_rx = false;

static uint8_t crc8_ccitt(const uint8_t *data, size_t len)
{
	uint8_t crc = 0x00;
	for (size_t i = 0; i < len; i++) {
		crc ^= data[i];
		for (int b = 0; b < 8; b++) {
			crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
		}
	}
	return crc;
}

static void fill_tone_banks(void)
{
	esp_sdr_tx_cpu_own();
	for (int b = 0; b < 3; b++) {
		size_t words = 0;
		uint32_t *buf = esp_sdr_tx_loop_buf(b, &words);
		if (!buf || words < TX_BANK_SAMPLES) continue;
		for (size_t n = 0; n < TX_BANK_SAMPLES; n++) {
			double ph = ESP_SDR_TAU * (double)(n % 40U) / 40.0; /* +1.0 MHz @ 40 MS/s */
			int16_t i = (int16_t)lrint(TX_AMP * cos(ph));
			int16_t q = (int16_t)lrint(TX_AMP * sin(ph));
			buf[n] = esp_sdr_tx_word(i, q);
		}
	}
}

static void fill_bpsk_banks(const char *msg)
{
	uint8_t bits[256];
	size_t nbits = 0;

	/* 8-bit lead-in */
	for (int k = 0; k < 8; k++) bits[nbits++] = (uint8_t)((k & 1) ? 0 : 1);

	/* 31-bit m-sequence (x^5 + x^2 + 1, init 0x1F) */
	uint8_t st = 0x1F;
	for (int k = 0; k < 31; k++) {
		bits[nbits++] = st & 1U;
		uint8_t fb = ((st >> 0) ^ (st >> 2)) & 1U;
		st = (uint8_t)((st >> 1) | (fb << 4));
	}

	/* Payload bytes (MSB first) + CRC-8 */
	size_t mlen = strlen(msg);
	if (mlen > 20) mlen = 20;
	for (size_t i = 0; i < mlen; i++) {
		uint8_t c = (uint8_t)msg[i];
		for (int bit = 7; bit >= 0; bit--) bits[nbits++] = (c >> bit) & 1U;
	}
	uint8_t crc = crc8_ccitt((const uint8_t *)msg, mlen);
	for (int bit = 7; bit >= 0; bit--) bits[nbits++] = (crc >> bit) & 1U;

	/* Build one 8000-sample frame (40 samples/symbol = 1 Msps, +1.0 MHz IF) */
	const size_t sps = 40U;
	const size_t frame_len = 8000U;
	esp_sdr_tx_cpu_own();
	for (int b = 0; b < 3; b++) {
		size_t words = 0;
		uint32_t *buf = esp_sdr_tx_loop_buf(b, &words);
		if (!buf || words < TX_BANK_SAMPLES) continue;
		for (size_t n = 0; n < TX_BANK_SAMPLES; n++) {
			size_t fn = n % frame_len;
			size_t sym = fn / sps;
			double amp = 0.0;
			if (sym < nbits) {
				amp = bits[sym] ? TX_AMP : -TX_AMP;
			}
			double ph = ESP_SDR_TAU * (double)(n % 40U) / 40.0; /* +1.0 MHz IF */
			int16_t i = (int16_t)lrint(amp * cos(ph));
			int16_t q = (int16_t)lrint(amp * sin(ph));
			buf[n] = esp_sdr_tx_word(i, q);
		}
	}
}

static void tx_worker_task(void *arg)
{
	(void)arg;
	const size_t counts[3] = {TX_BANK_SAMPLES, TX_BANK_SAMPLES, TX_BANK_SAMPLES};
	while (!g_tx_stop_req) {
		uint32_t target = sdr_cycles32() + sdr_us_to_cycles(80);
		int rc = esp_sdr_tx_fire_frame(counts, target);
		if (rc == 0) g_tx_frames_sent++;
		else sdr_busy_wait_us(50);
	}
	esp_sdr_tx_loop_end();
	g_tx_active = false;
	g_tx_stopped_ack = true;
	vTaskDelete(NULL);
}

static void cmd_stop(void)
{
	if (!g_tx_active) {
		P("TX_STOPPED already_idle\n");
		return;
	}
	g_tx_stop_req = true;
	for (int i = 0; i < 200 && !g_tx_stopped_ack; i++) vTaskDelay(pdMS_TO_TICKS(10));
	P("TX_STOPPED frames=%lu\n", (unsigned long)g_tx_frames_sent);
}

static void cmd_tx(const char *mode, uint32_t mhz, int gain)
{
	if (g_tx_active) cmd_stop();
	int rc = esp_sdr_tx_set_gain(gain);
	if (rc != 0) { P("TX_ERR gain=%d rc=%d\n", gain, rc); return; }
	rc = esp_sdr_tx_loop_begin_on(ESP_SDR_RATE_40MSPS, mhz);
	if (rc != 0 && rc != -ERANGE) { P("TX_ERR begin_on mhz=%lu rc=%d\n", (unsigned long)mhz, rc); return; }
	if (!strcmp(mode, "tone")) {
		fill_tone_banks();
	} else if (!strcmp(mode, "bpsk")) {
		fill_bpsk_banks("NO-MODEM-S3-OK!");
	} else {
		esp_sdr_tx_loop_end();
		P("TX_ERR unknown_mode=%s\n", mode);
		return;
	}
	g_tx_frames_sent = 0;
	g_tx_stop_req = false;
	g_tx_stopped_ack = false;
	g_tx_active = true;
	if (xTaskCreatePinnedToCore(tx_worker_task, "sdr_tx", 4096, NULL, 20, NULL, 1) != pdPASS) {
		esp_sdr_tx_loop_end();
		g_tx_active = false;
		g_tx_stopped_ack = true;
		P("TX_ERR task_create\n");
		return;
	}
	P("TX_STARTED mode=%s mhz=%lu gain=%d rc=%d\n", mode, (unsigned long)mhz, gain, rc);
}

static void cmd_rx(uint32_t mhz, int gain, size_t count)
{
	if (g_tx_active) { P("RX_ERR tx_active\n"); return; }
	if (count < ESP_SDR_SAMPLES_MIN) count = ESP_SDR_SAMPLES_MIN;
	if (count > ESP_SDR_SAMPLES_MAX) count = ESP_SDR_SAMPLES_MAX;

	int rc = esp_sdr_set_freq(mhz);
	if (rc != 0 && rc != -ERANGE) { P("RX_ERR freq=%lu rc=%d\n", (unsigned long)mhz, rc); return; }
	rc = esp_sdr_rx_set_lpf(0);
	rc = esp_sdr_rx_set_gain(gain);
	if (rc != 0) { P("RX_ERR gain=%d rc=%d\n", gain, rc); return; }
	vTaskDelay(pdMS_TO_TICKS(5));

	struct esp_sdr_rx_burst burst = {0};
	rc = esp_sdr_rx_capture_at(ESP_SDR_RATE_40MSPS, count, &burst, 0, 1000, NULL);
	if (rc != 0) { P("RX_ERR capture rc=%d\n", rc); return; }

	int16_t imin = 512, imax = -512, qmin = 512, qmax = -512;
	double sum2 = 0.0;
	uint32_t clip = 0;
	for (size_t n = 0; n < burst.count; n++) {
		int16_t iv = esp_sdr_rx_i(burst.words[n]);
		int16_t qv = esp_sdr_rx_q(burst.words[n]);
		if (iv < imin) imin = iv;
		if (iv > imax) imax = iv;
		if (qv < qmin) qmin = qv;
		if (qv > qmax) qmax = qv;
		if (iv <= -510 || iv >= 510 || qv <= -510 || qv >= 510) clip++;
		sum2 += (double)iv * (double)iv + (double)qv * (double)qv;
	}
	double rms = sqrt(sum2 / (double)burst.count);
	g_last_rx_count = (uint32_t)burst.count;
	g_has_rx = true;
	P("RX_STAT freq=%lu gain=%d count=%u i=[%d,%d] q=[%d,%d] rms=%.2f clip=%lu\n",
	  (unsigned long)mhz, gain, (unsigned)burst.count, imin, imax, qmin, qmax, rms, (unsigned long)clip);
}

static const char b64_tbl[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

static void cmd_dump(size_t start, size_t count)
{
	if (!g_has_rx) { P("DUMP_ERR no_rx\n"); return; }
	if (start >= g_last_rx_count) { P("DUMP_ERR bad_start\n"); return; }
	if (count == 0 || start + count > g_last_rx_count) count = g_last_rx_count - start;

	const uint32_t *words = esp_sdr_rx_burst_words();
	P("IQ_BEGIN count=%u fs=40000000\n", (unsigned)count);

	/* 30 samples = 120 raw bytes = 160 base64 chars per line */
	uint8_t raw[120];
	char line[164];
	size_t idx = 0;
	while (idx < count) {
		size_t chunk = count - idx;
		if (chunk > 30) chunk = 30;
		for (size_t k = 0; k < chunk; k++) {
			uint32_t w = words[start + idx + k];
			int16_t iv = esp_sdr_rx_i(w);
			int16_t qv = esp_sdr_rx_q(w);
			raw[4 * k + 0] = (uint8_t)(iv & 0xFF);
			raw[4 * k + 1] = (uint8_t)((iv >> 8) & 0xFF);
			raw[4 * k + 2] = (uint8_t)(qv & 0xFF);
			raw[4 * k + 3] = (uint8_t)((qv >> 8) & 0xFF);
		}
		size_t rlen = chunk * 4;
		size_t opos = 0;
		for (size_t p = 0; p < rlen; p += 3) {
			uint32_t v = ((uint32_t)raw[p] << 16);
			if (p + 1 < rlen) v |= ((uint32_t)raw[p + 1] << 8);
			if (p + 2 < rlen) v |= (uint32_t)raw[p + 2];
			line[opos++] = b64_tbl[(v >> 18) & 63];
			line[opos++] = b64_tbl[(v >> 12) & 63];
			line[opos++] = (p + 1 < rlen) ? b64_tbl[(v >> 6) & 63] : '=';
			line[opos++] = (p + 2 < rlen) ? b64_tbl[v & 63] : '=';
		}
		line[opos++] = '\n';
		sdr_console_write(line, opos);
		idx += chunk;
		if ((idx % 600) == 0) vTaskDelay(1);
	}
	P("IQ_END\n");
}

static void handle_line(char *line)
{
	char *argv[8];
	int argc = 0;
	char *tok = strtok(line, " \t\r\n");
	while (tok && argc < 8) {
		argv[argc++] = tok;
		tok = strtok(NULL, " \t\r\n");
	}
	if (argc == 0) return;

	if (!strcmp(argv[0], "ping")) {
		P("PONG tx=%d frames=%lu\n", g_tx_active ? 1 : 0, (unsigned long)g_tx_frames_sent);
	} else if (!strcmp(argv[0], "tx") && argc >= 4) {
		cmd_tx(argv[1], (uint32_t)strtoul(argv[2], NULL, 10), atoi(argv[3]));
	} else if (!strcmp(argv[0], "stop")) {
		cmd_stop();
	} else if (!strcmp(argv[0], "rx") && argc >= 3) {
		size_t cnt = (argc >= 4) ? (size_t)strtoul(argv[3], NULL, 10) : ESP_SDR_SAMPLES_MAX;
		cmd_rx((uint32_t)strtoul(argv[1], NULL, 10), atoi(argv[2]), cnt);
	} else if (!strcmp(argv[0], "dump")) {
		size_t st = (argc >= 2) ? (size_t)strtoul(argv[1], NULL, 10) : 0;
		size_t cnt = (argc >= 3) ? (size_t)strtoul(argv[2], NULL, 10) : 0;
		cmd_dump(st, cnt);
	} else {
		P("ERR cmds: ping | tx <tone|bpsk> <mhz> <gain 0..17> | stop | rx <mhz> <gain|-1> [count] | dump [start] [count]\n");
	}
}

static void console_task(void *arg)
{
	(void)arg;
	int rc = esp_sdr_init();
	P("sdr_demo ready rc=%d\n", rc);
	P("sdr> ");
	sdr_console_sync();

	char buf[128];
	size_t len = 0;
	for (;;) {
		int c = sdr_console_getc();
		if (c < 0) {
			vTaskDelay(pdMS_TO_TICKS(5));
			continue;
		}
		if (c == '\r' || c == '\n') {
			buf[len] = '\0';
			P("\n");
			if (len > 0) handle_line(buf);
			len = 0;
			P("sdr> ");
			sdr_console_sync();
		} else if (len + 1 < sizeof(buf)) {
			buf[len++] = (char)c;
		}
	}
}

void app_main(void)
{
	sdr_os_init();
	esp_log_set_vprintf(sdr_console_vprintf);
	xTaskCreatePinnedToCore(console_task, "sdr_cli", 16384, NULL, 5, NULL, 0);
}
