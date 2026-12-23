#include <errno.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <esp_sdr/esp_sdr.h>
#include <sdr_os.h>
#include "esp_system.h"
#include "esp_timer.h"

#define P(...) sdr_console_printf(__VA_ARGS__)

/* Radar Waveform & DSP Constants */
#define RADAR_N          1024U
#define RADAR_LOG2N      10U
#define RADAR_FS_HZ      40000000.0f
#define RADAR_BW_HZ      20000000.0f
#define RADAR_K_PERIODS  8U
#define RADAR_BURST_LEN  (RADAR_N * RADAR_K_PERIODS)  /* 8192 samples = 204.8 us */
#define TX_BANK_SAMPLES  (15U * RADAR_N)              /* 15360 samples = 384 us, exact 15 periods */
#define TX_AMP           380.0
#define R_PRE            16
#define R_POST           48
#define N_RBINS          (R_PRE + R_POST)             /* 64 complex range bins around tau0 */
#define PI_F             3.14159265358979323846f
#define TAU_F            6.28318530717958647692f

/* Radio & TX state */
static uint32_t g_freq_mhz = 2480;
static int g_rx_gain = 15;
static int g_rx_lpf = 0;
static int g_tx_gain = 4;

static volatile bool g_tx_active = false;
static volatile bool g_tx_stop_req = false;
static volatile bool g_tx_stopped_ack = true;
static volatile int64_t g_tx_deadline_us = 0;
static uint32_t g_tx_frames_sent = 0;
static char g_tx_mode[8] = "none";

/* Precomputed FFT tables and Matched Filter (Hamming-tapered 20 MHz LFM, DC notched) */
static float g_tw_re[RADAR_N / 2];
static float g_tw_im[RADAR_N / 2];
static uint16_t g_bitrev[RADAR_N];
static float g_mf_re[RADAR_N];
static float g_mf_im[RADAR_N];

/* Working buffers for on-board 8-period pulse compression */
static float g_fft_re[RADAR_N];
static float g_fft_im[RADAR_N];
static float g_prof_re[RADAR_K_PERIODS][RADAR_N];
static float g_prof_im[RADAR_K_PERIODS][RADAR_N];

static const char b64_tbl[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

/* In-place radix-2 Cooley-Tukey FFT (inv=false: forward, inv=true: inverse scaled by 1/N) */
static void fft1024(float *re, float *im, bool inv)
{
	for (uint32_t i = 0; i < RADAR_N; i++) {
		uint32_t j = g_bitrev[i];
		if (i < j) {
			float tr = re[i]; re[i] = re[j]; re[j] = tr;
			float ti = im[i]; im[i] = im[j]; im[j] = ti;
		}
	}
	for (uint32_t len = 2; len <= RADAR_N; len <<= 1) {
		uint32_t half = len >> 1;
		uint32_t step = RADAR_N / len;
		for (uint32_t i = 0; i < RADAR_N; i += len) {
			uint32_t tw = 0;
			for (uint32_t j = 0; j < half; j++) {
				float wr = g_tw_re[tw];
				float wi = inv ? -g_tw_im[tw] : g_tw_im[tw];
				tw += step;
				uint32_t u = i + j;
				uint32_t v = u + half;
				float vr = re[v] * wr - im[v] * wi;
				float vi = re[v] * wi + im[v] * wr;
				re[v] = re[u] - vr;
				im[v] = im[u] - vi;
				re[u] = re[u] + vr;
				im[u] = im[u] + vi;
			}
		}
	}
	if (inv) {
		const float inv_n = 1.0f / (float)RADAR_N;
		for (uint32_t i = 0; i < RADAR_N; i++) {
			re[i] *= inv_n;
			im[i] *= inv_n;
		}
	}
}

static void init_radar_dsp(void)
{
	for (uint32_t i = 0; i < RADAR_N / 2; i++) {
		double ang = -ESP_SDR_TAU * (double)i / (double)RADAR_N;
		g_tw_re[i] = (float)cos(ang);
		g_tw_im[i] = (float)sin(ang);
	}
	for (uint32_t i = 0; i < RADAR_N; i++) {
		uint32_t x = i, r = 0;
		for (uint32_t b = 0; b < RADAR_LOG2N; b++) {
			r = (r << 1) | (x & 1U);
			x >>= 1;
		}
		g_bitrev[i] = (uint16_t)r;
	}

	/* Generate unit 20 MHz periodic LFM chirp and compute Hamming-tapered MF_CONJ */
	for (uint32_t n = 0; n < RADAR_N; n++) {
		double nd = (double)n;
		double phi = (double)PI_F * ((double)RADAR_BW_HZ / (double)RADAR_FS_HZ) * ((nd * nd) / (double)RADAR_N - nd);
		g_fft_re[n] = (float)cos(phi);
		g_fft_im[n] = (float)sin(phi);
	}
	fft1024(g_fft_re, g_fft_im, false);

	const float bw_half = RADAR_BW_HZ * 0.5f;
	for (uint32_t k = 0; k < RADAR_N; k++) {
		int32_t ks = (k < RADAR_N / 2) ? (int32_t)k : ((int32_t)k - (int32_t)RADAR_N);
		float fk = (float)ks * (RADAR_FS_HZ / (float)RADAR_N);
		float w = 0.0f;
		if (k != 0U && fabsf(fk) <= bw_half) {
			w = 0.54f + 0.46f * cosf(PI_F * fk / bw_half);
		}
		/* Conjugate of TX_FFT multiplied by window, scaled by 1/N for matched filter */
		g_mf_re[k] =  g_fft_re[k] * w / (float)RADAR_N;
		g_mf_im[k] = -g_fft_im[k] * w / (float)RADAR_N;
	}
}

static void fill_lfm_banks(void)
{
	esp_sdr_tx_cpu_own();
	for (int b = 0; b < 3; b++) {
		size_t words = 0;
		uint32_t *buf = esp_sdr_tx_loop_buf(b, &words);
		if (!buf || words < TX_BANK_SAMPLES) continue;
		for (size_t n = 0; n < TX_BANK_SAMPLES; n++) {
			double nd = (double)(n % RADAR_N);
			double phi = (double)PI_F * ((double)RADAR_BW_HZ / (double)RADAR_FS_HZ) * ((nd * nd) / (double)RADAR_N - nd);
			int16_t iv = (int16_t)lrint(TX_AMP * cos(phi));
			int16_t qv = (int16_t)lrint(TX_AMP * sin(phi));
			buf[n] = esp_sdr_tx_word(iv, qv);
		}
	}
}

static void fill_cw_banks(void)
{
	esp_sdr_tx_cpu_own();
	for (int b = 0; b < 3; b++) {
		size_t words = 0;
		uint32_t *buf = esp_sdr_tx_loop_buf(b, &words);
		if (!buf || words < TX_BANK_SAMPLES) continue;
		for (size_t n = 0; n < TX_BANK_SAMPLES; n++) {
			double phi = ESP_SDR_TAU * (double)(n % 40U) / 40.0; /* +1.0 MHz IF @ 40 MS/s */
			int16_t iv = (int16_t)lrint(TX_AMP * cos(phi));
			int16_t qv = (int16_t)lrint(TX_AMP * sin(phi));
			buf[n] = esp_sdr_tx_word(iv, qv);
		}
	}
}

static void tx_worker_task(void *arg)
{
	(void)arg;
	const size_t counts[3] = {TX_BANK_SAMPLES, TX_BANK_SAMPLES, TX_BANK_SAMPLES};
	while (!g_tx_stop_req) {
		if (g_tx_deadline_us > 0 && esp_timer_get_time() >= g_tx_deadline_us) {
			break;
		}
		uint32_t target = sdr_cycles32() + sdr_us_to_cycles(50);
		int rc = esp_sdr_tx_fire_frame(counts, target);
		if (rc == 0) g_tx_frames_sent++;
		else sdr_busy_wait_us(50);
	}
	esp_sdr_tx_loop_end();
	g_tx_active = false;
	strcpy(g_tx_mode, "none");
	g_tx_stopped_ack = true;
	vTaskDelete(NULL);
}

static void cmd_tx_stop(void)
{
	if (!g_tx_active) {
		P("TX_STOPPED already_idle\n");
		return;
	}
	g_tx_stop_req = true;
	for (int i = 0; i < 200 && !g_tx_stopped_ack; i++) vTaskDelay(pdMS_TO_TICKS(10));
	P("TX_STOPPED frames=%lu\n", (unsigned long)g_tx_frames_sent);
}

static void cmd_tx_start(int gain, const char *mode, int timeout_s)
{
	if (g_tx_active) cmd_tx_stop();
	if (timeout_s <= 0) timeout_s = 120;
	if (timeout_s > 300) timeout_s = 300;
	int rc = esp_sdr_tx_set_gain(gain);
	if (rc != 0) { P("TX_ERR gain=%d rc=%d\n", gain, rc); return; }
	rc = esp_sdr_tx_loop_begin_on(ESP_SDR_RATE_40MSPS, g_freq_mhz);
	if (rc != 0 && rc != -ERANGE) { P("TX_ERR begin_on mhz=%lu rc=%d\n", (unsigned long)g_freq_mhz, rc); return; }
	if (!strcmp(mode, "lfm")) {
		fill_lfm_banks();
	} else if (!strcmp(mode, "cw")) {
		fill_cw_banks();
	} else {
		esp_sdr_tx_loop_end();
		P("TX_ERR unknown_mode=%s\n", mode);
		return;
	}
	g_tx_gain = gain;
	strncpy(g_tx_mode, mode, sizeof(g_tx_mode) - 1);
	g_tx_mode[sizeof(g_tx_mode) - 1] = '\0';
	g_tx_frames_sent = 0;
	g_tx_stop_req = false;
	g_tx_stopped_ack = false;
	g_tx_deadline_us = esp_timer_get_time() + (int64_t)timeout_s * 1000000LL;
	g_tx_active = true;
	if (xTaskCreatePinnedToCore(tx_worker_task, "radar_tx", 4096, NULL, 20, NULL, 1) != pdPASS) {
		esp_sdr_tx_loop_end();
		g_tx_active = false;
		strcpy(g_tx_mode, "none");
		g_tx_stopped_ack = true;
		P("TX_ERR task_create\n");
		return;
	}
	P("TX_STARTED mode=%s mhz=%lu gain=%d timeout_s=%d rc=%d\n",
	  mode, (unsigned long)g_freq_mhz, gain, timeout_s, rc);
}

static void b64_encode(const uint8_t *in, size_t len, char *out)
{
	size_t opos = 0;
	for (size_t p = 0; p < len; p += 3) {
		uint32_t v = ((uint32_t)in[p] << 16);
		if (p + 1 < len) v |= ((uint32_t)in[p + 1] << 8);
		if (p + 2 < len) v |= (uint32_t)in[p + 2];
		out[opos++] = b64_tbl[(v >> 18) & 63];
		out[opos++] = b64_tbl[(v >> 12) & 63];
		out[opos++] = (p + 1 < len) ? b64_tbl[(v >> 6) & 63] : '=';
		out[opos++] = (p + 2 < len) ? b64_tbl[v & 63] : '=';
	}
	out[opos] = '\0';
}

static int apply_rx_settings(void)
{
	int rc = esp_sdr_set_freq(g_freq_mhz);
	if (rc != 0 && rc != -ERANGE) return rc;
	(void)esp_sdr_rx_set_lpf(g_rx_lpf);
	rc = esp_sdr_rx_set_gain(g_rx_gain);
	if (rc != 0) return rc;
	vTaskDelay(pdMS_TO_TICKS(5));
	return 0;
}

static void cmd_rx_raw(size_t count, bool dump_iq)
{
	if (g_tx_active) { P("RX_ERR tx_active\n"); return; }
	if (count < ESP_SDR_SAMPLES_MIN) count = ESP_SDR_SAMPLES_MIN;
	if (count > ESP_SDR_SAMPLES_MAX) count = ESP_SDR_SAMPLES_MAX;

	int rc = apply_rx_settings();
	if (rc != 0) { P("RX_ERR cfg rc=%d\n", rc); return; }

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
	P("RX_STAT freq=%lu gain=%d lpf=%d count=%u i=[%d,%d] q=[%d,%d] rms=%.2f clip=%lu\n",
	  (unsigned long)g_freq_mhz, g_rx_gain, g_rx_lpf, (unsigned)burst.count,
	  imin, imax, qmin, qmax, rms, (unsigned long)clip);

	if (!dump_iq) return;

	P("IQ_BEGIN count=%u fs=40000000\n", (unsigned)burst.count);
	uint8_t raw[120];
	char line[168];
	size_t idx = 0;
	while (idx < burst.count) {
		size_t chunk = burst.count - idx;
		if (chunk > 30) chunk = 30;
		for (size_t k = 0; k < chunk; k++) {
			uint32_t w = burst.words[idx + k];
			int16_t iv = esp_sdr_rx_i(w);
			int16_t qv = esp_sdr_rx_q(w);
			raw[4 * k + 0] = (uint8_t)(iv & 0xFF);
			raw[4 * k + 1] = (uint8_t)((iv >> 8) & 0xFF);
			raw[4 * k + 2] = (uint8_t)(qv & 0xFF);
			raw[4 * k + 3] = (uint8_t)((qv >> 8) & 0xFF);
		}
		b64_encode(raw, chunk * 4, line);
		size_t slen = strlen(line);
		line[slen++] = '\n';
		sdr_console_write(line, slen);
		idx += chunk;
		if ((idx % 600) == 0) vTaskDelay(1);
	}
	P("IQ_END\n");
}

static void cmd_rx_radar(uint32_t frames, uint32_t interval_ms)
{
	if (g_tx_active) { P("RADAR_ERR tx_active\n"); return; }
	if (frames == 0) frames = 100;
	if (frames > 2000) frames = 2000;
	if (interval_ms < 10) interval_ms = 10;
	if (interval_ms > 500) interval_ms = 500;

	int rc = apply_rx_settings();
	if (rc != 0) { P("RADAR_ERR cfg rc=%d\n", rc); return; }

	P("RADAR_BEGIN frames=%lu interval_ms=%lu freq=%lu rx_gain=%d rx_lpf=%d n=%u r_pre=%d r_post=%d\n",
	  (unsigned long)frames, (unsigned long)interval_ms, (unsigned long)g_freq_mhz,
	  g_rx_gain, g_rx_lpf, (unsigned)RADAR_N, R_PRE, R_POST);

	const int64_t t_start = esp_timer_get_time();
	const int64_t period_us = (int64_t)interval_ms * 1000LL;
	uint8_t raw_bins[N_RBINS * 4];
	char b64_bins[(N_RBINS * 4 * 4) / 3 + 8];
	uint32_t ok_frames = 0;

	for (uint32_t f = 0; f < frames; f++) {
		int64_t target_us = t_start + (int64_t)f * period_us;
		int64_t now_us = esp_timer_get_time();
		if (target_us > now_us) {
			int64_t wait_us = target_us - now_us;
			if (wait_us > 1500) vTaskDelay(pdMS_TO_TICKS((uint32_t)(wait_us / 1000)));
			while (esp_timer_get_time() < target_us) { /* fine spin */ }
		}

		struct esp_sdr_rx_burst burst = {0};
		int64_t cap_us = esp_timer_get_time();
		rc = esp_sdr_rx_capture_at(ESP_SDR_RATE_40MSPS, RADAR_BURST_LEN, &burst, 0, 1000, NULL);
		if (rc != 0 || burst.count < RADAR_BURST_LEN) {
			P("RF_ERR %lu rc=%d\n", (unsigned long)f, rc);
			continue;
		}

		uint32_t clip = 0;
		uint32_t pk_idx[RADAR_K_PERIODS];
		float pk_mag[RADAR_K_PERIODS];
		uint32_t best_p = 0;
		float max_mag = 0.0f;

		/* Step 1: Matched filter all K periods */
		for (uint32_t p = 0; p < RADAR_K_PERIODS; p++) {
			const uint32_t *seg = &burst.words[p * RADAR_N];
			float sum_i = 0.0f, sum_q = 0.0f;
			for (uint32_t n = 0; n < RADAR_N; n++) {
				int16_t iv = esp_sdr_rx_i(seg[n]);
				int16_t qv = esp_sdr_rx_q(seg[n]);
				if (iv <= -510 || iv >= 510 || qv <= -510 || qv >= 510) clip++;
				sum_i += (float)iv;
				sum_q += (float)qv;
				g_fft_re[n] = (float)iv;
				g_fft_im[n] = (float)qv;
			}
			float mi = sum_i / (float)RADAR_N;
			float mq = sum_q / (float)RADAR_N;
			for (uint32_t n = 0; n < RADAR_N; n++) {
				g_fft_re[n] -= mi;
				g_fft_im[n] -= mq;
			}
			fft1024(g_fft_re, g_fft_im, false);
			for (uint32_t k = 0; k < RADAR_N; k++) {
				float xr = g_fft_re[k], xi = g_fft_im[k];
				float hr = g_mf_re[k], hi = g_mf_im[k];
				g_fft_re[k] = xr * hr - xi * hi;
				g_fft_im[k] = xr * hi + xi * hr;
			}
			fft1024(g_fft_re, g_fft_im, true);

			uint32_t b_idx = 0;
			float b_mag2 = -1.0f;
			for (uint32_t n = 0; n < RADAR_N; n++) {
				float re = g_fft_re[n], im = g_fft_im[n];
				g_prof_re[p][n] = re;
				g_prof_im[p][n] = im;
				float m2 = re * re + im * im;
				if (m2 > b_mag2) { b_mag2 = m2; b_idx = n; }
			}
			pk_idx[p] = b_idx;
			pk_mag[p] = sqrtf(b_mag2);
			if (pk_mag[p] > max_mag) { max_mag = pk_mag[p]; best_p = p; }
		}

		uint32_t tau0 = pk_idx[best_p];
		bool is_clean[RADAR_K_PERIODS];
		uint32_t n_clean = 0;
		uint32_t first_clean = best_p;
		bool found_first = false;
		float mag_sum = 0.0f;

		for (uint32_t p = 0; p < RADAR_K_PERIODS; p++) {
			uint32_t d1 = (pk_idx[p] - tau0) & (RADAR_N - 1U);
			uint32_t d2 = (tau0 - pk_idx[p]) & (RADAR_N - 1U);
			uint32_t dist = d1 < d2 ? d1 : d2;
			if (pk_mag[p] >= 0.80f * max_mag && dist <= 1U) {
				is_clean[p] = true;
				n_clean++;
				mag_sum += pk_mag[p];
				if (!found_first) { first_clean = p; found_first = true; }
			} else {
				is_clean[p] = false;
			}
		}
		if (n_clean == 0) { is_clean[best_p] = true; n_clean = 1; mag_sum = max_mag; first_clean = best_p; }

		/* Step 2: Estimate CFO from consecutive clean periods at tau0 */
		float dphi_sum = 0.0f;
		uint32_t dphi_cnt = 0;
		for (uint32_t p = 0; p + 1 < RADAR_K_PERIODS; p++) {
			if (is_clean[p] && is_clean[p + 1]) {
				float r0 = g_prof_re[p][tau0], i0 = g_prof_im[p][tau0];
				float r1 = g_prof_re[p + 1][tau0], i1 = g_prof_im[p + 1][tau0];
				float cr = r1 * r0 + i1 * i0;
				float ci = i1 * r0 - r1 * i0;
				dphi_sum += atan2f(ci, cr);
				dphi_cnt++;
			}
		}
		float cfo_hz = (dphi_cnt > 0) ? ((dphi_sum / (float)dphi_cnt) / (TAU_F * ((float)RADAR_N / RADAR_FS_HZ))) : 0.0f;
		float raw_ph = atan2f(g_prof_im[first_clean][tau0], g_prof_re[first_clean][tau0]);

		/* Step 3: Coherently combine 64 bins around tau0 with direct-path complex normalization */
		float out_re[N_RBINS];
		float out_im[N_RBINS];
		memset(out_re, 0, sizeof(out_re));
		memset(out_im, 0, sizeof(out_im));

		for (uint32_t p = 0; p < RADAR_K_PERIODS; p++) {
			if (!is_clean[p]) continue;
			float pr = g_prof_re[p][tau0];
			float pi = g_prof_im[p][tau0];
			float denom = pr * pr + pi * pi;
			if (denom < 1e-12f) continue;
			float inv_d = 1.0f / denom;
			for (int b = 0; b < N_RBINS; b++) {
				uint32_t idx = (uint32_t)((int32_t)tau0 + (b - R_PRE)) & (RADAR_N - 1U);
				float xr = g_prof_re[p][idx];
				float xi = g_prof_im[p][idx];
				out_re[b] += (xr * pr + xi * pi) * inv_d;
				out_im[b] += (xi * pr - xr * pi) * inv_d;
			}
		}
		float inv_k = 1.0f / (float)n_clean;
		for (int b = 0; b < N_RBINS; b++) {
			out_re[b] *= inv_k;
			out_im[b] *= inv_k;
		}

		/* Sub-sample fractional peak offset (3-point log-parabolic around bin R_PRE) */
		float lm = logf(hypotf(out_re[R_PRE - 1], out_im[R_PRE - 1]) + 1e-9f);
		float l0 = logf(hypotf(out_re[R_PRE],     out_im[R_PRE])     + 1e-9f);
		float lp = logf(hypotf(out_re[R_PRE + 1], out_im[R_PRE + 1]) + 1e-9f);
		float lden = lm - 2.0f * l0 + lp;
		float delta = (fabsf(lden) > 1e-6f) ? (0.5f * (lm - lp) / lden) : 0.0f;
		if (delta < -0.5f) delta = -0.5f;
		if (delta >  0.5f) delta =  0.5f;

		/* Pack 64 complex int16 (scale 16384 = direct path) */
		for (int b = 0; b < N_RBINS; b++) {
			int32_t ir = (int32_t)lrintf(out_re[b] * 16384.0f);
			int32_t ii = (int32_t)lrintf(out_im[b] * 16384.0f);
			if (ir > 32767) ir = 32767; else if (ir < -32767) ir = -32767;
			if (ii > 32767) ii = 32767; else if (ii < -32767) ii = -32767;
			raw_bins[4 * b + 0] = (uint8_t)(ir & 0xFF);
			raw_bins[4 * b + 1] = (uint8_t)((ir >> 8) & 0xFF);
			raw_bins[4 * b + 2] = (uint8_t)(ii & 0xFF);
			raw_bins[4 * b + 3] = (uint8_t)((ii >> 8) & 0xFF);
		}
		b64_encode(raw_bins, sizeof(raw_bins), b64_bins);

		P("RF %lu %lld %lu %ld %lu %.2f %ld %.1f %lu %s\n",
		  (unsigned long)f,
		  (long long)(cap_us - t_start),
		  (unsigned long)tau0,
		  (long)lrintf(delta * 1000.0f),
		  (unsigned long)n_clean,
		  (double)(mag_sum / (float)n_clean),
		  (long)lrintf(raw_ph * 1000.0f),
		  (double)cfo_hz,
		  (unsigned long)clip,
		  b64_bins);
		ok_frames++;
	}

	double elapsed_s = (double)(esp_timer_get_time() - t_start) / 1e6;
	double actual_hz = (elapsed_s > 0.0) ? ((double)ok_frames / elapsed_s) : 0.0;
	P("RADAR_END ok=%lu elapsed_s=%.3f actual_hz=%.2f\n",
	  (unsigned long)ok_frames, elapsed_s, actual_hz);
}

static void print_status(const char *tag)
{
	P("%s tx=%d mode=%s freq=%lu rx_gain=%d rx_lpf=%d tx_gain=%d frames=%lu\n",
	  tag, g_tx_active ? 1 : 0, g_tx_mode, (unsigned long)g_freq_mhz,
	  g_rx_gain, g_rx_lpf, g_tx_gain, (unsigned long)g_tx_frames_sent);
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
		print_status("PONG");
	} else if (!strcmp(argv[0], "status")) {
		print_status("STATUS");
	} else if (!strcmp(argv[0], "set_freq") && argc >= 2) {
		uint32_t mhz = (uint32_t)strtoul(argv[1], NULL, 10);
		if (g_tx_active) { P("ERR stop_tx_first\n"); return; }
		int rc = esp_sdr_set_freq(mhz);
		if (rc == 0 || rc == -ERANGE) {
			g_freq_mhz = mhz;
			P("OK freq=%lu rc=%d\n", (unsigned long)g_freq_mhz, rc);
		} else {
			P("ERR freq=%lu rc=%d\n", (unsigned long)mhz, rc);
		}
	} else if (!strcmp(argv[0], "set_rx_gain") && argc >= 2) {
		int g = atoi(argv[1]);
		int rc = esp_sdr_rx_set_gain(g);
		if (rc == 0) { g_rx_gain = g; P("OK rx_gain=%d\n", g_rx_gain); }
		else P("ERR rx_gain=%d rc=%d\n", g, rc);
	} else if (!strcmp(argv[0], "set_rx_lpf") && argc >= 2) {
		int l = atoi(argv[1]);
		int rc = esp_sdr_rx_set_lpf(l);
		if (rc == 0) { g_rx_lpf = l; P("OK rx_lpf=%d\n", g_rx_lpf); }
		else P("ERR rx_lpf=%d rc=%d\n", l, rc);
	} else if (!strcmp(argv[0], "tx_start") && argc >= 2) {
		int gain = atoi(argv[1]);
		const char *mode = (argc >= 3) ? argv[2] : "lfm";
		int timeout_s = (argc >= 4) ? atoi(argv[3]) : 120;
		cmd_tx_start(gain, mode, timeout_s);
	} else if (!strcmp(argv[0], "tx_stop") || !strcmp(argv[0], "stop")) {
		cmd_tx_stop();
	} else if (!strcmp(argv[0], "rx_stat")) {
		size_t cnt = (argc >= 2) ? (size_t)strtoul(argv[1], NULL, 10) : ESP_SDR_SAMPLES_MAX;
		cmd_rx_raw(cnt, false);
	} else if (!strcmp(argv[0], "rx_raw")) {
		size_t cnt = (argc >= 2) ? (size_t)strtoul(argv[1], NULL, 10) : ESP_SDR_SAMPLES_MAX;
		cmd_rx_raw(cnt, true);
	} else if (!strcmp(argv[0], "rx_radar") && argc >= 3) {
		uint32_t frames = (uint32_t)strtoul(argv[1], NULL, 10);
		uint32_t interval_ms = (uint32_t)strtoul(argv[2], NULL, 10);
		cmd_rx_radar(frames, interval_ms);
	} else {
		P("ERR cmds: ping | status | set_freq <mhz> | set_rx_gain <g> | set_rx_lpf <l> | tx_start <gain> [lfm|cw] [timeout_s] | tx_stop | rx_stat [n] | rx_raw [n] | rx_radar <frames> <interval_ms>\n");
	}
}

static void console_task(void *arg)
{
	(void)arg;
	init_radar_dsp();
	int rc = esp_sdr_init();
	(void)esp_sdr_set_freq(g_freq_mhz);
	(void)esp_sdr_rx_set_lpf(g_rx_lpf);
	(void)esp_sdr_rx_set_gain(g_rx_gain);
	P("bistatic_radar ready rc=%d freq=%lu\n", rc, (unsigned long)g_freq_mhz);
	P("radar> ");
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
			P("radar> ");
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
	xTaskCreatePinnedToCore(console_task, "radar_cli", 16384, NULL, 5, NULL, 0);
}
