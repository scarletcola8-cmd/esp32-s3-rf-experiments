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

/* Non-static internal symbols from esp_sdr (no modification to nomodem/repo needed) */
extern bool esp_sdr_turn_retune;
extern uint32_t esp_sdr_turn_settle_us;
extern int esp_sdr_dac_begin(enum esp_sdr_rate rate);
extern void esp_sdr_dac_end(void);

/* Waveform & DSP Constants */
#define LFM_N            1024U
#define LFM_LOG2N        10U
#define FS_HZ            40000000.0f
#define BW_HZ            20000000.0f
#define TX_PERIODS       5U
#define TX_LFM_SAMPLES   (TX_PERIODS * LFM_N)     /* 5120 samples = 128.0 us */
#define TX_SIL_SAMPLES   256U                     /* 6.4 us trailing silence in Bank 1 & 2 */
#define RX_CAP_SAMPLES   15360U                   /* 384.0 us RX capture window */
#define RX_SLICE_LEN     (TX_LFM_SAMPLES + 1024U) /* 6144 samples saved before TX overwrites Bank 0 */
#define TX_AMP           380.0
#define PI_F             3.14159265358979323846f
#define TAU_F            6.28318530717958647692f

/* Radio & T/R State */
static uint32_t g_freq_mhz = 2480;
static int g_rx_gain = 25;
static int g_rx_lpf = 0;
static int g_tx_gain = 6;
static int g_tr_retune = 0;
static uint32_t g_tr_settle_us = 120;

/* Precomputed FFT tables, Matched Filter, TX LFM template, and saved RX slice */
static float g_tw_re[LFM_N / 2];
static float g_tw_im[LFM_N / 2];
static uint16_t g_bitrev[LFM_N];
static float g_mf_re[LFM_N];
static float g_mf_im[LFM_N];
static uint32_t g_lfm_period[LFM_N];
static uint32_t g_rx_slice[RX_SLICE_LEN];

/* Working FFT buffers */
static float g_fft_re[LFM_N];
static float g_fft_im[LFM_N];

static void fft1024(float *re, float *im, bool inv)
{
	for (uint32_t i = 0; i < LFM_N; i++) {
		uint32_t j = g_bitrev[i];
		if (i < j) {
			float tr = re[i]; re[i] = re[j]; re[j] = tr;
			float ti = im[i]; im[i] = im[j]; im[j] = ti;
		}
	}
	for (uint32_t len = 2; len <= LFM_N; len <<= 1) {
		uint32_t half = len >> 1;
		uint32_t step = LFM_N / len;
		for (uint32_t i = 0; i < LFM_N; i += len) {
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
		const float inv_n = 1.0f / (float)LFM_N;
		for (uint32_t i = 0; i < LFM_N; i++) {
			re[i] *= inv_n;
			im[i] *= inv_n;
		}
	}
}

static void init_dsp(void)
{
	for (uint32_t i = 0; i < LFM_N / 2; i++) {
		double ang = -ESP_SDR_TAU * (double)i / (double)LFM_N;
		g_tw_re[i] = (float)cos(ang);
		g_tw_im[i] = (float)sin(ang);
	}
	for (uint32_t i = 0; i < LFM_N; i++) {
		uint32_t x = i, r = 0;
		for (uint32_t b = 0; b < LFM_LOG2N; b++) {
			r = (r << 1) | (x & 1U);
			x >>= 1;
		}
		g_bitrev[i] = (uint16_t)r;
	}

	for (uint32_t n = 0; n < LFM_N; n++) {
		double nd = (double)n;
		double phi = (double)PI_F * ((double)BW_HZ / (double)FS_HZ) * ((nd * nd) / (double)LFM_N - nd);
		double c = cos(phi), s = sin(phi);
		g_fft_re[n] = (float)c;
		g_fft_im[n] = (float)s;
		g_lfm_period[n] = esp_sdr_tx_word((int16_t)lrint(TX_AMP * c), (int16_t)lrint(TX_AMP * s));
	}
	fft1024(g_fft_re, g_fft_im, false);

	const float bw_half = BW_HZ * 0.5f;
	for (uint32_t k = 0; k < LFM_N; k++) {
		int32_t ks = (k < LFM_N / 2) ? (int32_t)k : ((int32_t)k - (int32_t)LFM_N);
		float fk = (float)ks * (FS_HZ / (float)LFM_N);
		float w = 0.0f;
		if (k != 0U && fabsf(fk) <= bw_half) {
			w = 0.54f + 0.46f * cosf(PI_F * fk / bw_half);
		}
		g_mf_re[k] =  g_fft_re[k] * w / (float)LFM_N;
		g_mf_im[k] = -g_fft_im[k] * w / (float)LFM_N;
	}
}

static void apply_tr_mode(void)
{
	esp_sdr_turn_retune = (g_tr_retune != 0);
	esp_sdr_turn_settle_us = g_tr_settle_us;
}

static void fill_ping_banks(bool silent)
{
	esp_sdr_tx_cpu_own();
	size_t words = 0;
	uint32_t *b0 = esp_sdr_tx_loop_buf(0, &words);
	uint32_t *b1 = esp_sdr_tx_loop_buf(1, &words);
	uint32_t *b2 = esp_sdr_tx_loop_buf(2, &words);
	uint32_t zero_w = esp_sdr_tx_word(0, 0);
	if (b0) {
		if (silent) {
			for (size_t i = 0; i < TX_LFM_SAMPLES; i++) b0[i] = zero_w;
		} else {
			for (size_t p = 0; p < TX_PERIODS; p++) {
				memcpy(&b0[p * LFM_N], g_lfm_period, LFM_N * sizeof(uint32_t));
			}
		}
	}
	if (b1) for (size_t i = 0; i < TX_SIL_SAMPLES; i++) b1[i] = zero_w;
	if (b2) for (size_t i = 0; i < TX_SIL_SAMPLES; i++) b2[i] = zero_w;
}

static void sleep_until_near(uint64_t target_cyc64, uint32_t margin_us)
{
	uint64_t margin_cyc = (uint64_t)margin_us * 240ULL;
	for (;;) {
		uint64_t now = sdr_cycles64();
		if (now + margin_cyc >= target_cyc64) break;
		uint64_t rem_us = (target_cyc64 - margin_cyc - now) / 240ULL;
		if (rem_us > 15000ULL) {
			vTaskDelay(pdMS_TO_TICKS(10));
		} else if (rem_us > 2000ULL) {
			vTaskDelay(pdMS_TO_TICKS(1));
		} else {
			esp_rom_delay_us(50);
		}
	}
}

/* Fast coarse rising-edge detector (~30 us). Returns n_edge (>= 64) if full 5-period burst is inside capture, else -1. */
static int detect_burst_edge(const uint32_t *words, size_t n_cap)
{
	const int blk = 64;
	const int n_blk = (int)(n_cap / blk);
	static float blk_pwr[256];
	float p_max = 0.0f;
	float p_min = 1e30f;

	for (int b = 0; b < n_blk; b++) {
		float s = 0.0f;
		const uint32_t *w = &words[b * blk];
		for (int k = 0; k < blk; k += 4) {
			float iv = (float)esp_sdr_rx_i(w[k]);
			float qv = (float)esp_sdr_rx_q(w[k]);
			s += iv * iv + qv * qv;
		}
		s /= 16.0f;
		blk_pwr[b] = s;
		if (s > p_max) p_max = s;
		if (s < p_min) p_min = s;
	}
	float p_noise = 0.0f;
	int n_noise = 0;
	for (int b = 0; b < n_blk; b++) {
		if (blk_pwr[b] < 0.15f * p_max) {
			p_noise += blk_pwr[b];
			n_noise++;
		}
	}
	if (n_noise > 0) p_noise /= (float)n_noise;
	else p_noise = p_min;

	if (p_max < 6.0f * (p_noise + 1.0f) || p_max < 150.0f) return -1;

	float thresh = p_noise + 0.25f * (p_max - p_noise);
	int edge_blk = -1;
	for (int b = 1; b < n_blk - 1; b++) {
		if (blk_pwr[b] > thresh && blk_pwr[b + 1] > thresh) {
			edge_blk = b;
			break;
		}
	}
	if (edge_blk < 0) return -1;

	int scan_start = (edge_blk > 0) ? (edge_blk - 1) * blk : 0;
	int scan_end = (edge_blk + 1) * blk;
	int n_edge = edge_blk * blk;
	for (int idx = scan_start; idx < scan_end; idx += 8) {
		float s = 0.0f;
		for (int j = 0; j < 8; j++) {
			float iv = (float)esp_sdr_rx_i(words[idx + j]);
			float qv = (float)esp_sdr_rx_q(words[idx + j]);
			s += iv * iv + qv * qv;
		}
		if (s / 8.0f > thresh) {
			n_edge = idx;
			break;
		}
	}
	if (n_edge < 64 || n_edge + (int)TX_LFM_SAMPLES > (int)n_cap - 64) return -1;
	return n_edge;
}

struct burst_meas {
	bool ok;
	int n_edge;
	double n_true;
	float phi0;
	float cfo_hz;
	float snr_db;
	uint32_t clip;
};

/* Run 3-period FFT matched filter on a slice whose start index in the original RX capture is slice_off. */
static void demod_slice(const uint32_t *slice, int slice_off, int n_edge, struct burst_meas *out)
{
	memset(out, 0, sizeof(*out));
	int n_win_abs = n_edge + 512;
	int n_win_rel = n_win_abs - slice_off;
	if (n_win_rel < 0 || n_win_rel + 3 * (int)LFM_N > (int)RX_SLICE_LEN) return;

	const int n_per = 3;
	float z_re[3], z_im[3];
	double taus[3];
	float snr_sum = 0.0f;
	uint32_t clip = 0;

	for (int p = 0; p < n_per; p++) {
		const uint32_t *seg = &slice[n_win_rel + p * (int)LFM_N];
		float si = 0.0f, sq = 0.0f;
		for (uint32_t n = 0; n < LFM_N; n++) {
			int16_t iv = esp_sdr_rx_i(seg[n]);
			int16_t qv = esp_sdr_rx_q(seg[n]);
			if (iv <= -510 || iv >= 510 || qv <= -510 || qv >= 510) clip++;
			si += (float)iv;
			sq += (float)qv;
			g_fft_re[n] = (float)iv;
			g_fft_im[n] = (float)qv;
		}
		float mi = si / (float)LFM_N;
		float mq = sq / (float)LFM_N;
		for (uint32_t n = 0; n < LFM_N; n++) {
			g_fft_re[n] -= mi;
			g_fft_im[n] -= mq;
		}
		fft1024(g_fft_re, g_fft_im, false);
		for (uint32_t k = 0; k < LFM_N; k++) {
			float xr = g_fft_re[k], xi = g_fft_im[k];
			float hr = g_mf_re[k], hi = g_mf_im[k];
			g_fft_re[k] = xr * hr - xi * hi;
			g_fft_im[k] = xr * hi + xi * hr;
		}
		fft1024(g_fft_re, g_fft_im, true);

		uint32_t pk = 0;
		float pk_m2 = -1.0f;
		float tot_m2 = 0.0f;
		for (uint32_t n = 0; n < LFM_N; n++) {
			float m2 = g_fft_re[n] * g_fft_re[n] + g_fft_im[n] * g_fft_im[n];
			tot_m2 += m2;
			if (m2 > pk_m2) { pk_m2 = m2; pk = n; }
		}
		float exc_m2 = 0.0f;
		for (int d = -16; d <= 16; d++) {
			uint32_t idx = (uint32_t)((int32_t)pk + d) & (LFM_N - 1U);
			exc_m2 += g_fft_re[idx] * g_fft_re[idx] + g_fft_im[idx] * g_fft_im[idx];
		}
		float nf_m2 = (tot_m2 - exc_m2) / (float)(LFM_N - 33U);
		if (nf_m2 < 1e-12f) nf_m2 = 1e-12f;
		snr_sum += 10.0f * log10f(pk_m2 / nf_m2);

		uint32_t pm = (pk - 1U) & (LFM_N - 1U);
		uint32_t pp = (pk + 1U) & (LFM_N - 1U);
		float lm = logf(hypotf(g_fft_re[pm], g_fft_im[pm]) + 1e-9f);
		float l0 = logf(sqrtf(pk_m2) + 1e-9f);
		float lp = logf(hypotf(g_fft_re[pp], g_fft_im[pp]) + 1e-9f);
		float lden = lm - 2.0f * l0 + lp;
		float delta = (fabsf(lden) > 1e-6f) ? (0.5f * (lm - lp) / lden) : 0.0f;
		if (delta < -0.5f) delta = -0.5f;
		if (delta >  0.5f) delta =  0.5f;

		double t_p = (double)pk + (double)delta;
		if (t_p < 0.0) t_p += (double)LFM_N;
		if (t_p >= (double)LFM_N) t_p -= (double)LFM_N;
		taus[p] = t_p;
		z_re[p] = g_fft_re[pk];
		z_im[p] = g_fft_im[pk];
	}

	float snr_db = snr_sum / (float)n_per;
	if (snr_db < 18.0f) return;

	double cx = 0.0, cy = 0.0;
	for (int p = 0; p < n_per; p++) {
		double a = ESP_SDR_TAU * taus[p] / (double)LFM_N;
		cx += cos(a);
		cy += sin(a);
	}
	double tau_mean = atan2(cy, cx) / ESP_SDR_TAU * (double)LFM_N;
	if (tau_mean < 0.0) tau_mean += (double)LFM_N;

	int m_est = (int)llround(((double)n_win_abs + tau_mean - (double)n_edge) / (double)LFM_N);
	double n_true = (double)n_win_abs + tau_mean - (double)m_est * (double)LFM_N;

	float dr = 0.0f, di = 0.0f;
	for (int p = 0; p < n_per - 1; p++) {
		dr += z_re[p + 1] * z_re[p] + z_im[p + 1] * z_im[p];
		di += z_im[p + 1] * z_re[p] - z_re[p + 1] * z_im[p];
	}
	float dphi = atan2f(di, dr);
	float cfo_hz = dphi / (TAU_F * ((float)LFM_N / FS_HZ));

	float sum_re = 0.0f, sum_im = 0.0f;
	for (int p = 0; p < n_per; p++) {
		float ang = -dphi * (float)(m_est + p);
		float ca = cosf(ang), sa = sinf(ang);
		sum_re += z_re[p] * ca - z_im[p] * sa;
		sum_im += z_re[p] * sa + z_im[p] * ca;
	}
	float phi0 = atan2f(sum_im, sum_re);

	out->ok = true;
	out->n_edge = n_edge;
	out->n_true = n_true;
	out->phi0 = phi0;
	out->cfo_hz = cfo_hz;
	out->snr_db = snr_db;
	out->clip = clip;
}

/* ================= Crystal-Locked Beacon TX (Board A stays in TX, NEVER switches T/R!) ================= */
static void cmd_beacon_tx(uint32_t rounds, uint32_t period_ms, int tx_gain)
{
	if (rounds < 2) rounds = 2;
	if (rounds > 2000) rounds = 2000;
	if (period_ms < 5) period_ms = 5;

	esp_sdr_tx_set_gain(tx_gain);
	g_tx_gain = tx_gain;
	apply_tr_mode();

	int drc = esp_sdr_dac_begin(ESP_SDR_RATE_40MSPS);
	if (drc != 0) { P("ERR dac_begin rc=%d\n", drc); return; }
	fill_ping_banks(false);

	const size_t counts[3] = {TX_LFM_SAMPLES, TX_SIL_SAMPLES, TX_SIL_SAMPLES};
	uint64_t T1 = sdr_cycles64() + 5000ULL * 240ULL;
	uint32_t ok_cnt = 0;

	P("BTX_BEGIN rounds=%lu period_ms=%lu tx_gain=%d\n",
	  (unsigned long)rounds, (unsigned long)period_ms, tx_gain);

	for (uint32_t i = 0; i < rounds; i++) {
		if (sdr_console_getc() == 'q') break;
		sleep_until_near(T1, 400);
		int frc = esp_sdr_tx_fire_frame(counts, (uint32_t)T1);
		if (frc == 0) ok_cnt++;
		T1 += (uint64_t)period_ms * 240000ULL;
	}
	esp_sdr_dac_end();
	P("BTX_END ok=%lu/%lu\n", (unsigned long)ok_cnt, (unsigned long)rounds);
}

/* ================= Single-Board T/R Phase Repeatability RX (Board B) ================= */
static void cmd_beacon_rx(uint32_t timeout_s, uint32_t period_ms, int do_flip, int tx_gain)
{
	if (timeout_s < 1) timeout_s = 1;
	if (timeout_s > 60) timeout_s = 60;
	if (period_ms < 5) period_ms = 5;

	esp_sdr_tx_set_gain(tx_gain);
	g_tx_gain = tx_gain;
	apply_tr_mode();

	const size_t counts[3] = {TX_LFM_SAMPLES, TX_SIL_SAMPLES, TX_SIL_SAMPLES};
	struct esp_sdr_rx_burst burst;
	struct burst_meas m;
	int64_t t_start_us = esp_timer_get_time();
	int64_t deadline_us = t_start_us + (int64_t)timeout_s * 1000000LL;
	uint32_t seq = 0;
	bool locked = false;
	uint64_t next_rx_cyc = 0;
	int miss_streak = 0;

	P("BRX_BEGIN timeout_s=%lu period_ms=%lu flip=%d retune=%d settle_us=%lu\n",
	  (unsigned long)timeout_s, (unsigned long)period_ms, do_flip, g_tr_retune, (unsigned long)g_tr_settle_us);

	while (esp_timer_get_time() < deadline_us) {
		if (sdr_console_getc() == 'q') break;

		uint64_t t0 = 0;
		int rrc;
		if (locked) {
			uint64_t now = sdr_cycles64();
			if (next_rx_cyc > now + 500ULL * 240ULL) sleep_until_near(next_rx_cyc, 350);
			rrc = esp_sdr_rx_capture_at(ESP_SDR_RATE_40MSPS, RX_CAP_SAMPLES, &burst, next_rx_cyc, 5000, &t0);
		} else {
			rrc = esp_sdr_rx_capture_at(ESP_SDR_RATE_40MSPS, RX_CAP_SAMPLES, &burst, 0, 5000, &t0);
		}
		if (rrc != 0) continue;

		int n_edge = detect_burst_edge(burst.words, burst.count);
		if (n_edge < 0) {
			if (locked) {
				miss_streak++;
				if (miss_streak >= 3) { locked = false; miss_streak = 0; }
				else next_rx_cyc += (uint64_t)period_ms * 240000ULL;
			}
			continue;
		}
		int slice_off = (n_edge >= 64) ? (n_edge - 64) : 0;
		if (slice_off + (int)RX_SLICE_LEN > (int)burst.count) slice_off = (int)burst.count - (int)RX_SLICE_LEN;
		memcpy(g_rx_slice, &burst.words[slice_off], RX_SLICE_LEN * sizeof(uint32_t));

		if (do_flip) {
			int drc = esp_sdr_dac_begin(ESP_SDR_RATE_40MSPS);
			if (drc == 0) {
				fill_ping_banks(true); /* silent TX burst so we don't disturb A */
				uint32_t t_tx = sdr_cycles32() + sdr_us_to_cycles(100);
				(void)esp_sdr_tx_fire_frame(counts, t_tx);
				esp_sdr_dac_end();
			}
		}

		demod_slice(g_rx_slice, slice_off, n_edge, &m);
		if (m.ok) {
			P("BRX %lu %llu %.4f %.6f %.2f %.2f %d\n",
			  (unsigned long)seq, (unsigned long long)t0,
			  m.n_true, (double)m.phi0, (double)m.cfo_hz, (double)m.snr_db, n_edge);
			seq++;
			uint64_t r2_round = (uint64_t)llround((double)t0 + 6.0 * m.n_true);
			locked = true;
			miss_streak = 0;
			next_rx_cyc = r2_round + (uint64_t)period_ms * 240000ULL - 110ULL * 240ULL;
		}
	}
	P("BRX_END count=%lu\n", (unsigned long)seq);
}

/* ================= Bidirectional Ping-Pong Initiator (Board A) ================= */
static void cmd_ping_run(uint32_t rounds, uint32_t period_ms, uint32_t reply_us, int tx_gain)
{
	if (rounds < 1) rounds = 1;
	if (rounds > 2000) rounds = 2000;
	if (period_ms < 10) period_ms = 10;
	if (reply_us < 800) reply_us = 800;

	esp_sdr_tx_set_gain(tx_gain);
	g_tx_gain = tx_gain;
	apply_tr_mode();

	const size_t counts[3] = {TX_LFM_SAMPLES, TX_SIL_SAMPLES, TX_SIL_SAMPLES};
	struct esp_sdr_rx_burst burst;
	struct burst_meas m;
	uint32_t ok_cnt = 0;
	int64_t t_start_us = esp_timer_get_time();

	P("PING_BEGIN rounds=%lu period_ms=%lu reply_us=%lu tx_gain=%d retune=%d settle_us=%lu\n",
	  (unsigned long)rounds, (unsigned long)period_ms, (unsigned long)reply_us,
	  tx_gain, g_tr_retune, (unsigned long)g_tr_settle_us);

	uint64_t T1 = sdr_cycles64() + 5000ULL * 240ULL;

	for (uint32_t seq = 0; seq < rounds; seq++) {
		if (sdr_console_getc() == 'q') break;

		uint32_t pre_tx_us = (g_tr_retune ? (g_tr_settle_us + 2000U) : 1000U);
		sleep_until_near(T1, pre_tx_us);

		int drc = esp_sdr_dac_begin(ESP_SDR_RATE_40MSPS);
		if (drc != 0) {
			P("PING %lu %lld %llu 0 0 0 0 0 0 -1\n",
			  (unsigned long)seq, (long long)(esp_timer_get_time() - t_start_us), (unsigned long long)T1);
			T1 += (uint64_t)period_ms * 240000ULL;
			continue;
		}
		fill_ping_banks(false);
		int frc = esp_sdr_tx_fire_frame(counts, (uint32_t)T1);
		esp_sdr_dac_end();

		if (frc != 0) {
			P("PING %lu %lld %llu 0 0 0 0 0 0 %d\n",
			  (unsigned long)seq, (long long)(esp_timer_get_time() - t_start_us), (unsigned long long)T1, frc);
			T1 = sdr_cycles64() + (uint64_t)period_ms * 240000ULL;
			continue;
		}

		/* Schedule RX window 110 us before expected reply arrival */
		uint64_t at_rx = T1 + (uint64_t)reply_us * 240ULL - 110ULL * 240ULL;
		sleep_until_near(at_rx, 350);
		uint64_t t0 = 0;
		int rrc = esp_sdr_rx_capture_at(ESP_SDR_RATE_40MSPS, RX_CAP_SAMPLES, &burst, at_rx, 5000, &t0);
		memset(&m, 0, sizeof(m));
		if (rrc == 0) {
			int n_edge = detect_burst_edge(burst.words, burst.count);
			if (n_edge >= 0) {
				int slice_off = (n_edge >= 64) ? (n_edge - 64) : 0;
				if (slice_off + (int)RX_SLICE_LEN > (int)burst.count) slice_off = (int)burst.count - (int)RX_SLICE_LEN;
				memcpy(g_rx_slice, &burst.words[slice_off], RX_SLICE_LEN * sizeof(uint32_t));
				demod_slice(g_rx_slice, slice_off, n_edge, &m);
			}
		}

		int64_t rel_us = esp_timer_get_time() - t_start_us;
		if (m.ok) {
			ok_cnt++;
			P("PING %lu %lld %llu %llu %.4f %.6f %.2f %.2f %d 1\n",
			  (unsigned long)seq, (long long)rel_us,
			  (unsigned long long)T1, (unsigned long long)t0,
			  m.n_true, (double)m.phi0, (double)m.cfo_hz, (double)m.snr_db, m.n_edge);
		} else {
			P("PING %lu %lld %llu %llu 0.0 0.0 0.0 0.0 0 0\n",
			  (unsigned long)seq, (long long)rel_us,
			  (unsigned long long)T1, (unsigned long long)t0);
		}

		T1 += (uint64_t)period_ms * 240000ULL;
		uint64_t now = sdr_cycles64();
		if (T1 < now + (uint64_t)(pre_tx_us + 500U) * 240ULL) {
			T1 = now + (uint64_t)(pre_tx_us + 1000U) * 240ULL;
		}
	}
	P("PING_END ok=%lu/%lu\n", (unsigned long)ok_cnt, (unsigned long)rounds);
}

/* ================= Bidirectional Ping-Pong Responder (Board B, FAST TURNAROUND!) ================= */
static void cmd_pong_run(uint32_t timeout_s, uint32_t reply_us, int tx_gain, uint32_t period_ms)
{
	if (timeout_s < 1) timeout_s = 1;
	if (timeout_s > 120) timeout_s = 120;
	if (reply_us < 800) reply_us = 800;

	esp_sdr_tx_set_gain(tx_gain);
	g_tx_gain = tx_gain;
	apply_tr_mode();

	const size_t counts[3] = {TX_LFM_SAMPLES, TX_SIL_SAMPLES, TX_SIL_SAMPLES};
	struct esp_sdr_rx_burst burst;
	struct burst_meas m;
	int64_t t_start_us = esp_timer_get_time();
	int64_t deadline_us = t_start_us + (int64_t)timeout_s * 1000000LL;
	uint32_t seq = 0;
	bool locked = false;
	uint64_t next_rx_cyc = 0;
	int miss_streak = 0;

	P("PONG_BEGIN timeout_s=%lu reply_us=%lu tx_gain=%d period_ms=%lu retune=%d settle_us=%lu\n",
	  (unsigned long)timeout_s, (unsigned long)reply_us, tx_gain,
	  (unsigned long)period_ms, g_tr_retune, (unsigned long)g_tr_settle_us);

	while (esp_timer_get_time() < deadline_us) {
		if (sdr_console_getc() == 'q') break;

		uint64_t t0 = 0;
		int rrc;
		if (locked && period_ms > 0) {
			uint64_t now = sdr_cycles64();
			if (next_rx_cyc > now + 500ULL * 240ULL) sleep_until_near(next_rx_cyc, 350);
			rrc = esp_sdr_rx_capture_at(ESP_SDR_RATE_40MSPS, RX_CAP_SAMPLES, &burst, next_rx_cyc, 5000, &t0);
		} else {
			rrc = esp_sdr_rx_capture_at(ESP_SDR_RATE_40MSPS, RX_CAP_SAMPLES, &burst, 0, 5000, &t0);
		}
		if (rrc != 0) continue;

		/* Step 1: Fast coarse edge detect (<30 us) */
		int n_edge = detect_burst_edge(burst.words, burst.count);
		if (n_edge < 0) {
			if (locked && period_ms > 0) {
				miss_streak++;
				if (miss_streak >= 3) { locked = false; miss_streak = 0; }
				else next_rx_cyc += (uint64_t)period_ms * 240000ULL;
			}
			continue;
		}

		/* Step 2: Save 6144-sample RX slice before TX overwrites Bank 0 (<20 us) */
		int slice_off = (n_edge >= 64) ? (n_edge - 64) : 0;
		if (slice_off + (int)RX_SLICE_LEN > (int)burst.count) slice_off = (int)burst.count - (int)RX_SLICE_LEN;
		memcpy(g_rx_slice, &burst.words[slice_off], RX_SLICE_LEN * sizeof(uint32_t));

		/* Step 3: IMMEDIATELY schedule & fire Pong at deterministic T3 = t0 + 6*n_edge + reply_us*240! */
		uint64_t T3 = t0 + (uint64_t)n_edge * 6ULL + (uint64_t)reply_us * 240ULL;
		int drc = esp_sdr_dac_begin(ESP_SDR_RATE_40MSPS);
		int frc = -100;
		if (drc == 0) {
			fill_ping_banks(false);
			frc = esp_sdr_tx_fire_frame(counts, (uint32_t)T3);
			esp_sdr_dac_end();
		}

		/* Step 4: Now run full 3-period FFT matched filter on saved slice (zero turnaround penalty!) */
		demod_slice(g_rx_slice, slice_off, n_edge, &m);
		int64_t rel_us = esp_timer_get_time() - t_start_us;
		if (m.ok) {
			P("PONG %lu %lld %llu %.4f %llu %.6f %.2f %.2f %d %d\n",
			  (unsigned long)seq, (long long)rel_us,
			  (unsigned long long)t0, m.n_true, (unsigned long long)T3,
			  (double)m.phi0, (double)m.cfo_hz, (double)m.snr_db, n_edge, frc);
			seq++;
			if (period_ms > 0) {
				uint64_t r2_round = (uint64_t)llround((double)t0 + 6.0 * m.n_true);
				locked = true;
				miss_streak = 0;
				next_rx_cyc = r2_round + (uint64_t)period_ms * 240000ULL - 110ULL * 240ULL;
			}
		}
	}
	P("PONG_END count=%lu\n", (unsigned long)seq);
}

static void print_status(const char *tag)
{
	P("%s tx=0 freq=%lu rx_gain=%d rx_lpf=%d tx_gain=%d retune=%d settle_us=%lu\n",
	  tag, (unsigned long)g_freq_mhz,
	  g_rx_gain, g_rx_lpf, g_tx_gain, g_tr_retune, (unsigned long)g_tr_settle_us);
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
	} else if (!strcmp(argv[0], "status") || !strcmp(argv[0], "tx_stop") || !strcmp(argv[0], "stop")) {
		print_status("STATUS");
	} else if (!strcmp(argv[0], "set_freq") && argc >= 2) {
		uint32_t mhz = (uint32_t)strtoul(argv[1], NULL, 10);
		int rc = esp_sdr_set_freq(mhz);
		if (rc == 0 || rc == -ERANGE) { g_freq_mhz = mhz; P("OK freq=%lu rc=%d\n", (unsigned long)g_freq_mhz, rc); }
		else P("ERR freq=%lu rc=%d\n", (unsigned long)mhz, rc);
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
	} else if (!strcmp(argv[0], "set_tx_gain") && argc >= 2) {
		int g = atoi(argv[1]);
		int rc = esp_sdr_tx_set_gain(g);
		if (rc == 0) { g_tx_gain = g; P("OK tx_gain=%d\n", g_tx_gain); }
		else P("ERR tx_gain=%d rc=%d\n", g, rc);
	} else if (!strcmp(argv[0], "set_tr_mode") && argc >= 2) {
		g_tr_retune = atoi(argv[1]) ? 1 : 0;
		g_tr_settle_us = (argc >= 3) ? (uint32_t)strtoul(argv[2], NULL, 10) : (g_tr_retune ? 3000U : 120U);
		apply_tr_mode();
		P("OK retune=%d settle_us=%lu\n", g_tr_retune, (unsigned long)g_tr_settle_us);
	} else if (!strcmp(argv[0], "beacon_tx") && argc >= 4) {
		cmd_beacon_tx((uint32_t)strtoul(argv[1], NULL, 10), (uint32_t)strtoul(argv[2], NULL, 10), atoi(argv[3]));
	} else if (!strcmp(argv[0], "beacon_rx") && argc >= 4) {
		int tg = (argc >= 5) ? atoi(argv[4]) : 0;
		cmd_beacon_rx((uint32_t)strtoul(argv[1], NULL, 10), (uint32_t)strtoul(argv[2], NULL, 10), atoi(argv[3]), tg);
	} else if (!strcmp(argv[0], "ping_run") && argc >= 4) {
		int tg = (argc >= 5) ? atoi(argv[4]) : g_tx_gain;
		cmd_ping_run((uint32_t)strtoul(argv[1], NULL, 10), (uint32_t)strtoul(argv[2], NULL, 10),
			     (uint32_t)strtoul(argv[3], NULL, 10), tg);
	} else if (!strcmp(argv[0], "pong_run") && argc >= 4) {
		uint32_t period_ms = (argc >= 5) ? (uint32_t)strtoul(argv[4], NULL, 10) : 0U;
		cmd_pong_run((uint32_t)strtoul(argv[1], NULL, 10), (uint32_t)strtoul(argv[2], NULL, 10),
			     atoi(argv[3]), period_ms);
	} else {
		P("ERR unknown cmd\n");
	}
}

static void console_task(void *arg)
{
	(void)arg;
	init_dsp();
	int rc = esp_sdr_init();
	(void)esp_sdr_set_freq(g_freq_mhz);
	(void)esp_sdr_rx_set_lpf(g_rx_lpf);
	(void)esp_sdr_rx_set_gain(g_rx_gain);
	(void)esp_sdr_tx_set_gain(g_tx_gain);
	apply_tr_mode();
	P("ota_sync v2 ready rc=%d freq=%lu\n", rc, (unsigned long)g_freq_mhz);
	P("ota> ");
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
			P("ota> ");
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
	xTaskCreatePinnedToCore(console_task, "ota_cli", 16384, NULL, 5, NULL, 0);
}
