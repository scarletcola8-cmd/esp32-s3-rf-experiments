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
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "ota_srv.h"

#define P(...) sdr_console_printf(__VA_ARGS__)

extern bool esp_sdr_turn_retune;
extern uint32_t esp_sdr_turn_settle_us;
extern int esp_sdr_dac_begin(enum esp_sdr_rate rate);
extern void esp_sdr_dac_end(void);

#define LFM_N            1024U
#define LFM_LOG2N        10U
#define FS_HZ            40000000.0f
#define BW_HZ            20000000.0f
#define TX_PERIODS       5U
#define TX_LFM_SAMPLES   (TX_PERIODS * LFM_N)     /* 5120 samples = 128.0 us */
#define TX_SIL_SAMPLES   256U                     /* 6.4 us trailing silence */
#define RX_CAP_SAMPLES   15360U                   /* 384.0 us RX capture window */
#define RX_SLICE_LEN     3584U                    /* 3.5 LFM periods for demod */
#define DUMP_LEN         2048U                    /* 2 full LFM periods (8 KB) for raw I/Q VLBI */
#define TX_AMP           380.0
#define PI_F             3.14159265358979323846f
#define TAU_F            6.28318530717958647692f
#define MAX_SF           80U
#define SLAVE_ACQ_SF     5U

static bool g_sdr_inited = false;
static bool g_dsp_inited = false;
static uint32_t g_freq_mhz = 2480;
static int g_rx_gain = 25;
static int g_rx_lpf = 0;
static int g_tx_gain = 4;
static int g_tr_retune = 0;
static uint32_t g_tr_settle_us = 120;

static float g_tw_re[LFM_N / 2];
static float g_tw_im[LFM_N / 2];
static uint16_t g_bitrev[LFM_N];
static float g_mf_re[LFM_N];
static float g_mf_im[LFM_N];
static uint32_t g_lfm_period[LFM_N];
static float g_fft_re[LFM_N];
static float g_fft_im[LFM_N];

/* Heap-allocated raw I/Q dump buffers (kept out of static .bss for radio_guard.ld) */
static uint32_t *g_dump_buf[2] = {NULL, NULL};
static struct {
	bool valid;
	int sf;
	int slot;
	uint64_t t0;
	int slice_off;
	int n_edge;
} g_dump_meta[2];

struct rx_rec {
	uint8_t slot;
	uint8_t ok;
	uint64_t t0;
	int32_t n_edge;
	double n_true;
	float phi0;
	float cfo_hz;
	float snr_db;
	uint32_t clip;
};

struct sf_rec {
	uint64_t tx_cyc;
	int8_t tx_rc;
	struct rx_rec rx[2];
};

static struct sf_rec *g_sf_recs = NULL;

static inline uint64_t round6(uint64_t c)
{
	return ((c + 3ULL) / 6ULL) * 6ULL;
}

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
	if (g_dsp_inited) return;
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
	g_dsp_inited = true;
}

static bool enter_sdr_mode(void)
{
	if (g_sdr_inited) return true;
	if (vlbi_ota_is_running()) {
		vlbi_ota_stop();
	}
	init_dsp();
	if (!g_dump_buf[0]) g_dump_buf[0] = malloc(DUMP_LEN * sizeof(uint32_t));
	if (!g_dump_buf[1]) g_dump_buf[1] = malloc(DUMP_LEN * sizeof(uint32_t));
	if (!g_sf_recs) g_sf_recs = malloc(MAX_SF * sizeof(struct sf_rec));
	if (!g_dump_buf[0] || !g_dump_buf[1] || !g_sf_recs) {
		P("ERR malloc failed free=%lu\n", (unsigned long)esp_get_free_heap_size());
		return false;
	}
	int rc = esp_sdr_init();
	if (rc != 0) {
		P("ERR esp_sdr_init rc=%d\n", rc);
		return false;
	}
	esp_sdr_set_freq(g_freq_mhz);
	esp_sdr_rx_set_gain(g_rx_gain);
	esp_sdr_rx_set_lpf(g_rx_lpf);
	esp_sdr_tx_set_gain(g_tx_gain);
	esp_sdr_turn_retune = (g_tr_retune != 0);
	esp_sdr_turn_settle_us = g_tr_settle_us;
	g_sdr_inited = true;
	return true;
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

static int detect_burst_edge(const uint32_t *words, size_t n_cap)
{
	const int blk = 64;
	const int n_blk = (int)(n_cap / blk);
	static float blk_pwr[256];
	float p_max = 0.0f, p_min = 1e30f;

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
	p_noise = (n_noise > 0) ? (p_noise / (float)n_noise) : p_min;
	if (p_max < 5.0f * (p_noise + 1.0f) || p_max < 100.0f) return -1;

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

static void demod_slice(const uint32_t *slice, int slice_off, int n_edge, struct rx_rec *out)
{
	out->ok = 0;
	out->n_edge = n_edge;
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
		float pk_m2 = -1.0f, tot_m2 = 0.0f;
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
	if (snr_db < 15.0f) return;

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

	out->ok = 1;
	out->n_true = n_true;
	out->phi0 = phi0;
	out->cfo_hz = cfo_hz;
	out->snr_db = snr_db;
	out->clip = clip;
}

static void do_rx_slot(uint64_t rx_at_cyc, int slot, int sf, int rx_idx, int dump_sf, struct rx_rec *rec)
{
	memset(rec, 0, sizeof(*rec));
	rec->slot = (uint8_t)slot;

	sleep_until_near(rx_at_cyc, 300);
	struct esp_sdr_rx_burst burst;
	uint64_t t0 = 0;
	int rc = esp_sdr_rx_capture_at(ESP_SDR_RATE_40MSPS, RX_CAP_SAMPLES, &burst, rx_at_cyc, 1500, &t0);
	rec->t0 = t0;
	if (rc != 0) return;

	int n_edge = detect_burst_edge(burst.words, burst.count);
	if (n_edge < 0) return;

	int slice_off = n_edge + 256;
	if (slice_off < 0) slice_off = 0;
	if (slice_off + (int)RX_SLICE_LEN > (int)burst.count) {
		slice_off = (int)burst.count - (int)RX_SLICE_LEN;
	}
	demod_slice(&burst.words[slice_off], slice_off, n_edge, rec);

	if (sf == dump_sf && rx_idx >= 0 && rx_idx < 2 && rec->ok) {
		memcpy(g_dump_buf[rx_idx], &burst.words[slice_off], DUMP_LEN * sizeof(uint32_t));
		g_dump_meta[rx_idx].valid = true;
		g_dump_meta[rx_idx].sf = sf;
		g_dump_meta[rx_idx].slot = slot;
		g_dump_meta[rx_idx].t0 = t0;
		g_dump_meta[rx_idx].slice_off = slice_off;
		g_dump_meta[rx_idx].n_edge = n_edge;
	}
}

static void do_tx_slot(uint64_t tx_cyc, bool active, struct sf_rec *srec)
{
	if (!active) {
		srec->tx_cyc = 0;
		srec->tx_rc = -1;
		return;
	}
	const size_t counts[3] = {TX_LFM_SAMPLES, TX_SIL_SAMPLES, TX_SIL_SAMPLES};
	sleep_until_near(tx_cyc, 600);
	int drc = esp_sdr_dac_begin(ESP_SDR_RATE_40MSPS);
	if (drc != 0) {
		srec->tx_cyc = tx_cyc;
		srec->tx_rc = (int8_t)drc;
		return;
	}
	fill_ping_banks(false);
	int frc = esp_sdr_tx_fire_frame(counts, (uint32_t)tx_cyc);
	esp_sdr_dac_end();
	srec->tx_cyc = tx_cyc;
	srec->tx_rc = (int8_t)frc;
}

static void cmd_tdma(int role, uint32_t n_sf, uint32_t slot_ms, int dump_sf)
{
	if (!enter_sdr_mode()) return;
	if (role < 0 || role > 2) { P("ERR role must be 0..2\n"); return; }
	if (n_sf < 10) n_sf = 10;
	if (n_sf > MAX_SF) n_sf = MAX_SF;
	if (slot_ms < 2) slot_ms = 2;
	if (slot_ms > 20) slot_ms = 20;

	esp_sdr_tx_set_gain(g_tx_gain);
	esp_sdr_rx_set_gain(g_rx_gain);
	esp_sdr_rx_set_lpf(g_rx_lpf);
	esp_sdr_turn_retune = (g_tr_retune != 0);
	esp_sdr_turn_settle_us = g_tr_settle_us;

	memset(g_sf_recs, 0, n_sf * sizeof(struct sf_rec));
	g_dump_meta[0].valid = false;
	g_dump_meta[1].valid = false;

	const uint64_t slot_cyc = (uint64_t)slot_ms * 240000ULL;
	const uint64_t sf_cyc = 3ULL * slot_cyc;
	const uint64_t pre_cyc = 128ULL * 240ULL; /* 128 us before nominal TX start */

	uint64_t T_sf = 0;

	if (role == 0) {
		/* Master (Board A) */
		T_sf = round6(sdr_cycles64() + 5000ULL * 240ULL);
		P("TDMA_START role=0 n_sf=%lu slot_ms=%lu dump_sf=%d\n",
		  (unsigned long)n_sf, (unsigned long)slot_ms, dump_sf);
		for (uint32_t sf = 0; sf < n_sf; sf++) {
			struct sf_rec *sr = &g_sf_recs[sf];
			do_tx_slot(T_sf, true, sr);
			do_rx_slot(T_sf + slot_cyc - pre_cyc, 1, (int)sf, 0, dump_sf, &sr->rx[0]);
			do_rx_slot(T_sf + 2ULL * slot_cyc - pre_cyc, 2, (int)sf, 1, dump_sf, &sr->rx[1]);
			T_sf += sf_cyc;
		}
	} else {
		/* Slave (role 1 = Board B, role 2 = Board C) */
		P("TDMA_ARMED role=%d n_sf=%lu slot_ms=%lu dump_sf=%d\n",
		  role, (unsigned long)n_sf, (unsigned long)slot_ms, dump_sf);
		int64_t deadline_us = esp_timer_get_time() + 15000000LL; /* 15 s search timeout */
		bool locked = false;
		struct rx_rec acq_rec;
		memset(&acq_rec, 0, sizeof(acq_rec));
		acq_rec.slot = 0;

		while (esp_timer_get_time() < deadline_us) {
			if (sdr_console_getc() == 'q') {
				P("TDMA_ABORT\n");
				return;
			}
			struct esp_sdr_rx_burst burst;
			uint64_t t0 = 0;
			int rc = esp_sdr_rx_capture_at(ESP_SDR_RATE_40MSPS, RX_CAP_SAMPLES, &burst, 0, 0, &t0);
			if (rc != 0) continue;
			int n_edge = detect_burst_edge(burst.words, burst.count);
			if (n_edge < 0) continue;
			int slice_off = n_edge + 256;
			if (slice_off < 0) slice_off = 0;
			if (slice_off + (int)RX_SLICE_LEN > (int)burst.count) {
				slice_off = (int)burst.count - (int)RX_SLICE_LEN;
			}
			acq_rec.t0 = t0;
			demod_slice(&burst.words[slice_off], slice_off, n_edge, &acq_rec);
			if (acq_rec.ok && acq_rec.snr_db >= 28.0f) {
				uint64_t t_arr = t0 + (uint64_t)llround(6.0 * acq_rec.n_true);
				T_sf = round6(t_arr);
				locked = true;
				break;
			}
		}
		if (!locked) {
			P("TDMA_TIMEOUT role=%d\n", role);
			return;
		}
		for (uint32_t sf = 0; sf < n_sf; sf++) {
			struct sf_rec *sr = &g_sf_recs[sf];
			if (sf == 0) {
				sr->rx[0] = acq_rec;
			} else {
				do_rx_slot(T_sf - pre_cyc, 0, (int)sf, 0, dump_sf, &sr->rx[0]);
			}
			bool tx_active = (sf >= SLAVE_ACQ_SF);
			if (role == 1) {
				do_tx_slot(T_sf + slot_cyc, tx_active, sr);
				do_rx_slot(T_sf + 2ULL * slot_cyc - pre_cyc, 2, (int)sf, 1, dump_sf, &sr->rx[1]);
			} else {
				do_rx_slot(T_sf + slot_cyc - pre_cyc, 1, (int)sf, 1, dump_sf, &sr->rx[1]);
				do_tx_slot(T_sf + 2ULL * slot_cyc, tx_active, sr);
			}
			T_sf += sf_cyc;
		}
	}

	/* Print all records cleanly after the RF run finishes */
	P("TDMA_DATA_BEGIN role=%d n_sf=%lu slot_ms=%lu freq=%lu tx_gain=%d rx_gain=%d tr_retune=%d\n",
	  role, (unsigned long)n_sf, (unsigned long)slot_ms, (unsigned long)g_freq_mhz,
	  g_tx_gain, g_rx_gain, g_tr_retune);
	for (uint32_t sf = 0; sf < n_sf; sf++) {
		const struct sf_rec *sr = &g_sf_recs[sf];
		P("SF %lu tx_cyc=%llu tx_rc=%d", (unsigned long)sf, (unsigned long long)sr->tx_cyc, (int)sr->tx_rc);
		for (int r = 0; r < 2; r++) {
			const struct rx_rec *x = &sr->rx[r];
			P(" | r%d s=%u ok=%u t0=%llu ne=%ld nt=%.4f phi=%.5f cfo=%.1f snr=%.1f cl=%lu",
			  r, (unsigned)x->slot, (unsigned)x->ok, (unsigned long long)x->t0,
			  (long)x->n_edge, x->n_true, x->phi0, x->cfo_hz, x->snr_db, (unsigned long)x->clip);
		}
		P("\n");
		if ((sf & 7U) == 7U) vTaskDelay(pdMS_TO_TICKS(2));
	}
	P("TDMA_DATA_END role=%d dump0=%d dump1=%d\n",
	  role, g_dump_meta[0].valid ? 1 : 0, g_dump_meta[1].valid ? 1 : 0);
}

static void cmd_dump(int idx)
{
	if (idx < 0 || idx > 1 || !g_dump_meta[idx].valid || !g_dump_buf[idx]) {
		P("ERR dump %d not valid\n", idx);
		return;
	}
	P("DUMP_BEGIN idx=%d sf=%d slot=%d t0=%llu slice_off=%d n_edge=%d len=%u\n",
	  idx, g_dump_meta[idx].sf, g_dump_meta[idx].slot,
	  (unsigned long long)g_dump_meta[idx].t0,
	  g_dump_meta[idx].slice_off, g_dump_meta[idx].n_edge, (unsigned)DUMP_LEN);
	const uint32_t *w = g_dump_buf[idx];
	char line[64 * 6 + 4];
	for (uint32_t i = 0; i < DUMP_LEN; i += 64) {
		int pos = 0;
		for (uint32_t j = 0; j < 64 && (i + j) < DUMP_LEN; j++) {
			uint32_t v = w[i + j] & 0xFFFFFU; /* 20-bit raw I/Q word */
			pos += snprintf(line + pos, sizeof(line) - pos, "%05lx", (unsigned long)v);
		}
		line[pos] = '\0';
		P("D %s\n", line);
		if (((i >> 6) & 7U) == 7U) vTaskDelay(pdMS_TO_TICKS(2));
	}
	P("DUMP_END idx=%d\n", idx);
}

static void handle_line(char *line)
{
	while (*line == ' ' || *line == '\t') line++;
	if (*line == '\0') return;

	if (strcmp(line, "PING") == 0) {
		P("PONG tag=%s sdr=%d ota=%d freq=%lu tx_gain=%d rx_gain=%d tr_retune=%d\n",
		  OTA_BUILD_TAG, g_sdr_inited ? 1 : 0, vlbi_ota_is_running() ? 1 : 0,
		  (unsigned long)g_freq_mhz, g_tx_gain, g_rx_gain, g_tr_retune);
	} else if (strcmp(line, "SDR") == 0) {
		if (enter_sdr_mode()) {
			P("SDR_READY freq=%lu tx_gain=%d rx_gain=%d tr_retune=%d\n",
			  (unsigned long)g_freq_mhz, g_tx_gain, g_rx_gain, g_tr_retune);
		}
	} else if (strncmp(line, "CFG ", 4) == 0) {
		unsigned long f = g_freq_mhz;
		int tg = g_tx_gain, rg = g_rx_gain, tr = g_tr_retune;
		int n = sscanf(line + 4, "%lu %d %d %d", &f, &tg, &rg, &tr);
		if (n >= 1) g_freq_mhz = (uint32_t)f;
		if (n >= 2) g_tx_gain = tg;
		if (n >= 3) g_rx_gain = rg;
		if (n >= 4) g_tr_retune = tr;
		if (enter_sdr_mode()) {
			esp_sdr_set_freq(g_freq_mhz);
			esp_sdr_tx_set_gain(g_tx_gain);
			esp_sdr_rx_set_gain(g_rx_gain);
			esp_sdr_turn_retune = (g_tr_retune != 0);
			P("CFG_OK freq=%lu tx_gain=%d rx_gain=%d tr_retune=%d\n",
			  (unsigned long)g_freq_mhz, g_tx_gain, g_rx_gain, g_tr_retune);
		}
	} else if (strncmp(line, "TDMA ", 5) == 0) {
		int role = 0, dump_sf = 25;
		unsigned long n_sf = 80, slot_ms = 3;
		sscanf(line + 5, "%d %lu %lu %d", &role, &n_sf, &slot_ms, &dump_sf);
		cmd_tdma(role, (uint32_t)n_sf, (uint32_t)slot_ms, dump_sf);
	} else if (strncmp(line, "DUMP ", 5) == 0) {
		int idx = atoi(line + 5);
		cmd_dump(idx);
	} else if (strcmp(line, "TX_OFF") == 0) {
		if (g_sdr_inited) esp_sdr_dac_end();
		P("TX_OFF_OK\n");
	} else if (strcmp(line, "REBOOT") == 0) {
		P("REBOOTING\n");
		vTaskDelay(pdMS_TO_TICKS(100));
		esp_restart();
	} else {
		P("ERR unknown cmd: %s\n", line);
	}
}

static void console_task(void *arg)
{
	(void)arg;
	bool ota_ok = vlbi_ota_start();
	P("VLBI_BOOT tag=%s ota=%d\n", OTA_BUILD_TAG, ota_ok ? 1 : 0);
	sdr_console_sync();

	char buf[128];
	size_t pos = 0;
	for (;;) {
		int c = sdr_console_getc();
		if (c < 0) {
			vTaskDelay(pdMS_TO_TICKS(5));
			continue;
		}
		if (c == '\r' || c == '\n') {
			buf[pos] = '\0';
			if (pos > 0) {
				handle_line(buf);
				sdr_console_sync();
			}
			pos = 0;
		} else if (pos + 1 < sizeof(buf)) {
			buf[pos++] = (char)c;
		}
	}
}

void app_main(void)
{
	sdr_os_init();
	esp_log_set_vprintf(sdr_console_vprintf);
	xTaskCreatePinnedToCore(console_task, "vlbi_cli", 16384, NULL, 5, NULL, 0);
}
