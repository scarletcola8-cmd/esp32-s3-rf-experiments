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

/* Non-static internal symbols from esp_sdr & ROM */
extern bool esp_sdr_turn_retune;
extern uint32_t esp_sdr_turn_settle_us;
extern int esp_sdr_dac_begin(enum esp_sdr_rate rate);
extern void esp_sdr_dac_end(void);
extern void regi2c_enter_critical(void);
extern void regi2c_exit_critical(void);
extern unsigned rom_chip_i2c_readReg(unsigned, unsigned, unsigned);

#define LFM_N            1024U
#define LFM_LOG2N        10U
#define FS_HZ            40000000.0f
#define TX_PERIODS       5U
#define TX_LFM_SAMPLES   (TX_PERIODS * LFM_N)     /* 5120 samples = 128.0 us */
#define TX_SIL_SAMPLES   256U                     /* 6.4 us trailing silence in Bank 1 & 2 */
#define RX_CAP_SAMPLES   15360U                   /* 384.0 us RX capture window */
#define RX_SLICE_LEN     (TX_LFM_SAMPLES + 1024U) /* 6144 samples saved before TX overwrites Bank 0 */
#define TX_AMP           380.0
#define PI_F             3.14159265358979323846f
#define TAU_F            6.28318530717958647692f
#define CTF_BINS         64U                      /* 64 bins across [-256..+248] step 8 => [-10, +9.6875] MHz */

static float g_lfm_bw_hz = 20000000.0f;
static uint32_t g_freq_mhz = 2480U;
static int g_rx_gain = 25;
static int g_rx_lpf = 0;
static int g_tx_gain = 6;
static int g_tr_retune = 0;
static uint32_t g_tr_settle_us = 120U;
static int g_dump_ctf = 0;

static float g_tw_re[LFM_N / 2];
static float g_tw_im[LFM_N / 2];
static uint16_t g_bitrev[LFM_N];
static float g_mf_re[LFM_N];
static float g_mf_im[LFM_N];
static float g_mf_flat_re[LFM_N];
static float g_mf_flat_im[LFM_N];
static uint32_t g_lfm_period[LFM_N];
static uint32_t g_rx_slice[RX_SLICE_LEN];
static float g_fft_re[LFM_N];
static float g_fft_im[LFM_N];
static float g_ctf_re[CTF_BINS];
static float g_ctf_im[CTF_BINS];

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
		double phi = (double)PI_F * ((double)g_lfm_bw_hz / (double)FS_HZ) * ((nd * nd) / (double)LFM_N - nd);
		double c = cos(phi), s = sin(phi);
		g_fft_re[n] = (float)c;
		g_fft_im[n] = (float)s;
		g_lfm_period[n] = esp_sdr_tx_word((int16_t)lrint(TX_AMP * c), (int16_t)lrint(TX_AMP * s));
	}
	fft1024(g_fft_re, g_fft_im, false);

	const float bw_half = g_lfm_bw_hz * 0.5f;
	for (uint32_t k = 0; k < LFM_N; k++) {
		int32_t ks = (k < LFM_N / 2) ? (int32_t)k : ((int32_t)k - (int32_t)LFM_N);
		float fk = (float)ks * (FS_HZ / (float)LFM_N);
		float w = 0.0f;
		float m2 = g_fft_re[k] * g_fft_re[k] + g_fft_im[k] * g_fft_im[k];
		if (k != 0U && fabsf(fk) <= bw_half) {
			w = 0.54f + 0.46f * cosf(PI_F * fk / bw_half);
			if (m2 > 1e-6f) {
				g_mf_flat_re[k] =  g_fft_re[k] / m2;
				g_mf_flat_im[k] = -g_fft_im[k] / m2;
			} else {
				g_mf_flat_re[k] = 0.0f;
				g_mf_flat_im[k] = 0.0f;
			}
		} else {
			g_mf_flat_re[k] = 0.0f;
			g_mf_flat_im[k] = 0.0f;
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
		if (now + margin_cyc >= target_cyc64) return;
		uint64_t rem_us = (target_cyc64 - now) / 240ULL - margin_us;
		if (rem_us >= 2000ULL) {
			sdr_sleep_ms((uint32_t)(rem_us / 1000ULL) - 1U);
		} else {
			sdr_sleep_us(200U);
		}
	}
}

static int detect_burst_edge(const uint32_t *words, size_t n_cap)
{
	if (n_cap < 8192U) return -1;
	const int n_blk = (int)(n_cap / 64U);
	float bpwr[260];
	float bmax = 0.0f;
	for (int b = 0; b < n_blk; b++) {
		float si = 0.0f, sq = 0.0f;
		const uint32_t *w = &words[b * 64];
		for (int i = 0; i < 64; i += 4) {
			si += (float)esp_sdr_rx_i(w[i]);
			sq += (float)esp_sdr_rx_q(w[i]);
		}
		float mi = si * (1.0f / 16.0f);
		float mq = sq * (1.0f / 16.0f);
		float acc = 0.0f;
		for (int i = 0; i < 64; i += 4) {
			float di = (float)esp_sdr_rx_i(w[i]) - mi;
			float dq = (float)esp_sdr_rx_q(w[i]) - mq;
			acc += di * di + dq * dq;
		}
		bpwr[b] = acc * (1.0f / 16.0f);
		if (bpwr[b] > bmax) bmax = bpwr[b];
	}
	if (bmax < 120.0f) return -1;

	float sorted[260];
	int ns = (n_blk > 256) ? 256 : n_blk;
	for (int i = 0; i < ns; i++) sorted[i] = bpwr[i];
	for (int i = 1; i < ns; i++) {
		float key = sorted[i];
		int j = i - 1;
		while (j >= 0 && sorted[j] > key) { sorted[j + 1] = sorted[j]; j--; }
		sorted[j + 1] = key;
	}
	float nf = sorted[ns / 4];
	if (bmax < nf * 8.0f) return -1;

	float thr = nf + 0.25f * (bmax - nf);
	int b_start = -1;
	for (int b = 2; b < n_blk - 64; b++) {
		if (bpwr[b] > thr && bpwr[b - 1] <= thr && bpwr[b + 2] > thr && bpwr[b + 10] > thr) {
			b_start = b;
			break;
		}
	}
	if (b_start < 0) return -1;

	int n_lo = (b_start - 1) * 64;
	if (n_lo < 64) n_lo = 64;
	int n_hi = (b_start + 1) * 64;
	float si = 0.0f, sq = 0.0f;
	for (int i = n_lo - 64; i < n_lo; i++) {
		si += (float)esp_sdr_rx_i(words[i]);
		sq += (float)esp_sdr_rx_q(words[i]);
	}
	float mi = si / 64.0f, mq = sq / 64.0f;
	for (int n = n_lo; n < n_hi; n++) {
		float di = (float)esp_sdr_rx_i(words[n]) - mi;
		float dq = (float)esp_sdr_rx_q(words[n]) - mq;
		if (di * di + dq * dq > thr) return n;
	}
	return b_start * 64;
}

struct burst_meas {
	bool ok;
	int n_edge;
	double n_true;
	float phi0;
	float cfo_hz;
	float snr_db;
	float pk_mag;
	uint32_t clip;
};

static void demod_slice(const uint32_t *slice, int slice_off, int n_edge, struct burst_meas *out, bool save_ctf)
{
	memset(out, 0, sizeof(*out));
	int n_win_abs = n_edge + 512;
	int n_win_rel = n_win_abs - slice_off;
	if (n_win_rel < 0 || n_win_rel + 3 * (int)LFM_N > (int)RX_SLICE_LEN) return;

	const int n_per = 3;
	float z_re[3], z_im[3];
	double taus[3];
	float snr_sum = 0.0f;
	float mag_sum = 0.0f;
	uint32_t clip = 0;
	float per_ctf_re[3][CTF_BINS];
	float per_ctf_im[3][CTF_BINS];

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
		if (save_ctf) {
			for (uint32_t b = 0; b < CTF_BINS; b++) {
				int32_t k_signed = -256 + (int32_t)b * 8;
				uint32_t k_idx = (uint32_t)k_signed & (LFM_N - 1U);
				float xr = g_fft_re[k_idx], xi = g_fft_im[k_idx];
				float hr = g_mf_flat_re[k_idx], hi = g_mf_flat_im[k_idx];
				per_ctf_re[p][b] = xr * hr - xi * hi;
				per_ctf_im[p][b] = xr * hi + xi * hr;
			}
		}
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
		mag_sum += sqrtf(pk_m2);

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
	if (snr_db < 14.0f) return;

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

	if (save_ctf) {
		for (uint32_t b = 0; b < CTF_BINS; b++) {
			float cre = 0.0f, cim = 0.0f;
			for (int p = 0; p < n_per; p++) {
				float ang = -dphi * (float)(m_est + p);
				float ca = cosf(ang), sa = sinf(ang);
				cre += per_ctf_re[p][b] * ca - per_ctf_im[p][b] * sa;
				cim += per_ctf_re[p][b] * sa + per_ctf_im[p][b] * ca;
			}
			/* Align cyclic delay tau_mean so direct path sits at delay 0 in baseband */
			int32_t k_signed = -256 + (int32_t)b * 8;
			float del_ang = (float)(ESP_SDR_TAU * (double)k_signed * tau_mean / (double)LFM_N);
			float cd = cosf(del_ang), sd = sinf(del_ang);
			g_ctf_re[b] = (cre * cd - cim * sd) / (float)n_per;
			g_ctf_im[b] = (cre * sd + cim * cd) / (float)n_per;
		}
	}

	out->ok = true;
	out->n_edge = n_edge;
	out->n_true = n_true;
	out->phi0 = phi0;
	out->cfo_hz = cfo_hz;
	out->snr_db = snr_db;
	out->pk_mag = mag_sum / (float)n_per;
	out->clip = clip;
}

static void print_ctf(const char *tag, uint32_t seq)
{
	P("%s %lu %lu %u", tag, (unsigned long)seq, (unsigned long)g_freq_mhz, (unsigned)CTF_BINS);
	for (uint32_t b = 0; b < CTF_BINS; b++) {
		P(" %.4f,%.4f", (double)g_ctf_re[b], (double)g_ctf_im[b]);
	}
	P("\n");
}

/* ================= RX-only PLL Lock Map Scan (TX stays completely OFF) ================= */
static void cmd_pll_scan(uint32_t start_mhz, uint32_t end_mhz, uint32_t step_mhz, int rx_gain)
{
	if (step_mhz < 1U) step_mhz = 1U;
	if (end_mhz < start_mhz) end_mhz = start_mhz;

	int saved_gain = g_rx_gain;
	uint32_t saved_freq = g_freq_mhz;
	if (rx_gain >= 0) esp_sdr_rx_set_gain(rx_gain);

	P("PLL_SCAN_BEGIN start=%lu end=%lu step=%lu rx_gain=%d\n",
	  (unsigned long)start_mhz, (unsigned long)end_mhz, (unsigned long)step_mhz,
	  rx_gain >= 0 ? rx_gain : g_rx_gain);

	struct esp_sdr_rx_burst burst;
	for (uint32_t mhz = start_mhz; mhz <= end_mhz; mhz += step_mhz) {
		if (sdr_console_getc() == 'q') break;

		int rc = esp_sdr_set_freq(mhz);

		regi2c_enter_critical();
		unsigned r62_12 = rom_chip_i2c_readReg(0x62U, 1U, 12U);
		unsigned r62_1  = rom_chip_i2c_readReg(0x62U, 1U, 1U);
		unsigned r62_2  = rom_chip_i2c_readReg(0x62U, 1U, 2U);
		unsigned r63_3  = rom_chip_i2c_readReg(0x63U, 1U, 3U);
		unsigned r63_4  = rom_chip_i2c_readReg(0x63U, 1U, 4U);
		unsigned r63_5  = rom_chip_i2c_readReg(0x63U, 1U, 5U);
		unsigned r65_0  = rom_chip_i2c_readReg(0x65U, 1U, 0U);
		regi2c_exit_critical();

		unsigned vco_win = (r62_12 >> 2) & 0x3U;
		unsigned div56   = (r65_0 >> 4) & 0x1U;
		uint32_t sdm     = ((uint32_t)r63_3 << 16) | ((uint32_t)r63_4 << 8) | (uint32_t)r63_5;

		float rx_rms = -1.0f, dc_i = 0.0f, dc_q = 0.0f;
		uint32_t clip = 0;
		uint64_t t0 = 0;
		int rrc = esp_sdr_rx_capture_at(ESP_SDR_RATE_40MSPS, 1024U, &burst, 0, 5000, &t0);
		if (rrc == 0 && burst.count >= 1024U) {
			float si = 0.0f, sq = 0.0f;
			for (uint32_t n = 0; n < 1024U; n++) {
				int16_t iv = esp_sdr_rx_i(burst.words[n]);
				int16_t qv = esp_sdr_rx_q(burst.words[n]);
				if (iv <= -510 || iv >= 510 || qv <= -510 || qv >= 510) clip++;
				si += (float)iv; sq += (float)qv;
			}
			dc_i = si / 1024.0f;
			dc_q = sq / 1024.0f;
			float acc = 0.0f;
			for (uint32_t n = 0; n < 1024U; n++) {
				float di = (float)esp_sdr_rx_i(burst.words[n]) - dc_i;
				float dq = (float)esp_sdr_rx_q(burst.words[n]) - dc_q;
				acc += di * di + dq * dq;
			}
			rx_rms = sqrtf(acc / 1024.0f);
		}

		P("PLL %lu %d %u 0x%02x %u %u 0x%06lx %u %.2f %.2f %.2f %lu\n",
		  (unsigned long)mhz, rc, vco_win, r62_12, r62_1, r62_2,
		  (unsigned long)sdm, div56, (double)rx_rms, (double)dc_i, (double)dc_q,
		  (unsigned long)clip);
	}

	esp_sdr_set_freq(saved_freq);
	if (rx_gain >= 0) esp_sdr_rx_set_gain(saved_gain);
	P("PLL_SCAN_END\n");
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

	P("PING_BEGIN freq=%lu rounds=%lu period_ms=%lu reply_us=%lu tx_gain=%d retune=%d bw=%.1f\n",
	  (unsigned long)g_freq_mhz, (unsigned long)rounds, (unsigned long)period_ms,
	  (unsigned long)reply_us, tx_gain, g_tr_retune, (double)(g_lfm_bw_hz * 1e-6f));

	uint64_t T1 = sdr_cycles64() + 5000ULL * 240ULL;

	for (uint32_t seq = 0; seq < rounds; seq++) {
		if (sdr_console_getc() == 'q') break;

		uint32_t pre_tx_us = (g_tr_retune ? (g_tr_settle_us + 2000U) : 1000U);
		sleep_until_near(T1, pre_tx_us);

		int drc = esp_sdr_dac_begin(ESP_SDR_RATE_40MSPS);
		if (drc != 0) {
			P("PING %lu %lld %llu 0 0 0 0 0 0 0 -1\n",
			  (unsigned long)seq, (long long)(esp_timer_get_time() - t_start_us), (unsigned long long)T1);
			T1 += (uint64_t)period_ms * 240000ULL;
			continue;
		}
		fill_ping_banks(false);
		int frc = esp_sdr_tx_fire_frame(counts, (uint32_t)T1);
		esp_sdr_dac_end();

		if (frc != 0) {
			P("PING %lu %lld %llu 0 0 0 0 0 0 0 %d\n",
			  (unsigned long)seq, (long long)(esp_timer_get_time() - t_start_us), (unsigned long long)T1, frc);
			T1 = sdr_cycles64() + (uint64_t)period_ms * 240000ULL;
			continue;
		}

		uint64_t at_rx = T1 + (uint64_t)reply_us * 240ULL - 110ULL * 240ULL;
		sleep_until_near(at_rx, 350);
		uint64_t t0 = 0;
		int rrc = esp_sdr_rx_capture_at(ESP_SDR_RATE_40MSPS, RX_CAP_SAMPLES, &burst, at_rx, 5000, &t0);
		memset(&m, 0, sizeof(m));
		bool want_ctf = (g_dump_ctf != 0) && (seq == rounds - 1U);
		if (rrc == 0) {
			int n_edge = detect_burst_edge(burst.words, burst.count);
			if (n_edge >= 0) {
				int slice_off = (n_edge >= 64) ? (n_edge - 64) : 0;
				if (slice_off + (int)RX_SLICE_LEN > (int)burst.count) slice_off = (int)burst.count - (int)RX_SLICE_LEN;
				memcpy(g_rx_slice, &burst.words[slice_off], RX_SLICE_LEN * sizeof(uint32_t));
				demod_slice(g_rx_slice, slice_off, n_edge, &m, want_ctf);
			}
		}

		int64_t rel_us = esp_timer_get_time() - t_start_us;
		if (m.ok) {
			ok_cnt++;
			P("PING %lu %lld %llu %llu %.4f %.6f %.2f %.2f %.3f %d 1\n",
			  (unsigned long)seq, (long long)rel_us,
			  (unsigned long long)T1, (unsigned long long)t0,
			  m.n_true, (double)m.phi0, (double)m.cfo_hz, (double)m.snr_db, (double)m.pk_mag, m.n_edge);
			if (want_ctf) print_ctf("CTF_A", seq);
		} else {
			P("PING %lu %lld %llu %llu 0.0 0.0 0.0 0.0 0.0 0 0\n",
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

/* ================= Bidirectional Ping-Pong Responder (Board B) ================= */
static void cmd_pong_run(uint32_t timeout_ms, uint32_t reply_us, int tx_gain, uint32_t period_ms, uint32_t max_count)
{
	if (timeout_ms < 50) timeout_ms = 50;
	if (timeout_ms > 120000) timeout_ms = 120000;
	if (reply_us < 800) reply_us = 800;

	esp_sdr_tx_set_gain(tx_gain);
	g_tx_gain = tx_gain;
	apply_tr_mode();

	const size_t counts[3] = {TX_LFM_SAMPLES, TX_SIL_SAMPLES, TX_SIL_SAMPLES};
	struct esp_sdr_rx_burst burst;
	struct burst_meas m;
	int64_t t_start_us = esp_timer_get_time();
	int64_t deadline_us = t_start_us + (int64_t)timeout_ms * 1000LL;
	uint32_t seq = 0;
	bool locked = false;
	uint64_t next_rx_cyc = 0;
	int miss_streak = 0;

	P("PONG_BEGIN freq=%lu timeout_ms=%lu reply_us=%lu tx_gain=%d period_ms=%lu max=%lu\n",
	  (unsigned long)g_freq_mhz, (unsigned long)timeout_ms, (unsigned long)reply_us,
	  tx_gain, (unsigned long)period_ms, (unsigned long)max_count);

	while (esp_timer_get_time() < deadline_us) {
		if (max_count > 0 && seq >= max_count) break;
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

		int n_edge = detect_burst_edge(burst.words, burst.count);
		if (n_edge < 0) {
			if (locked && period_ms > 0) {
				miss_streak++;
				if (miss_streak >= 3) { locked = false; miss_streak = 0; }
				else next_rx_cyc += (uint64_t)period_ms * 240000ULL;
			}
			continue;
		}

		int slice_off = (n_edge >= 64) ? (n_edge - 64) : 0;
		if (slice_off + (int)RX_SLICE_LEN > (int)burst.count) slice_off = (int)burst.count - (int)RX_SLICE_LEN;
		memcpy(g_rx_slice, &burst.words[slice_off], RX_SLICE_LEN * sizeof(uint32_t));

		uint64_t T3 = t0 + (uint64_t)n_edge * 6ULL + (uint64_t)reply_us * 240ULL;
		int drc = esp_sdr_dac_begin(ESP_SDR_RATE_40MSPS);
		int frc = -100;
		if (drc == 0) {
			fill_ping_banks(false);
			frc = esp_sdr_tx_fire_frame(counts, (uint32_t)T3);
			esp_sdr_dac_end();
		}

		bool want_ctf = (g_dump_ctf != 0) && (max_count == 0 || seq + 1U == max_count);
		demod_slice(g_rx_slice, slice_off, n_edge, &m, want_ctf);
		int64_t rel_us = esp_timer_get_time() - t_start_us;
		if (m.ok) {
			P("PONG %lu %lld %llu %.4f %llu %.6f %.2f %.2f %.3f %d %d\n",
			  (unsigned long)seq, (long long)rel_us,
			  (unsigned long long)t0, m.n_true, (unsigned long long)T3,
			  (double)m.phi0, (double)m.cfo_hz, (double)m.snr_db, (double)m.pk_mag, n_edge, frc);
			if (want_ctf) print_ctf("CTF_B", seq);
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
	P("%s tx=0 freq=%lu rx_gain=%d rx_lpf=%d tx_gain=%d retune=%d settle_us=%lu bw=%.1f ctf=%d\n",
	  tag, (unsigned long)g_freq_mhz,
	  g_rx_gain, g_rx_lpf, g_tx_gain, g_tr_retune, (unsigned long)g_tr_settle_us,
	  (double)(g_lfm_bw_hz * 1e-6f), g_dump_ctf);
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
	} else if (!strcmp(argv[0], "set_lfm_bw") && argc >= 2) {
		float bw_mhz = strtof(argv[1], NULL);
		if (bw_mhz >= 1.0f && bw_mhz <= 36.0f) {
			g_lfm_bw_hz = bw_mhz * 1000000.0f;
			init_dsp();
			P("OK bw=%.1f\n", (double)bw_mhz);
		} else {
			P("ERR bw=%.1f\n", (double)bw_mhz);
		}
	} else if (!strcmp(argv[0], "set_dump_ctf") && argc >= 2) {
		g_dump_ctf = atoi(argv[1]) ? 1 : 0;
		P("OK ctf=%d\n", g_dump_ctf);
	} else if (!strcmp(argv[0], "pll_scan") && argc >= 4) {
		int rg = (argc >= 5) ? atoi(argv[4]) : -1;
		cmd_pll_scan((uint32_t)strtoul(argv[1], NULL, 10),
			     (uint32_t)strtoul(argv[2], NULL, 10),
			     (uint32_t)strtoul(argv[3], NULL, 10), rg);
	} else if (!strcmp(argv[0], "ping_run") && argc >= 4) {
		int tg = (argc >= 5) ? atoi(argv[4]) : g_tx_gain;
		cmd_ping_run((uint32_t)strtoul(argv[1], NULL, 10), (uint32_t)strtoul(argv[2], NULL, 10),
			     (uint32_t)strtoul(argv[3], NULL, 10), tg);
	} else if (!strcmp(argv[0], "pong_run") && argc >= 4) {
		uint32_t period_ms = (argc >= 5) ? (uint32_t)strtoul(argv[4], NULL, 10) : 0U;
		uint32_t max_cnt   = (argc >= 6) ? (uint32_t)strtoul(argv[5], NULL, 10) : 0U;
		cmd_pong_run((uint32_t)strtoul(argv[1], NULL, 10), (uint32_t)strtoul(argv[2], NULL, 10),
			     atoi(argv[3]), period_ms, max_cnt);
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
	P("stepped_freq v1 ready rc=%d freq=%lu\n", rc, (unsigned long)g_freq_mhz);
	P("sf> ");
	sdr_console_sync();

	char buf[160];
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
			P("sf> ");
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
	xTaskCreatePinnedToCore(console_task, "sf_cli", 16384, NULL, 5, NULL, 0);
}
