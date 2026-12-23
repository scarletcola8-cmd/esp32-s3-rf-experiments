#include "ota_srv.h"

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#include "esp_event.h"
#include "esp_http_server.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_ota_ops.h"
#include "esp_random.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs.h"
#include "nvs_flash.h"
#include <sdr_os.h>

#define P(...) sdr_console_printf(__VA_ARGS__)

/* ---- Minimal self-contained SHA-256 (FIPS 180-4) so we have zero mbedTLS ABI issues ---- */
typedef struct {
	uint32_t s[8];
	uint64_t bits;
	uint8_t buf[64];
	size_t idx;
} sha256_ctx_t;

static const uint32_t K256[64] = {
	0x428a2f98,0x71374491,0xb5c0fbcf,0xe9b5dba5,0x3956c25b,0x59f111f1,0x923f82a4,0xab1c5ed5,
	0xd807aa98,0x12835b01,0x243185be,0x550c7dc3,0x72be5d74,0x80deb1fe,0x9bdc06a7,0xc19bf174,
	0xe49b69c1,0xefbe4786,0x0fc19dc6,0x240ca1cc,0x2de92c6f,0x4a7484aa,0x5cb0a9dc,0x76f988da,
	0x983e5152,0xa831c66d,0xb00327c8,0xbf597fc7,0xc6e00bf3,0xd5a79147,0x06ca6351,0x14292967,
	0x27b70a85,0x2e1b2138,0x4d2c6dfc,0x53380d13,0x650a7354,0x766a0abb,0x81c2c92e,0x92722c85,
	0xa2bfe8a1,0xa81a664b,0xc24b8b70,0xc76c51a3,0xd192e819,0xd6990624,0xf40e3585,0x106aa070,
	0x19a4c116,0x1e376c08,0x2748774c,0x34b0bcb5,0x391c0cb3,0x4ed8aa4a,0x5b9cca4f,0x682e6ff3,
	0x748f82ee,0x78a5636f,0x84c87814,0x8cc70208,0x90befffa,0xa4506ceb,0xbef9a3f7,0xc67178f2
};

static inline uint32_t rotr32(uint32_t x, uint32_t n) { return (x >> n) | (x << (32 - n)); }

static void sha256_block(sha256_ctx_t *c, const uint8_t b[64])
{
	uint32_t w[64];
	for (int i = 0; i < 16; i++) {
		w[i] = ((uint32_t)b[4*i] << 24) | ((uint32_t)b[4*i+1] << 16) |
		       ((uint32_t)b[4*i+2] << 8) | (uint32_t)b[4*i+3];
	}
	for (int i = 16; i < 64; i++) {
		uint32_t s0 = rotr32(w[i-15], 7) ^ rotr32(w[i-15], 18) ^ (w[i-15] >> 3);
		uint32_t s1 = rotr32(w[i-2], 17) ^ rotr32(w[i-2], 19) ^ (w[i-2] >> 10);
		w[i] = w[i-16] + s0 + w[i-7] + s1;
	}
	uint32_t a=c->s[0], b0=c->s[1], c0=c->s[2], d=c->s[3], e=c->s[4], f=c->s[5], g=c->s[6], h=c->s[7];
	for (int i = 0; i < 64; i++) {
		uint32_t S1 = rotr32(e, 6) ^ rotr32(e, 11) ^ rotr32(e, 25);
		uint32_t ch = (e & f) ^ ((~e) & g);
		uint32_t t1 = h + S1 + ch + K256[i] + w[i];
		uint32_t S0 = rotr32(a, 2) ^ rotr32(a, 13) ^ rotr32(a, 22);
		uint32_t maj = (a & b0) ^ (a & c0) ^ (b0 & c0);
		uint32_t t2 = S0 + maj;
		h = g; g = f; f = e; e = d + t1;
		d = c0; c0 = b0; b0 = a; a = t1 + t2;
	}
	c->s[0]+=a; c->s[1]+=b0; c->s[2]+=c0; c->s[3]+=d;
	c->s[4]+=e; c->s[5]+=f; c->s[6]+=g; c->s[7]+=h;
}

static void sha256_init(sha256_ctx_t *c)
{
	c->s[0]=0x6a09e667; c->s[1]=0xbb67ae85; c->s[2]=0x3c6ef372; c->s[3]=0xa54ff53a;
	c->s[4]=0x510e527f; c->s[5]=0x9b05688c; c->s[6]=0x1f83d9ab; c->s[7]=0x5be0cd19;
	c->bits = 0; c->idx = 0;
}

static void sha256_update(sha256_ctx_t *c, const uint8_t *data, size_t len)
{
	for (size_t i = 0; i < len; i++) {
		c->buf[c->idx++] = data[i];
		if (c->idx == 64) {
			sha256_block(c, c->buf);
			c->bits += 512;
			c->idx = 0;
		}
	}
}

static void sha256_final(sha256_ctx_t *c, uint8_t out[32])
{
	c->bits += (uint64_t)c->idx * 8ULL;
	c->buf[c->idx++] = 0x80;
	if (c->idx > 56) {
		while (c->idx < 64) c->buf[c->idx++] = 0;
		sha256_block(c, c->buf);
		c->idx = 0;
	}
	while (c->idx < 56) c->buf[c->idx++] = 0;
	for (int i = 7; i >= 0; i--) c->buf[c->idx++] = (uint8_t)(c->bits >> (i * 8));
	sha256_block(c, c->buf);
	for (int i = 0; i < 8; i++) {
		out[4*i]   = (uint8_t)(c->s[i] >> 24);
		out[4*i+1] = (uint8_t)(c->s[i] >> 16);
		out[4*i+2] = (uint8_t)(c->s[i] >> 8);
		out[4*i+3] = (uint8_t)(c->s[i]);
	}
}

/* ---- LAN OTA protocol (compatible with WiFi-OTA/push.py & psram/push_stream.py) ---- */
typedef struct { uint8_t key[32]; char data[196]; } ota_cfg_t;
static ota_cfg_t g_cfg;
static httpd_handle_t g_srv;
static esp_netif_t *g_netif;
static bool g_wifi_running;
static char g_nonce[33], g_mac[13];
static int64_t g_deadline;
static bool g_ready;

static void to_hex(const uint8_t *p, int n, char *s)
{
	const char *a = "0123456789abcdef";
	for (int i = 0; i < n; i++) { s[2*i] = a[p[i] >> 4]; s[2*i+1] = a[p[i] & 15]; }
	s[2*n] = 0;
}

static int hex_digit(char c)
{
	return (c >= '0' && c <= '9') ? (c - '0') : ((c >= 'a' && c <= 'f') ? (c - 'a' + 10) : -1);
}

static bool hex_decode(const char *s, size_t nbytes, uint8_t *out)
{
	for (size_t i = 0; i < nbytes; i++) {
		int h = hex_digit(s[2*i]), l = hex_digit(s[2*i+1]);
		if (h < 0 || l < 0) return false;
		out[i] = (uint8_t)((h << 4) | l);
	}
	return true;
}

static bool ct_eq(const uint8_t *a, const uint8_t *b, size_t n)
{
	uint8_t d = 0;
	for (size_t i = 0; i < n; i++) d |= a[i] ^ b[i];
	return d == 0;
}

static void hmac_sha256(const uint8_t *msg, size_t len, uint8_t out[32])
{
	uint8_t ipad[64], opad[64], inner[32];
	for (int i = 0; i < 64; i++) {
		uint8_t b = (i < 32) ? g_cfg.key[i] : 0;
		ipad[i] = b ^ 0x36;
		opad[i] = b ^ 0x5c;
	}
	sha256_ctx_t c;
	sha256_init(&c); sha256_update(&c, ipad, 64); sha256_update(&c, msg, len); sha256_final(&c, inner);
	sha256_init(&c); sha256_update(&c, opad, 64); sha256_update(&c, inner, 32); sha256_final(&c, out);
}

static esp_err_t status_get(httpd_req_t *r)
{
	uint8_t raw[16];
	char reply[120];
	esp_fill_random(raw, sizeof(raw));
	to_hex(raw, sizeof(raw), g_nonce);
	g_deadline = esp_timer_get_time() + 30LL * 1000000LL;
	snprintf(reply, sizeof(reply), "%s %s %s\n", g_mac, OTA_BUILD_TAG, g_nonce);
	return httpd_resp_sendstr(r, reply);
}

static esp_err_t bad_req(httpd_req_t *r, httpd_err_code_t code, const char *why)
{
	httpd_resp_send_err(r, code, why);
	return ESP_FAIL;
}

static void reboot_task(void *unused)
{
	(void)unused;
	vTaskDelay(pdMS_TO_TICKS(800));
	esp_restart();
}

static esp_err_t upload_post(httpd_req_t *r)
{
	char src[33], digest[65], tag[65], msg[150];
	uint8_t proof[32], expect[32], hash[32], actual[32];
	int len = r->content_len;

	if (!g_ready || g_deadline < esp_timer_get_time() ||
	    httpd_req_get_hdr_value_str(r, "X-OTA-Nonce", src, sizeof(src)) != ESP_OK || strlen(src) != 32 || strcmp(src, g_nonce) ||
	    httpd_req_get_hdr_value_str(r, "X-OTA-SHA256", digest, sizeof(digest)) != ESP_OK || strlen(digest) != 64 || !hex_decode(digest, 32, hash) ||
	    httpd_req_get_hdr_value_str(r, "X-OTA-Auth", tag, sizeof(tag)) != ESP_OK || strlen(tag) != 64 || !hex_decode(tag, 32, proof))
		return bad_req(r, HTTPD_403_FORBIDDEN, "invalid request");

	int n = snprintf(msg, sizeof(msg), "esp32-lan-ota-v1:%s:%s:%d:%s", g_mac, src, len, digest);
	if (n < 0 || n >= (int)sizeof(msg)) return bad_req(r, HTTPD_403_FORBIDDEN, "invalid auth");
	hmac_sha256((const uint8_t *)msg, (size_t)n, expect);
	if (!ct_eq(proof, expect, 32)) return bad_req(r, HTTPD_403_FORBIDDEN, "invalid auth");

	g_deadline = 0;
	const esp_partition_t *p = esp_ota_get_next_update_partition(NULL);
	if (!p || len < 1024 || (unsigned)len > p->size || p == esp_ota_get_running_partition())
		return bad_req(r, HTTPD_400_BAD_REQUEST, "invalid image size or partition");

	esp_ota_handle_t h;
	if (esp_ota_begin(p, OTA_WITH_SEQUENTIAL_WRITES, &h) != ESP_OK)
		return bad_req(r, HTTPD_500_INTERNAL_SERVER_ERROR, "OTA begin failed");

	sha256_ctx_t ctx;
	sha256_init(&ctx);
	uint8_t *buf = malloc(4096);
	bool ok = (buf != NULL);
	int left = len;
	int64_t ends = esp_timer_get_time() + 90LL * 1000000LL;
	while (ok && left > 0 && esp_timer_get_time() < ends) {
		int k = httpd_req_recv(r, (char *)buf, left > 4096 ? 4096 : left);
		if (k <= 0) { ok = false; break; }
		if (left == len && buf[0] != 0xe9) { ok = false; break; }
		sha256_update(&ctx, buf, (size_t)k);
		ok = (esp_ota_write(h, buf, (size_t)k) == ESP_OK);
		left -= k;
	}
	free(buf);
	sha256_final(&ctx, actual);
	ok = ok && (left == 0) && ct_eq(hash, actual, 32);
	if (!ok) {
		esp_ota_abort(h);
		return bad_req(r, HTTPD_400_BAD_REQUEST, "incomplete, corrupt or timed-out image");
	}
	if (esp_ota_end(h) != ESP_OK)
		return bad_req(r, HTTPD_400_BAD_REQUEST, "firmware failed validation");
	if (esp_ota_set_boot_partition(p) != ESP_OK)
		return bad_req(r, HTTPD_500_INTERNAL_SERVER_ERROR, "boot selection failed");

	g_ready = false;
	httpd_resp_sendstr(r, "verified; rebooting\n");
	if (xTaskCreate(reboot_task, "ota_reboot", 2048, NULL, 2, NULL) != pdPASS) esp_restart();
	return ESP_OK;
}

static void on_ip_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
	(void)arg; (void)base; (void)id;
	ip_event_got_ip_t *ev = (ip_event_got_ip_t *)data;
	P("OTA_READY," IPSTR ",3232\n", IP2STR(&ev->ip_info.ip));
}

static void on_wifi_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
	(void)arg; (void)base; (void)data;
	if (id == WIFI_EVENT_STA_START || id == WIFI_EVENT_STA_DISCONNECTED) {
		if (g_wifi_running) esp_wifi_connect();
	}
}

bool vlbi_ota_start(void)
{
	esp_err_t e = nvs_flash_init();
	if (e == ESP_ERR_NVS_NO_FREE_PAGES || e == ESP_ERR_NVS_NEW_VERSION_FOUND) {
		return false;
	}
	if (e != ESP_OK) return false;

	nvs_handle_t h;
	if (nvs_open("lan_ota", NVS_READONLY, &h) != ESP_OK) return false;
	size_t n = sizeof(g_cfg);
	e = nvs_get_blob(h, "profile", &g_cfg, &n);
	nvs_close(h);
	if (e != ESP_OK || n != sizeof(g_cfg) || !memchr(g_cfg.data, 0, sizeof(g_cfg.data)) || !g_cfg.data[0])
		return false;

	const char *sp = strchr(g_cfg.data, ' ');
	if (!sp) return false;
	size_t sn = (size_t)(sp - g_cfg.data);
	size_t pn = strlen(sp + 1);
	if (sn < 2 || sn > 64 || (sn & 1) || pn < 16 || pn > 126 || (pn & 1)) return false;

	wifi_config_t wcfg;
	memset(&wcfg, 0, sizeof(wcfg));
	if (!hex_decode(g_cfg.data, sn / 2, wcfg.sta.ssid)) return false;
	if (!hex_decode(sp + 1, pn / 2, wcfg.sta.password)) return false;
	wcfg.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;

	uint8_t id[6];
	if (esp_read_mac(id, ESP_MAC_WIFI_STA) != ESP_OK) return false;
	to_hex(id, 6, g_mac);

	esp_netif_init();
	esp_event_loop_create_default();
	g_netif = esp_netif_create_default_wifi_sta();

	wifi_init_config_t icfg = WIFI_INIT_CONFIG_DEFAULT();
	if (esp_wifi_init(&icfg) != ESP_OK) return false;

	esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &on_wifi_event, NULL);
	esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &on_ip_event, NULL);

	g_wifi_running = true;
	esp_wifi_set_mode(WIFI_MODE_STA);
	esp_wifi_set_config(WIFI_IF_STA, &wcfg);
	esp_wifi_start();

	httpd_config_t hc = HTTPD_DEFAULT_CONFIG();
	hc.server_port = 3232;
	hc.stack_size = 8192;
	hc.max_open_sockets = 2;
	hc.lru_purge_enable = true;
	if (httpd_start(&g_srv, &hc) == ESP_OK) {
		httpd_uri_t a = { .uri = "/ota/status", .method = HTTP_GET, .handler = status_get };
		httpd_uri_t b = { .uri = "/ota/app", .method = HTTP_POST, .handler = upload_post };
		httpd_register_uri_handler(g_srv, &a);
		httpd_register_uri_handler(g_srv, &b);
		g_ready = true;
	}
	return true;
}

void vlbi_ota_stop(void)
{
	if (!g_wifi_running) return;
	g_wifi_running = false;
	g_ready = false;
	if (g_srv) {
		httpd_stop(g_srv);
		g_srv = NULL;
	}
	esp_wifi_disconnect();
	esp_wifi_stop();
	esp_wifi_deinit();
	vTaskDelay(pdMS_TO_TICKS(50));
}

bool vlbi_ota_is_running(void)
{
	return g_wifi_running;
}
