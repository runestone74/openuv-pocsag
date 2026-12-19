/* OpenUV POCSAG: ITU-R M.584-2 POCSAG protocol engine (RX & TX). */
#include <stddef.h>
void *memcpy(void *to, const void *from, size_t n);
void *memset(void *to, int v, size_t n);
#include "pocsag.h"

#define BCH_POLY 0x769u /* x^10 + x^9 + x^8 + x^6 + x^5 + x^3 + 1 */

static const char NUM_TABLE[16] = {
	'0', '1', '2', '3', '4', '5', '6', '7',
	'8', '9', 'R', 'U', ' ', '-', ']', '['
};

static uint8_t bitrev4(uint8_t v)
{
	v &= 0x0Fu;
	return (uint8_t)(((v & 1u) << 3) | ((v & 2u) << 1) | ((v & 4u) >> 1) | ((v & 8u) >> 3));
}

uint16_t pocsag_reg72(uint8_t baud)
{
	if (baud == POCSAG_BAUD_512)
		return 0x14A6u; /* 5286 = round(512 * 10.32444) */
	if (baud == POCSAG_BAUD_2400)
		return 0x60CBu; /* 24779 = round(2400 * 10.32444) */
	return 0x3065u;         /* 12389 = round(1200 * 10.32444) */
}

uint16_t pocsag_baud_bps(uint8_t baud)
{
	if (baud == POCSAG_BAUD_512)
		return 512u;
	if (baud == POCSAG_BAUD_2400)
		return 2400u;
	return 1200u;
}

bool pocsag_even_parity(uint32_t cw)
{
	cw ^= cw >> 16;
	cw ^= cw >> 8;
	cw ^= cw >> 4;
	cw ^= cw >> 2;
	cw ^= cw >> 1;
	return (cw & 1u) == 0u;
}

uint16_t pocsag_bch_syndrome(uint32_t cw)
{
	uint32_t reg = cw >> 1; /* 31-bit BCH word in bits 30..0 */

	for (int i = 20; i >= 0; i--) {
		if (reg & (1u << (i + 10)))
			reg ^= ((uint32_t)BCH_POLY << i);
	}
	return (uint16_t)(reg & 0x3FFu);
}

uint32_t pocsag_bch_encode(uint32_t data21)
{
	uint32_t cw = (data21 & 0x1FFFFFu) << 11;
	uint16_t rem = pocsag_bch_syndrome(cw);

	cw |= ((uint32_t)rem << 1);
	if (!pocsag_even_parity(cw))
		cw |= 1u;
	return cw;
}

int pocsag_bch_correct(uint32_t *cw)
{
	uint32_t w = *cw;
	uint16_t syn = pocsag_bch_syndrome(w);
	bool par_ok = pocsag_even_parity(w);

	if (syn == 0u && par_ok)
		return 0;

	/* 1-bit error check (bits 0..31, including parity bit 0) */
	if (!par_ok) {
		if (syn == 0u) {
			*cw = w ^ 1u;
			return 1;
		}
		for (unsigned i = 1u; i < 32u; i++) {
			uint32_t cand = w ^ (1u << i);
			if (pocsag_bch_syndrome(cand) == 0u) {
				*cw = cand;
				return 1;
			}
		}
	}

	/* 2-bit error check: parity is even when 2 bits flipped */
	if (par_ok && syn != 0u) {
		for (unsigned i = 0u; i < 31u; i++) {
			uint32_t wi = w ^ (1u << i);
			for (unsigned j = i + 1u; j < 32u; j++) {
				uint32_t cand = wi ^ (1u << j);
				if (pocsag_bch_syndrome(cand) == 0u) {
					*cw = cand;
					return 2;
				}
			}
		}
	}
	return -1;
}

uint32_t pocsag_encode_addr(uint32_t ric, uint8_t func)
{
	uint32_t data21 = (((ric >> 3) & 0x3FFFFu) << 2) | (func & 3u);
	return pocsag_bch_encode(data21);
}

bool pocsag_is_addr(uint32_t cw)
{
	return (cw & 0x80000000u) == 0u && cw != POCSAG_IDLE && cw != POCSAG_SYNC;
}

bool pocsag_is_msg(uint32_t cw)
{
	return (cw & 0x80000000u) != 0u;
}

uint32_t pocsag_addr_ric(uint32_t cw, uint8_t frame)
{
	return (((cw >> 13) & 0x3FFFFu) << 3) | (uint32_t)(frame & 7u);
}

uint8_t pocsag_addr_func(uint32_t cw)
{
	return (uint8_t)((cw >> 11) & 3u);
}

static uint8_t char_to_bcd(char c)
{
	if (c >= '0' && c <= '9')
		return (uint8_t)(c - '0');
	if (c == 'R' || c == 'r' || c == '*')
		return 0xAu;
	if (c == 'U' || c == 'u')
		return 0xBu;
	if (c == ' ')
		return 0xCu;
	if (c == '-')
		return 0xDu;
	if (c == ']')
		return 0xEu;
	if (c == '[')
		return 0xFu;
	return 0xCu; /* space */
}

uint8_t pocsag_encode_batch(uint32_t batch[POCSAG_BATCH_WORDS], uint32_t ric, uint8_t func,
                            uint8_t type, const char *text)
{
	uint8_t slot = (uint8_t)((ric & 7u) * 2u);

	for (uint8_t i = 0; i < POCSAG_BATCH_WORDS; i++)
		batch[i] = POCSAG_IDLE;

	batch[slot++] = pocsag_encode_addr(ric, func);

	if (type == POCSAG_TYPE_TONE || !text || !text[0])
		return slot;

	if (type == POCSAG_TYPE_NUM) {
		const char *p = text;
		while (*p && slot < POCSAG_BATCH_WORDS) {
			uint32_t payload = 0;
			for (int n = 0; n < 5; n++) {
				uint8_t bcd = *p ? char_to_bcd(*p++) : 0xCu;
				uint8_t wire = bitrev4(bcd);
				payload = (payload << 4) | wire;
			}
			batch[slot++] = pocsag_bch_encode((1u << 20) | payload);
		}
		return slot;
	}

	/* POCSAG_TYPE_ALPHA: 7-bit ASCII LSB-first across 20-bit payloads */
	uint32_t payload = 0;
	uint8_t bit_count = 0;
	const char *p = text;

	while (*p && slot < POCSAG_BATCH_WORDS) {
		uint8_t ch = (uint8_t)(*p++) & 0x7Fu;
		for (int b = 0; b < 7; b++) {
			payload = (payload << 1) | ((ch >> b) & 1u);
			bit_count++;
			if (bit_count == 20u) {
				batch[slot++] = pocsag_bch_encode((1u << 20) | payload);
				payload = 0;
				bit_count = 0;
				if (slot >= POCSAG_BATCH_WORDS)
					break;
			}
		}
	}
	if (bit_count > 0 && slot < POCSAG_BATCH_WORDS) {
		payload <<= (20u - bit_count);
		batch[slot++] = pocsag_bch_encode((1u << 20) | payload);
	}
	return slot;
}

static uint16_t pack_u16_le(uint8_t b0, uint8_t b1, uint16_t xor_mask)
{
	return (uint16_t)((((uint16_t)b1 << 8) | b0) ^ xor_mask);
}

void pocsag_pack_tx_words(uint16_t out[POCSAG_TX_FIFO_WORDS],
                          const uint32_t batch[POCSAG_BATCH_WORDS], uint8_t pol)
{
	/* BK4819 2-FSK TX maps 1 -> +dev, 0 -> -dev; ITU-R M.584-2 NORM maps 0 -> +4.5 kHz, 1 -> -4.5 kHz. */
	uint16_t inv = (pol == POCSAG_POL_NORM) ? 0xFFFFu : 0x0000u;
	uint8_t k = 0;

	/* 28 words (56 bytes = 448 bits) of alternating preamble (after 16 B hw preamble + 4 B hw sync = 608 bits) */
	for (uint8_t i = 0; i < POCSAG_TX_PRE_WORDS; i++)
		out[k++] = (uint16_t)(0xAAAAu ^ inv);

	/* 32-bit Frame Sync 0x7CD215D8 */
	out[k++] = pack_u16_le((uint8_t)(POCSAG_SYNC >> 24), (uint8_t)(POCSAG_SYNC >> 16), inv);
	out[k++] = pack_u16_le((uint8_t)(POCSAG_SYNC >> 8),  (uint8_t)(POCSAG_SYNC),       inv);

	/* 16 codewords = 32 16-bit FIFO words */
	for (uint8_t i = 0; i < POCSAG_BATCH_WORDS; i++) {
		uint32_t cw = batch[i];
		out[k++] = pack_u16_le((uint8_t)(cw >> 24), (uint8_t)(cw >> 16), inv);
		out[k++] = pack_u16_le((uint8_t)(cw >> 8),  (uint8_t)(cw),       inv);
	}
}

static uint32_t unpack_cw_lohi(uint16_t w0, uint16_t w1)
{
	return ((uint32_t)(w0 & 0xFFu) << 24) |
	       ((uint32_t)(w0 >> 8)    << 16) |
	       ((uint32_t)(w1 & 0xFFu) << 8)  |
	       ((uint32_t)(w1 >> 8));
}

static uint32_t unpack_cw_hilo(uint16_t w0, uint16_t w1)
{
	return ((uint32_t)w0 << 16) | (uint32_t)w1;
}

static uint8_t count_valid_bch(const uint32_t batch[POCSAG_BATCH_WORDS])
{
	uint8_t ok = 0;
	for (uint8_t i = 0; i < POCSAG_BATCH_WORDS; i++) {
		if (pocsag_bch_syndrome(batch[i]) == 0u && pocsag_even_parity(batch[i]))
			ok++;
	}
	return ok;
}

void pocsag_unpack_rx_words(uint32_t batch[POCSAG_BATCH_WORDS],
                            const uint16_t raw[POCSAG_BATCH_WORDS * 2u], uint8_t pol)
{
	uint16_t inv = (pol == POCSAG_POL_INV) ? 0xFFFFu : 0x0000u;
	uint32_t alt[POCSAG_BATCH_WORDS];

	for (uint8_t i = 0; i < POCSAG_BATCH_WORDS; i++) {
		uint16_t w0 = (uint16_t)(raw[i * 2u]      ^ inv);
		uint16_t w1 = (uint16_t)(raw[i * 2u + 1u] ^ inv);
		batch[i] = unpack_cw_lohi(w0, w1);
		alt[i]   = unpack_cw_hilo(w0, w1);
	}
	if (count_valid_bch(alt) > count_valid_bch(batch)) {
		for (uint8_t i = 0; i < POCSAG_BATCH_WORDS; i++)
			batch[i] = alt[i];
	}
}

static uint8_t popcnt32(uint32_t v)
{
	uint8_t c = 0;
	while (v) {
		v &= v - 1u;
		c++;
	}
	return c;
}

bool pocsag_sync_match(uint16_t w0, uint16_t w1, uint8_t pol)
{
	uint16_t inv = (pol == POCSAG_POL_INV) ? 0xFFFFu : 0x0000u;
	uint16_t a = (uint16_t)(w0 ^ inv);
	uint16_t b = (uint16_t)(w1 ^ inv);

	return popcnt32(unpack_cw_lohi(a, b) ^ POCSAG_SYNC) <= 2u ||
	       popcnt32(unpack_cw_hilo(a, b) ^ POCSAG_SYNC) <= 2u;
}

void pocsag_decode_num(const uint32_t *msg_cw, uint8_t n_words, char *out, uint8_t max_len)
{
	uint8_t pos = 0;

	if (!max_len)
		return;
	for (uint8_t i = 0; i < n_words && pos + 1u < max_len; i++) {
		uint32_t payload = (msg_cw[i] >> 11) & 0xFFFFFu;
		for (int n = 4; n >= 0 && pos + 1u < max_len; n--) {
			uint8_t wire = (uint8_t)((payload >> (n * 4)) & 0x0Fu);
			uint8_t bcd = bitrev4(wire);
			out[pos++] = NUM_TABLE[bcd];
		}
	}
	while (pos > 0 && out[pos - 1u] == ' ')
		pos--;
	out[pos] = '\0';
}

void pocsag_decode_alpha(const uint32_t *msg_cw, uint8_t n_words, char *out, uint8_t max_len)
{
	uint8_t pos = 0;
	uint8_t ch = 0;
	uint8_t bit_idx = 0;

	if (!max_len)
		return;
	for (uint8_t i = 0; i < n_words && pos + 1u < max_len; i++) {
		uint32_t payload = (msg_cw[i] >> 11) & 0xFFFFFu;
		for (int b = 19; b >= 0 && pos + 1u < max_len; b--) {
			if (payload & (1u << b))
				ch |= (uint8_t)(1u << bit_idx);
			bit_idx++;
			if (bit_idx == 7u) {
				if (ch == 0u || ch == 0x04u) {
					out[pos] = '\0';
					return;
				}
				if (ch == '\r' || ch == '\n' || ch == '\t')
					out[pos++] = ' ';
				else if (ch >= 0x20u && ch <= 0x7Eu)
					out[pos++] = (char)ch;
				ch = 0;
				bit_idx = 0;
			}
		}
	}
	while (pos > 0 && out[pos - 1u] == ' ')
		pos--;
	out[pos] = '\0';
}

static uint8_t guess_msg_type(const PocsagMsg_t *m)
{
	if (m->n_words == 0u)
		return POCSAG_TYPE_TONE;
	if (m->func == 0u)
		return POCSAG_TYPE_NUM;
	if (m->func == 3u)
		return POCSAG_TYPE_ALPHA;

	/* For func 1 or 2, check if alpha decoding yields printable text */
	char buf[32];
	pocsag_decode_alpha(m->msg_cw, m->n_words, buf, sizeof buf);
	uint8_t len = 0;
	while (buf[len])
		len++;
	return len >= 2u ? POCSAG_TYPE_ALPHA : POCSAG_TYPE_NUM;
}

void pocsag_rx_init(PocsagRx_t *rx)
{
	rx->in_msg = false;
	rx->cur.n_words = 0;
	rx->cur.bch_fixed = 0;
}

void pocsag_rx_flush(PocsagRx_t *rx, void (*emit)(const PocsagMsg_t *msg, void *ctx), void *ctx)
{
	if (!rx->in_msg)
		return;
	rx->cur.type = guess_msg_type(&rx->cur);
	if (emit)
		emit(&rx->cur, ctx);
	rx->in_msg = false;
	rx->cur.n_words = 0;
}

void pocsag_rx_batch(PocsagRx_t *rx, const uint32_t batch[POCSAG_BATCH_WORDS],
                     uint32_t freq, uint8_t baud, uint8_t pol,
                     void (*emit)(const PocsagMsg_t *msg, void *ctx), void *ctx)
{
	for (uint8_t slot = 0; slot < POCSAG_BATCH_WORDS; slot++) {
		uint32_t cw = batch[slot];
		int fixed = pocsag_bch_correct(&cw);

		if (fixed < 0) {
			/* Uncorrectable codeword ends any active message cleanly */
			pocsag_rx_flush(rx, emit, ctx);
			continue;
		}
		if (cw == POCSAG_IDLE || cw == POCSAG_SYNC) {
			pocsag_rx_flush(rx, emit, ctx);
			continue;
		}
		if (pocsag_is_addr(cw)) {
			pocsag_rx_flush(rx, emit, ctx);
			rx->in_msg = true;
			rx->cur.ric = pocsag_addr_ric(cw, (uint8_t)(slot >> 1));
			rx->cur.func = pocsag_addr_func(cw);
			rx->cur.freq = freq;
			rx->cur.baud = baud;
			rx->cur.pol = pol;
			rx->cur.addr_cw = cw;
			rx->cur.n_words = 0;
			rx->cur.bch_fixed = (uint8_t)fixed;
		} else if (pocsag_is_msg(cw) && rx->in_msg) {
			if (rx->cur.n_words < POCSAG_MAX_MSG_CW)
				rx->cur.msg_cw[rx->cur.n_words++] = cw;
			if (rx->cur.bch_fixed + (uint8_t)fixed <= 255u)
				rx->cur.bch_fixed = (uint8_t)(rx->cur.bch_fixed + (uint8_t)fixed);
		}
	}
}

uint8_t pocsag_raw_batch(uint32_t batch[POCSAG_BATCH_WORDS], uint32_t ric, uint32_t addr_cw,
                         const uint32_t *msg_cw, uint8_t n)
{
	uint8_t slot = (uint8_t)((ric & 7u) * 2u);

	for (uint8_t i = 0; i < POCSAG_BATCH_WORDS; i++)
		batch[i] = POCSAG_IDLE;
	batch[slot++] = addr_cw;
	for (uint8_t i = 0; i < n && slot < POCSAG_BATCH_WORDS; i++)
		batch[slot++] = msg_cw[i];
	return slot;
}

bool pocsag_clone_matches(const PocsagMsg_t *m, const char *text)
{
	uint32_t enc[POCSAG_BATCH_WORDS], raw[POCSAG_BATCH_WORDS];
	uint8_t ne = pocsag_encode_batch(enc, m->ric, m->func, m->type, text);
	uint8_t nr = pocsag_raw_batch(raw, m->ric, m->addr_cw, m->msg_cw, m->n_words);

	if (ne != nr)
		return false;
	for (uint8_t i = 0; i < POCSAG_BATCH_WORDS; i++)
		if (enc[i] != raw[i])
			return false;
	return true;
}

bool pocsag_msg_same(const PocsagMsg_t *a, const PocsagMsg_t *b)
{
	if (a->ric != b->ric || a->func != b->func || a->type != b->type || a->n_words != b->n_words)
		return false;
	for (uint8_t i = 0; i < a->n_words; i++)
		if (a->msg_cw[i] != b->msg_cw[i])
			return false;
	return true;
}

int pocsag_log_put(PocsagMsg_t *log, uint8_t *n, uint8_t max, const PocsagMsg_t *m,
                   uint32_t now_ms, bool *is_dup)
{
	int old = -1;
	uint8_t i, cnt = 1, from;
	bool dup = false;

	for (i = 0; i < *n; i++) {
		if (log[i].ric == m->ric) {
			old = (int)i;
			if (pocsag_msg_same(&log[i], m) && (uint32_t)(now_ms - log[i].rx_ms) <= POCSAG_DEDUP_MS) {
				dup = true;
				cnt = log[i].count;
			} else {
				cnt = (uint8_t)(log[i].count < 255u ? log[i].count + 1u : 255u);
			}
			break;
		}
	}
	if (old < 0) {
		if (*n < max)
			(*n)++;
		from = (uint8_t)(*n - 1u);
	} else {
		from = (uint8_t)old;
	}
	for (i = from; i > 0u; i--)
		memcpy(&log[i], &log[i - 1u], sizeof *log);
	log[0] = *m;
	log[0].rx_ms = now_ms;
	log[0].count = cnt;
	if (is_dup)
		*is_dup = dup;
	return old;
}
