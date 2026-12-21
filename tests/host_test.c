/* Comprehensive host-side unit tests for OpenUV POCSAG engine & store. */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "pocsag.h"
#include "store.h"

static int g_pass = 0;
#define CHECK(cond) do { 	if (!(cond)) { 		fprintf(stderr, "FAIL at %s:%d: %s\n", __FILE__, __LINE__, #cond); 		return 1; 	} 	g_pass++; } while (0)

typedef struct {
	PocsagMsg_t msgs[8];
	int count;
} Capture;

static void on_msg(const PocsagMsg_t *m, void *ctx)
{
	Capture *c = (Capture *)ctx;
	if (c->count < 8)
		c->msgs[c->count++] = *m;
}

static int test_bch(void)
{
	/* ITU-R M.584-2 standard IDLE and SYNC codewords */
	CHECK(pocsag_bch_syndrome(POCSAG_IDLE) == 0u);
	CHECK(pocsag_even_parity(POCSAG_IDLE));
	CHECK(pocsag_bch_encode(POCSAG_IDLE >> 11) == POCSAG_IDLE);

	CHECK(pocsag_bch_syndrome(POCSAG_SYNC) == 0u);
	CHECK(pocsag_even_parity(POCSAG_SYNC));
	CHECK(pocsag_bch_encode(POCSAG_SYNC >> 11) == POCSAG_SYNC);

	/* 1-bit error correction across all 32 bit positions */
	uint32_t orig = pocsag_encode_addr(1234567u, 3u);
	CHECK(pocsag_bch_syndrome(orig) == 0u);
	CHECK(pocsag_even_parity(orig));
	for (unsigned bit = 0; bit < 32u; bit++) {
		uint32_t w = orig ^ (1u << bit);
		int rc = pocsag_bch_correct(&w);
		CHECK(rc == 1);
		CHECK(w == orig);
	}

	/* 2-bit error correction on representative bit pairs */
	static const unsigned pairs[][2] = {
		{0, 1}, {1, 2}, {2, 31}, {5, 19}, {10, 20}, {15, 28}, {0, 31}, {7, 24}
	};
	for (unsigned i = 0; i < sizeof pairs / sizeof pairs[0]; i++) {
		uint32_t w = orig ^ (1u << pairs[i][0]) ^ (1u << pairs[i][1]);
		int rc = pocsag_bch_correct(&w);
		CHECK(rc == 2);
		CHECK(w == orig);
	}

	/* Baud rate BK4819 REG_72 values */
	CHECK(pocsag_reg72(POCSAG_BAUD_512)  == 0x14A6u);
	CHECK(pocsag_reg72(POCSAG_BAUD_1200) == 0x3065u);
	CHECK(pocsag_reg72(POCSAG_BAUD_2400) == 0x60CBu);
	return 0;
}

static int test_address(void)
{
	static const uint32_t rics[] = { 0u, 1u, 7u, 8u, 12345u, 1234567u, 2097151u };
	for (unsigned i = 0; i < sizeof rics / sizeof rics[0]; i++) {
		for (uint8_t fn = 0; fn < 4u; fn++) {
			uint32_t cw = pocsag_encode_addr(rics[i], fn);
			CHECK(pocsag_is_addr(cw));
			CHECK(!pocsag_is_msg(cw));
			CHECK(pocsag_addr_ric(cw, (uint8_t)(rics[i] & 7u)) == rics[i]);
			CHECK(pocsag_addr_func(cw) == fn);
		}
	}
	return 0;
}

static int test_numeric_and_alpha(void)
{
	uint32_t batch[POCSAG_BATCH_WORDS];
	char out[POCSAG_MAX_TEXT];

	/* Motorola Bravo Express numeric strings */
	static const char *num_cases[] = {
		"0123456789", "007-42", "12345", "U 99-01 [5]", "555-1234"
	};
	for (unsigned i = 0; i < sizeof num_cases / sizeof num_cases[0]; i++) {
		uint32_t ric = 1000000u + i;
		uint8_t used = pocsag_encode_batch(batch, ric, 0u, POCSAG_TYPE_NUM, num_cases[i]);
		uint8_t slot = (uint8_t)((ric & 7u) * 2u);
		CHECK(used > slot + 1u);
		CHECK(pocsag_addr_ric(batch[slot], (uint8_t)(ric & 7u)) == ric);
		pocsag_decode_num(&batch[slot + 1u], (uint8_t)(used - slot - 1u), out, sizeof out);
		CHECK(strcmp(out, num_cases[i]) == 0);
	}

	/* Alphanumeric 7-bit ASCII across multiple 20-bit codeword boundaries */
	static const char *alpha_cases[] = {
		"A", "TEST N0CALL", "HELLO POCSAG 123!", "0123456789ABCDEFGHIJKLMN"
	};
	for (unsigned i = 0; i < sizeof alpha_cases / sizeof alpha_cases[0]; i++) {
		uint32_t ric = 200000u; /* frame 0 -> 15 message codewords available */
		uint8_t used = pocsag_encode_batch(batch, ric, 3u, POCSAG_TYPE_ALPHA, alpha_cases[i]);
		CHECK(used > 1u && used <= POCSAG_BATCH_WORDS);
		pocsag_decode_alpha(&batch[1], (uint8_t)(used - 1u), out, sizeof out);
		CHECK(strcmp(out, alpha_cases[i]) == 0);
	}
	return 0;
}

static int test_tx_rx_loopback(void)
{
	uint32_t tx_batch[POCSAG_BATCH_WORDS];
	uint16_t fifo[POCSAG_TX_FIFO_WORDS];
	uint32_t rx_batch[POCSAG_BATCH_WORDS];
	char decoded[POCSAG_MAX_TEXT];

	for (uint8_t pol = 0; pol <= 1u; pol++) {
		/* Numeric loopback with 1-bit & 2-bit RF bit flips injected */
		pocsag_encode_batch(tx_batch, 1234566u, 0u, POCSAG_TYPE_NUM, "007-42");
		pocsag_pack_tx_words(fifo, tx_batch, pol);

		/* Verify preamble + sync inside packed TX FIFO (BK4819 TX is inverted vs POCSAG NORM) */
		uint16_t tx_inv = (pol == POCSAG_POL_NORM) ? 0xFFFFu : 0x0000u;
		CHECK(fifo[0] == (uint16_t)(0xAAAAu ^ tx_inv));
		CHECK(fifo[POCSAG_TX_PRE_WORDS - 1u] == (uint16_t)(0xAAAAu ^ tx_inv));
		CHECK(fifo[POCSAG_TX_PRE_WORDS]     == (uint16_t)(0xD27Cu ^ tx_inv)); /* lo-byte first of 0x7CD2 */
		CHECK(fifo[POCSAG_TX_PRE_WORDS + 1u] == (uint16_t)(0xD815u ^ tx_inv)); /* lo-byte first of 0x15D8 */

		/* Simulate RF channel (BK4819 TX -> air -> BK4819 RX flips bit polarity once) */
		uint16_t raw_rx[POCSAG_BATCH_WORDS * 2u];
		for (unsigned k = 0; k < POCSAG_BATCH_WORDS * 2u; k++)
			raw_rx[k] = (uint16_t)(fifo[POCSAG_TX_PRE_WORDS + 2u + k] ^ 0xFFFFu);

		/* Verify inter-batch sync matcher on exact, 1-bit, 2-bit error, and reject 3-bit error */
		uint16_t s0 = (uint16_t)(fifo[POCSAG_TX_PRE_WORDS]     ^ 0xFFFFu);
		uint16_t s1 = (uint16_t)(fifo[POCSAG_TX_PRE_WORDS + 1u] ^ 0xFFFFu);
		CHECK(pocsag_sync_match(s0, s1, pol));
		CHECK(pocsag_sync_match((uint16_t)(s0 ^ 0x0004u), s1, pol));
		CHECK(pocsag_sync_match((uint16_t)(s0 ^ 0x0004u), (uint16_t)(s1 ^ 0x0800u), pol));
		CHECK(!pocsag_sync_match((uint16_t)(s0 ^ 0x0007u), s1, pol));
		CHECK(!pocsag_sync_match(0x0000u, 0x0000u, pol));

		pocsag_unpack_rx_words(rx_batch, raw_rx, pol);
		/* Inject 1-bit error in address word (slot 14) and 2-bit error in msg word (slot 15) */
		rx_batch[12] ^= (1u << 17);
		rx_batch[13] ^= (1u << 3) | (1u << 22);

		PocsagRx_t rx;
		Capture cap = {0};
		pocsag_rx_init(&rx);
		pocsag_rx_batch(&rx, rx_batch, 43998750u, POCSAG_BAUD_1200, pol, on_msg, &cap);
		pocsag_rx_flush(&rx, on_msg, &cap);

		CHECK(cap.count == 1);
		CHECK(cap.msgs[0].ric == 1234566u);
		CHECK(cap.msgs[0].func == 0u);
		CHECK(cap.msgs[0].freq == 43998750u);
		CHECK(cap.msgs[0].pol == pol);
		CHECK(cap.msgs[0].bch_fixed == 3u);
		pocsag_decode_num(cap.msgs[0].msg_cw, cap.msgs[0].n_words, decoded, sizeof decoded);
		CHECK(strcmp(decoded, "007-42") == 0);
	}

	/* Tone-only loopback */
	pocsag_encode_batch(tx_batch, 500003u, 1u, POCSAG_TYPE_TONE, "");
	PocsagRx_t rx;
	Capture cap = {0};
	pocsag_rx_init(&rx);
	pocsag_rx_batch(&rx, tx_batch, 16980000u, POCSAG_BAUD_512, POCSAG_POL_NORM, on_msg, &cap);
	pocsag_rx_flush(&rx, on_msg, &cap);
	CHECK(cap.count == 1);
	CHECK(cap.msgs[0].ric == 500003u);
	CHECK(cap.msgs[0].type == POCSAG_TYPE_TONE);
	CHECK(cap.msgs[0].n_words == 0u);

	/* Multi-batch message spanning batch 1 (slot 14..15) -> batch 2 (slot 0..2) */
	uint32_t b1[POCSAG_BATCH_WORDS], b2[POCSAG_BATCH_WORDS];
	uint32_t full[POCSAG_BATCH_WORDS];
	uint8_t used = pocsag_encode_batch(full, 1000000u, 3u, POCSAG_TYPE_ALPHA, "MULTI BATCH TEST!");
	CHECK(used >= 5u);
	for (int i = 0; i < 16; i++) { b1[i] = POCSAG_IDLE; b2[i] = POCSAG_IDLE; }
	b1[14] = pocsag_encode_addr(1000007u, 3u); /* frame 7 */
	b1[15] = full[1];
	for (uint8_t k = 2u; k < used; k++)
		b2[k - 2u] = full[k];

	memset(&cap, 0, sizeof cap);
	pocsag_rx_init(&rx);
	pocsag_rx_batch(&rx, b1, 16980000u, POCSAG_BAUD_1200, POCSAG_POL_NORM, on_msg, &cap);
	CHECK(cap.count == 0); /* still accumulating across batch boundary */
	pocsag_rx_batch(&rx, b2, 16980000u, POCSAG_BAUD_1200, POCSAG_POL_NORM, on_msg, &cap);
	CHECK(cap.count == 1);
	CHECK(cap.msgs[0].ric == 1000007u);
	pocsag_decode_alpha(cap.msgs[0].msg_cw, cap.msgs[0].n_words, decoded, sizeof decoded);
	CHECK(strcmp(decoded, "MULTI BATCH TEST!") == 0);
	return 0;
}

static int test_store_and_filter(void)
{
	PocsagStore_t st, st2;
	uint8_t blob[POCSAG_STORE_BYTES];

	pocsag_store_defaults(&st);
	CHECK(st.tx_power == POCSAG_PWR_BENCH); /* lowest power by default! */
	CHECK(st.filter_mode == 0u);
	CHECK(pocsag_preset_freq(POCSAG_PRESET_VFO) == 0u);
	CHECK(pocsag_preset_freq(POCSAG_PRESET_SE1) == 16980000u);
	CHECK(pocsag_preset_freq(POCSAG_PRESET_SE2) == 16143750u);
	CHECK(pocsag_preset_freq(POCSAG_PRESET_DAP) == 43998750u);

	/* ALL mode passes everything */
	CHECK(pocsag_filter_match(&st, 999999u));

	/* Add 3 favorites: 2 with filter ON, 1 with filter OFF */
	CHECK(pocsag_fav_add_or_update(&st, 1111111u, 16980000u, 0, POCSAG_BAUD_1200, 0, POCSAG_TYPE_NUM, true) == 0);
	CHECK(pocsag_fav_add_or_update(&st, 1222222u, 43998750u, 3, POCSAG_BAUD_1200, 0, POCSAG_TYPE_ALPHA, true) == 1);
	CHECK(pocsag_fav_add_or_update(&st, 1333333u, 16143750u, 0, POCSAG_BAUD_512,  1, POCSAG_TYPE_NUM, false) == 2);
	CHECK(pocsag_fav_count(&st) == 3u);
	CHECK(pocsag_fav_active_filters(&st) == 2u);

	/* Enable FILTER mode */
	st.filter_mode = 1u;
	CHECK(pocsag_filter_match(&st, 1111111u));
	CHECK(pocsag_filter_match(&st, 1222222u));
	CHECK(!pocsag_filter_match(&st, 1333333u)); /* favorite, but filter OFF */
	CHECK(!pocsag_filter_match(&st, 1444444u)); /* unknown RIC */

	/* Toggle filter on fav 2 -> now matches */
	CHECK(pocsag_fav_toggle_filter(&st, 2u));
	CHECK(pocsag_filter_match(&st, 1333333u));
	CHECK(pocsag_fav_active_filters(&st) == 3u);

	/* Serialize -> Deserialize round-trip */
	st.tx_power = POCSAG_PWR_LOW;
	st.tx_ric = 1222222u;
	CHECK(pocsag_store_serialize(&st, blob));
	CHECK(pocsag_store_deserialize(&st2, blob));
	CHECK(st2.tx_power == POCSAG_PWR_LOW);
	CHECK(st2.tx_ric == 1222222u);
	CHECK(st2.filter_mode == 1u);
	CHECK(pocsag_fav_count(&st2) == 3u);
	CHECK(st2.favs[1].ric == 1222222u && st2.favs[1].func == 3u);

	/* Remove favorite 0 */
	CHECK(pocsag_fav_remove(&st2, 0u));
	CHECK(pocsag_fav_count(&st2) == 2u);
	CHECK(!pocsag_filter_match(&st2, 1111111u));
	CHECK(pocsag_filter_match(&st2, 1222222u));

	/* Bad magic rejected */
	blob[0] ^= 0xFFu;
	CHECK(!pocsag_store_deserialize(&st2, blob));
	return 0;
}

static int test_clone(void)
{
	static const struct { const char *txt; uint8_t type; uint8_t func; uint32_t ric; } cs[] = {
		{ "007-42", POCSAG_TYPE_NUM, 0u, 1234566u },
		{ "555-1234", POCSAG_TYPE_NUM, 0u, 1000003u },
		{ "TEST N0CALL", POCSAG_TYPE_ALPHA, 3u, 1200000u },
		{ "HELLO POCSAG 123!", POCSAG_TYPE_ALPHA, 3u, 1000001u },
	};
	for (unsigned i = 0; i < sizeof cs / sizeof cs[0]; i++) {
		uint32_t b[POCSAG_BATCH_WORDS], raw[POCSAG_BATCH_WORDS];
		char txt[POCSAG_MAX_TEXT];
		PocsagRx_t rx;
		Capture cap = {0};

		pocsag_encode_batch(b, cs[i].ric, cs[i].func, cs[i].type, cs[i].txt);
		pocsag_rx_init(&rx);
		pocsag_rx_batch(&rx, b, 43998750u, POCSAG_BAUD_1200, 0, on_msg, &cap);
		pocsag_rx_flush(&rx, on_msg, &cap);
		CHECK(cap.count == 1);
		const PocsagMsg_t *m = &cap.msgs[0];
		CHECK(m->type == cs[i].type);
		if (m->type == POCSAG_TYPE_NUM)
			pocsag_decode_num(m->msg_cw, m->n_words, txt, sizeof txt);
		else
			pocsag_decode_alpha(m->msg_cw, m->n_words, txt, sizeof txt);
		CHECK(strcmp(txt, cs[i].txt) == 0);
		/* raw clone batch is identical to the transmitted batch */
		pocsag_raw_batch(raw, m->ric, m->addr_cw, m->msg_cw, m->n_words);
		CHECK(memcmp(raw, b, sizeof b) == 0);
		/* re-encoding the decoded text matches bit for bit */
		CHECK(pocsag_clone_matches(m, txt));
		/* raw clone round-trips through RX again */
		Capture c2 = {0};
		pocsag_rx_init(&rx);
		pocsag_rx_batch(&rx, raw, 43998750u, POCSAG_BAUD_1200, 0, on_msg, &c2);
		pocsag_rx_flush(&rx, on_msg, &c2);
		CHECK(c2.count == 1 && c2.msgs[0].ric == m->ric && c2.msgs[0].addr_cw == m->addr_cw);
		/* an edited message no longer matches; re-encoded edit decodes to the new text */
		CHECK(!pocsag_clone_matches(m, m->type == POCSAG_TYPE_NUM ? "999" : "EDITED"));
		PocsagMsg_t ed = *m;
		ed.func = (uint8_t)((ed.func + 1u) & 3u);
		CHECK(!pocsag_clone_matches(&ed, txt));
		pocsag_encode_batch(b, m->ric, m->func, m->type, m->type == POCSAG_TYPE_NUM ? "999" : "EDITED");
		Capture c3 = {0};
		pocsag_rx_init(&rx);
		pocsag_rx_batch(&rx, b, 0, 0, 0, on_msg, &c3);
		pocsag_rx_flush(&rx, on_msg, &c3);
		CHECK(c3.count == 1);
		if (m->type == POCSAG_TYPE_NUM)
			pocsag_decode_num(c3.msgs[0].msg_cw, c3.msgs[0].n_words, txt, sizeof txt);
		else
			pocsag_decode_alpha(c3.msgs[0].msg_cw, c3.msgs[0].n_words, txt, sizeof txt);
		CHECK(strcmp(txt, m->type == POCSAG_TYPE_NUM ? "999" : "EDITED") == 0);
	}
	return 0;
}

static int test_log_group(void)
{
	PocsagMsg_t log[4], m;
	uint8_t n = 0;
	bool dup = false;

	memset(log, 0, sizeof log);
	memset(&m, 0, sizeof m);
	m.ric = 100u; m.n_words = 1; m.msg_cw[0] = 1u;
	CHECK(pocsag_log_put(log, &n, 4, &m, 1000u, &dup) == -1 && !dup);
	m.ric = 200u;
	CHECK(pocsag_log_put(log, &n, 4, &m, 2000u, &dup) == -1 && !dup);
	m.ric = 300u;
	CHECK(pocsag_log_put(log, &n, 4, &m, 3000u, &dup) == -1 && !dup);
	CHECK(n == 3 && log[0].ric == 300u && log[2].ric == 100u);

	/* Identical repeat for RIC 100 within 15 s: deduped (count stays 1, rx_ms updated, moved to top) */
	m.ric = 100u; m.msg_cw[0] = 1u;
	CHECK(pocsag_log_put(log, &n, 4, &m, 5000u, &dup) == 2 && dup);
	CHECK(n == 3 && log[0].ric == 100u && log[0].count == 1u && log[0].rx_ms == 5000u);

	/* Different message for RIC 100 within 15 s: NOT a duplicate, count becomes 2 */
	m.msg_cw[0] = 2u;
	CHECK(pocsag_log_put(log, &n, 4, &m, 6000u, &dup) == 0 && !dup);
	CHECK(n == 3 && log[0].ric == 100u && log[0].count == 2u && log[0].msg_cw[0] == 2u);
	CHECK(log[1].ric == 300u && log[2].ric == 200u && log[1].count == 1u);

	/* Identical message for RIC 100 after > 15 s: NOT a duplicate, count becomes 3 */
	CHECK(pocsag_log_put(log, &n, 4, &m, 6000u + POCSAG_DEDUP_MS + 1u, &dup) == 0 && !dup);
	CHECK(n == 3 && log[0].count == 3u && log[0].msg_cw[0] == 2u);

	/* no duplicate rows */
	for (int i = 0; i < n; i++)
		for (int j = i + 1; j < n; j++)
			CHECK(log[i].ric != log[j].ric);
	/* full: new RICs evict the oldest */
	m.ric = 400u;
	pocsag_log_put(log, &n, 4, &m, 30000u, &dup);
	m.ric = 500u;
	CHECK(pocsag_log_put(log, &n, 4, &m, 31000u, &dup) == -1 && !dup);
	CHECK(n == 4 && log[0].ric == 500u && log[3].ric == 300u && log[2].ric == 100u && log[2].count == 3u);
	return 0;
}

static int test_saved(void)
{
	PocsagStore_t st;
	uint32_t b[POCSAG_BATCH_WORDS];
	uint8_t blob[POCSAG_STORE_BYTES];
	char txt[POCSAG_MAX_TEXT];

	pocsag_store_defaults(&st);
	CHECK(pocsag_saved_find(&st, 1000000u) == -1);
	uint8_t n = pocsag_encode_batch(b, 1000000u, 0u, POCSAG_TYPE_NUM, "007-42");
	pocsag_saved_put(&st, 1000000u, b[0], &b[1], (uint8_t)(n - 1u));
	n = pocsag_encode_batch(b, 1000008u, 3u, POCSAG_TYPE_ALPHA, "TEST N0CALL");
	pocsag_saved_put(&st, 1000008u, b[0], &b[1], (uint8_t)(n - 1u));
	CHECK(pocsag_saved_find(&st, 1000000u) == 0 && pocsag_saved_find(&st, 1000008u) == 1);
	/* survives the flash record */
	CHECK(pocsag_store_serialize(&st, blob));
	PocsagStore_t st2;
	CHECK(pocsag_store_deserialize(&st2, blob));
	int i = pocsag_saved_find(&st2, 1000008u);
	CHECK(i == 1);
	pocsag_decode_alpha(st2.saved[i].cw, st2.saved[i].n, txt, sizeof txt);
	CHECK(strcmp(txt, "TEST N0CALL") == 0);
	CHECK(st2.saved[i].addr_cw == pocsag_encode_addr(1000008u, 3u));
	/* update same RIC in place (edited experiment) */
	n = pocsag_encode_batch(b, 1000000u, 0u, POCSAG_TYPE_NUM, "999");
	pocsag_saved_put(&st2, 1000000u, b[0], &b[1], (uint8_t)(n - 1u));
	CHECK(pocsag_saved_find(&st2, 1000000u) == 0);
	pocsag_decode_num(st2.saved[0].cw, st2.saved[0].n, txt, sizeof txt);
	CHECK(strcmp(txt, "999") == 0);
	/* a third RIC drops the oldest slot */
	pocsag_saved_put(&st2, 1000016u, b[0], &b[1], 1u);
	CHECK(pocsag_saved_find(&st2, 1000000u) == -1 && pocsag_saved_find(&st2, 1000008u) == 0);
	CHECK(pocsag_saved_find(&st2, 1000016u) == 1);
	return 0;
}

/* v1.6: the TX message survives the flash record (power cycle); old records get the default */
static int test_tx_msg_persist(void)
{
	PocsagStore_t st, st2;
	uint8_t blob[POCSAG_STORE_BYTES];

	pocsag_store_defaults(&st);
	CHECK(st.tx_ric == 1234567u && st.tx_use_msg == 0u && st.tx_msg[0] == 0);
	pocsag_store_set_msg(&st, "123456");
	CHECK(st.tx_use_msg == 1u);
	CHECK(pocsag_store_serialize(&st, blob));
	CHECK(pocsag_store_deserialize(&st2, blob));
	CHECK(st2.tx_use_msg == 1u && strcmp(st2.tx_msg, "123456") == 0);
	pocsag_store_set_msg(&st, "1234567890123456");    /* clipped to POCSAG_TX_MSG_MAX */
	CHECK(strlen(st.tx_msg) == POCSAG_TX_MSG_MAX && strcmp(st.tx_msg, "123456789012") == 0);
	pocsag_store_set_msg(&st, "");
	CHECK(st.tx_use_msg == 0u && st.tx_msg[0] == 0);
	/* a v1.5 record (zero padding) loads with the build's default message */
	memset(st.tx_msg, 0, sizeof st.tx_msg);
	st.tx_use_msg = 1u;
	CHECK(pocsag_store_serialize(&st, blob));
	CHECK(pocsag_store_deserialize(&st2, blob));
	CHECK(st2.tx_use_msg == 0u && st2.tx_msg[0] == 0);
	return 0;
}

int main(void)
{
	if (test_tx_msg_persist()) return 1;
	if (test_bch()) return 1;
	if (test_address()) return 1;
	if (test_numeric_and_alpha()) return 1;
	if (test_tx_rx_loopback()) return 1;
	if (test_store_and_filter()) return 1;
	if (test_clone()) return 1;
	if (test_log_group()) return 1;
	if (test_saved()) return 1;
	printf("ALL POCSAG HOST TESTS PASSED (%d assertions)\n", g_pass);
	return 0;
}
