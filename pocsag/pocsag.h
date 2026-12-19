/* OpenUV POCSAG: ITU-R M.584-2 POCSAG protocol engine (RX & TX). */
#ifndef POCSAG_H
#define POCSAG_H

#include <stdbool.h>
#include <stdint.h>

#define POCSAG_PREAMBLE     0xAAAAAAAAu
#define POCSAG_SYNC         0x7CD215D8u
#define POCSAG_SYNC_INV     0x832DEA27u
#define POCSAG_IDLE         0x7A89C197u

#define POCSAG_BATCH_WORDS  16u
#define POCSAG_MAX_MSG_CW   12u
#define POCSAG_MAX_TEXT     64u
#define POCSAG_DEDUP_MS     15000u /* treat identical repeat for same RIC within 15 s as 1 page */

#define POCSAG_TX_PRE_WORDS 28u  /* 56 bytes in FIFO + 16 B hw preamble + 4 B hw sync = 608 bits >= 576 */
#define POCSAG_TX_FIFO_WORDS (POCSAG_TX_PRE_WORDS + 2u + POCSAG_BATCH_WORDS * 2u) /* 62 words = 124 bytes */

enum {
	POCSAG_BAUD_512  = 0,
	POCSAG_BAUD_1200 = 1,
	POCSAG_BAUD_2400 = 2,
};

enum {
	POCSAG_POL_NORM = 0,
	POCSAG_POL_INV  = 1,
};

enum {
	POCSAG_TYPE_NUM   = 0,
	POCSAG_TYPE_ALPHA = 1,
	POCSAG_TYPE_TONE  = 2,
};

typedef struct {
	uint32_t ric;
	uint32_t freq;       /* 10 Hz units */
	uint32_t addr_cw;
	uint32_t msg_cw[POCSAG_MAX_MSG_CW];
	uint8_t  n_words;
	uint8_t  func;       /* 0..3 */
	uint8_t  baud;       /* POCSAG_BAUD_* */
	uint8_t  pol;        /* POCSAG_POL_* */
	uint8_t  type;       /* POCSAG_TYPE_* (auto-detected) */
	uint8_t  bch_fixed;  /* total BCH bits corrected */
	uint32_t rx_ms;      /* gAppsUptimeMs when the latest message for this RIC arrived */
	uint8_t  count;      /* messages heard for this RIC (log grouping, max 255) */
} PocsagMsg_t;

typedef struct {
	bool        in_msg;
	PocsagMsg_t cur;
} PocsagRx_t;

/* BK4819 REG_72 register value for POCSAG_BAUD_* */
uint16_t pocsag_reg72(uint8_t baud);
uint16_t pocsag_baud_bps(uint8_t baud);

/* BCH(31,21) + even parity */
uint32_t pocsag_bch_encode(uint32_t data21);
uint16_t pocsag_bch_syndrome(uint32_t cw);
bool     pocsag_even_parity(uint32_t cw);
/* Corrects 0, 1, or 2 bit errors in *cw. Returns 0, 1, 2 on success, or -1 if uncorrectable. */
int      pocsag_bch_correct(uint32_t *cw);

/* Address codeword encoding/decoding */
uint32_t pocsag_encode_addr(uint32_t ric, uint8_t func);
bool     pocsag_is_addr(uint32_t cw);
bool     pocsag_is_msg(uint32_t cw);
uint32_t pocsag_addr_ric(uint32_t cw, uint8_t frame);
uint8_t  pocsag_addr_func(uint32_t cw);

/* Message encoding (builds a 16-codeword batch; returns total codewords used in batch, <= 16) */
uint8_t  pocsag_encode_batch(uint32_t batch[POCSAG_BATCH_WORDS], uint32_t ric, uint8_t func,
                             uint8_t type, const char *text);

/* Pack 16-codeword batch into 62 16-bit BK4819 TX FIFO words (preamble + sync + batch).
 * Note: BK4819 2-FSK TX maps bit 1 -> +dev, 0 -> -dev, which is inverted vs ITU-R M.584-2 NORM. */
void     pocsag_pack_tx_words(uint16_t out[POCSAG_TX_FIFO_WORDS],
                              const uint32_t batch[POCSAG_BATCH_WORDS], uint8_t pol);

/* Unpack 32 16-bit BK4819 RX FIFO words into 16 32-bit codewords (auto-detects lo-hi vs hi-lo). */
void     pocsag_unpack_rx_words(uint32_t batch[POCSAG_BATCH_WORDS],
                                const uint16_t raw[POCSAG_BATCH_WORDS * 2u], uint8_t pol);

/* True when 2 raw RX FIFO words match POCSAG_SYNC (<= 2 bit errors, lo-hi or hi-lo). */
bool     pocsag_sync_match(uint16_t w0, uint16_t w1, uint8_t pol);

/* Decode numeric (4-bit BCD) or alphanumeric (7-bit ASCII) from raw message codewords. */
void     pocsag_decode_num(const uint32_t *msg_cw, uint8_t n_words, char *out, uint8_t max_len);
void     pocsag_decode_alpha(const uint32_t *msg_cw, uint8_t n_words, char *out, uint8_t max_len);

/* Exact clone: a batch with the captured raw address + message codewords at frame slot (ric & 7). */
uint8_t  pocsag_raw_batch(uint32_t batch[POCSAG_BATCH_WORDS], uint32_t ric, uint32_t addr_cw,
                          const uint32_t *msg_cw, uint8_t n);
/* True when re-encoding text with m's RIC/func/type gives the same address + message codewords bit for bit. */
bool     pocsag_clone_matches(const PocsagMsg_t *m, const char *text);

/* True when two messages have identical RIC, func, type, and message codewords. */
bool     pocsag_msg_same(const PocsagMsg_t *a, const PocsagMsg_t *b);

/* Log grouping with 2-repeat deduplication within POCSAG_DEDUP_MS:
 * Identical repeat for an existing RIC within POCSAG_DEDUP_MS refreshes rx_ms and moves the row to 0
 * without incrementing count (*is_dup = true). Otherwise increments count and sets *is_dup = false.
 * Returns the row's old index, or -1 if newly inserted. */
int      pocsag_log_put(PocsagMsg_t *log, uint8_t *n, uint8_t max, const PocsagMsg_t *m,
                        uint32_t now_ms, bool *is_dup);

/* Stateful RX batch processor: emits completed messages via callback. */
void     pocsag_rx_init(PocsagRx_t *rx);
void     pocsag_rx_flush(PocsagRx_t *rx, void (*emit)(const PocsagMsg_t *msg, void *ctx), void *ctx);
void     pocsag_rx_batch(PocsagRx_t *rx, const uint32_t batch[POCSAG_BATCH_WORDS],
                         uint32_t freq, uint8_t baud, uint8_t pol,
                         void (*emit)(const PocsagMsg_t *msg, void *ctx), void *ctx);

#endif
