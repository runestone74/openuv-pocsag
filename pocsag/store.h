/* OpenUV POCSAG: Favorites, Multi-ID Filter, and 256-byte flash persistence. */
#ifndef POCSAG_STORE_H
#define POCSAG_STORE_H

#include <stdbool.h>
#include <stdint.h>

#define POCSAG_MAX_FAVS    8u
#define POCSAG_MAX_SAVED   2u  /* saved messages (raw codewords) */
#define POCSAG_SAVED_CW    9u
#define POCSAG_STORE_MAGIC 0x504F4331u /* "POC1" */
#define POCSAG_STORE_KEY   0x504F4353u /* "POCS" */
#define POCSAG_STORE_BYTES 256u        /* = APPDATA_MAX: OpenUV keeps one record per app */
#define POCSAG_TX_MSG_MAX  12u         /* TX message chars kept in flash (plus NUL) */

/* Build-time defaults for a fresh record. A personal build can override them, e.g.
 * python3 tools/make_bundle.py -D POCSAG_DEFAULT_RIC=1234567 -D POCSAG_DEFAULT_MSG='"123456"' OUT.app.txt */
#ifndef POCSAG_DEFAULT_RIC
#define POCSAG_DEFAULT_RIC 1234567u    /* placeholder RIC */
#endif
#ifndef POCSAG_DEFAULT_MSG
#define POCSAG_DEFAULT_MSG ""          /* "" = built-in test text */
#endif

enum {
	POCSAG_PRESET_VFO = 0,
	POCSAG_PRESET_SE1 = 1, /* 169.8000 MHz Minicall SE 1 */
	POCSAG_PRESET_SE2 = 2, /* 161.4375 MHz Minicall SE 2 */
	POCSAG_PRESET_DAP = 3, /* 439.9875 MHz DAPNET EU/SE */
	POCSAG_PRESET_COUNT = 4,
};

enum {
	POCSAG_PWR_BENCH = 0, /* Ultra-low bench test power (default) */
	POCSAG_PWR_LOW   = 1, /* Calibrated POWER_LOW */
	POCSAG_PWR_HIGH  = 2, /* Calibrated POWER_HIGH */
	POCSAG_PWR_COUNT = 3,
};

typedef struct {
	uint32_t ric;
	uint32_t freq;      /* 10 Hz units */
	uint8_t  func;      /* 0..3 */
	uint8_t  baud;      /* POCSAG_BAUD_* */
	uint8_t  pol;       /* POCSAG_POL_* */
	uint8_t  type;      /* POCSAG_TYPE_* */
	uint8_t  filter_on; /* 1 = active in FILTER mode */
	uint8_t  used;      /* 1 = valid entry */
	uint8_t  pad[2];
} PocsagFav_t;

/* A saved message: its address + message codewords, n 0 = empty slot */
typedef struct {
	uint32_t ric;
	uint32_t addr_cw;
	uint32_t cw[POCSAG_SAVED_CW];
	uint8_t  n;
	uint8_t  pad[3];
} PocsagSaved_t;

typedef struct {
	uint32_t magic;
	uint32_t tx_ric;
	uint8_t  preset;
	uint8_t  baud;
	uint8_t  pol;
	uint8_t  filter_mode; /* 0 = ALL, 1 = FILTER */
	uint8_t  beep_on;     /* 1 = alert beep on RX */
	uint8_t  tx_power;    /* POCSAG_PWR_* (default BENCH) */
	uint8_t  tx_func;     /* 0..3 */
	uint8_t  tx_type;     /* POCSAG_TYPE_* */
	uint8_t  tx_msg_idx;
	uint8_t  bg_listen;   /* 1 = stay listening in background on EXIT */
	uint8_t  tx_use_msg;  /* 1 = send tx_msg instead of the built-in test text */
	char     tx_msg[POCSAG_TX_MSG_MAX + 1u]; /* the TX tester's own message (v1.6) */
	PocsagFav_t   favs[POCSAG_MAX_FAVS];
	PocsagSaved_t saved[POCSAG_MAX_SAVED];
} PocsagStore_t;

void    pocsag_store_defaults(PocsagStore_t *st);
void    pocsag_store_set_msg(PocsagStore_t *st, const char *msg); /* "" or 0 = built-in text */
bool    pocsag_store_serialize(const PocsagStore_t *st, uint8_t out[POCSAG_STORE_BYTES]);
bool    pocsag_store_deserialize(PocsagStore_t *st, const uint8_t in[POCSAG_STORE_BYTES]);

int     pocsag_fav_find(const PocsagStore_t *st, uint32_t ric);
int     pocsag_fav_add_or_update(PocsagStore_t *st, uint32_t ric, uint32_t freq,
                                 uint8_t func, uint8_t baud, uint8_t pol, uint8_t type,
                                 bool filter_on);
bool    pocsag_fav_remove(PocsagStore_t *st, uint8_t idx);
bool    pocsag_fav_toggle_filter(PocsagStore_t *st, uint8_t idx);
uint8_t pocsag_fav_count(const PocsagStore_t *st);
uint8_t pocsag_fav_active_filters(const PocsagStore_t *st);

/* Saved messages: one per RIC; a new RIC drops the oldest slot. find: index or -1. */
void    pocsag_saved_put(PocsagStore_t *st, uint32_t ric, uint32_t addr_cw, const uint32_t *cw, uint8_t n);
int     pocsag_saved_find(const PocsagStore_t *st, uint32_t ric);

bool    pocsag_filter_match(const PocsagStore_t *st, uint32_t ric);

uint32_t    pocsag_preset_freq(uint8_t preset);
const char *pocsag_preset_name(uint8_t preset);
const char *pocsag_pwr_name(uint8_t pwr);

#endif
