/* OpenUV POCSAG: Favorites, Multi-ID Filter, and 256-byte flash persistence. */
#include <stddef.h>
void *memcpy(void *to, const void *from, size_t n);
void *memset(void *to, int v, size_t n);
#include "store.h"
#include "pocsag.h"

void pocsag_store_defaults(PocsagStore_t *st)
{
	memset(st, 0, sizeof *st);

	st->magic       = POCSAG_STORE_MAGIC;
	st->tx_ric      = (uint32_t)(POCSAG_DEFAULT_RIC) & 0x1FFFFFu;
	st->preset      = POCSAG_PRESET_SE1;  /* 169.8000 MHz Swedish Minicall default */
	st->baud        = POCSAG_BAUD_1200;
	st->pol         = POCSAG_POL_NORM;
	st->filter_mode = 0u;                 /* ALL */
	st->beep_on     = 1u;                 /* Alert beep ON */
	st->tx_power    = POCSAG_PWR_BENCH;   /* Lowest power by default */
	st->tx_func     = 0u;                 /* Numeric default (Motorola Bravo Express) */
	st->tx_type     = POCSAG_TYPE_NUM;
	st->tx_msg_idx  = 0u;
	st->bg_listen   = 1u;                 /* Background listening ON */
	pocsag_store_set_msg(st, POCSAG_DEFAULT_MSG);
}

void pocsag_store_set_msg(PocsagStore_t *st, const char *msg)
{
	uint8_t i = 0;

	if (msg)
		for (; msg[i] && i < POCSAG_TX_MSG_MAX; i++)
			st->tx_msg[i] = msg[i];
	for (uint8_t k = i; k <= POCSAG_TX_MSG_MAX; k++)
		st->tx_msg[k] = 0;
	st->tx_use_msg = i ? 1u : 0u;
}

/* The record is the struct itself (fixed layout, 224 bytes); values are clamped on load. */
_Static_assert(sizeof(PocsagStore_t) == POCSAG_STORE_BYTES, "store layout");

bool pocsag_store_serialize(const PocsagStore_t *st, uint8_t out[POCSAG_STORE_BYTES])
{
	if (!st || !out)
		return false;
	memcpy(out, st, POCSAG_STORE_BYTES);
	((PocsagStore_t *)(void *)out)->magic = POCSAG_STORE_MAGIC;
	return true;
}

bool pocsag_store_deserialize(PocsagStore_t *st, const uint8_t in[POCSAG_STORE_BYTES])
{
	PocsagStore_t t;

	if (!st || !in)
		return false;
	memcpy(&t, in, sizeof t);
	if (t.magic != POCSAG_STORE_MAGIC)
		return false;
	t.tx_ric &= 0x1FFFFFu;
	if (t.preset >= POCSAG_PRESET_COUNT) t.preset = POCSAG_PRESET_VFO;
	if (t.baud > POCSAG_BAUD_2400) t.baud = POCSAG_BAUD_1200;
	t.pol &= 1u;
	t.filter_mode &= 1u;
	if (t.tx_power >= POCSAG_PWR_COUNT) t.tx_power = POCSAG_PWR_BENCH;
	t.tx_func &= 3u;
	if (t.tx_type > POCSAG_TYPE_TONE) t.tx_type = POCSAG_TYPE_NUM;
	for (uint8_t k = 0; k < POCSAG_MAX_FAVS; k++) {
		t.favs[k].ric &= 0x1FFFFFu;
		t.favs[k].func &= 3u;
		t.favs[k].pol &= 1u;
		if (t.favs[k].baud > POCSAG_BAUD_2400) t.favs[k].baud = POCSAG_BAUD_1200;
		if (t.favs[k].type > POCSAG_TYPE_TONE) t.favs[k].type = POCSAG_TYPE_NUM;
	}
	for (uint8_t k = 0; k < POCSAG_MAX_SAVED; k++)
		if (t.saved[k].n > POCSAG_SAVED_CW)
			t.saved[k].n = 0;
	t.tx_msg[POCSAG_TX_MSG_MAX] = 0;
	if (!t.tx_msg[0]) {
		/* a record from v1.5 or older kept no message: start from the build's default */
		PocsagStore_t d;
		pocsag_store_defaults(&d);
		for (uint8_t k = 0; k <= POCSAG_TX_MSG_MAX; k++)
			t.tx_msg[k] = d.tx_msg[k];
		t.tx_use_msg = d.tx_use_msg;
	}
	t.tx_use_msg = t.tx_use_msg && t.tx_msg[0] ? 1u : 0u;
	*st = t;
	return true;
}

int pocsag_fav_find(const PocsagStore_t *st, uint32_t ric)
{
	for (uint8_t i = 0; i < POCSAG_MAX_FAVS; i++) {
		if (st->favs[i].used && st->favs[i].ric == ric)
			return (int)i;
	}
	return -1;
}

int pocsag_fav_add_or_update(PocsagStore_t *st, uint32_t ric, uint32_t freq,
                             uint8_t func, uint8_t baud, uint8_t pol, uint8_t type,
                             bool filter_on)
{
	ric &= 0x1FFFFFu;
	int idx = pocsag_fav_find(st, ric);
	if (idx < 0) {
		for (uint8_t i = 0; i < POCSAG_MAX_FAVS; i++) {
			if (!st->favs[i].used) {
				idx = (int)i;
				break;
			}
		}
	}
	if (idx < 0)
		return -1;

	st->favs[idx].ric       = ric;
	st->favs[idx].freq      = freq;
	st->favs[idx].func      = func & 3u;
	st->favs[idx].baud      = baud <= POCSAG_BAUD_2400 ? baud : POCSAG_BAUD_1200;
	st->favs[idx].pol       = pol ? 1u : 0u;
	st->favs[idx].type      = type <= POCSAG_TYPE_TONE ? type : POCSAG_TYPE_NUM;
	st->favs[idx].filter_on = filter_on ? 1u : 0u;
	st->favs[idx].used      = 1u;
	return idx;
}

bool pocsag_fav_remove(PocsagStore_t *st, uint8_t idx)
{
	if (idx >= POCSAG_MAX_FAVS || !st->favs[idx].used)
		return false;
	for (uint8_t i = idx; i + 1u < POCSAG_MAX_FAVS; i++)
		memcpy(&st->favs[i], &st->favs[i + 1u], sizeof st->favs[0]);
	st->favs[POCSAG_MAX_FAVS - 1u].used = 0u;
	return true;
}

bool pocsag_fav_toggle_filter(PocsagStore_t *st, uint8_t idx)
{
	if (idx >= POCSAG_MAX_FAVS || !st->favs[idx].used)
		return false;
	st->favs[idx].filter_on = st->favs[idx].filter_on ? 0u : 1u;
	return true;
}

uint8_t pocsag_fav_count(const PocsagStore_t *st)
{
	uint8_t n = 0;
	for (uint8_t i = 0; i < POCSAG_MAX_FAVS; i++) {
		if (st->favs[i].used)
			n++;
	}
	return n;
}

uint8_t pocsag_fav_active_filters(const PocsagStore_t *st)
{
	uint8_t n = 0;
	for (uint8_t i = 0; i < POCSAG_MAX_FAVS; i++) {
		if (st->favs[i].used && st->favs[i].filter_on)
			n++;
	}
	return n;
}

bool pocsag_filter_match(const PocsagStore_t *st, uint32_t ric)
{
	if (!st->filter_mode)
		return true;
	for (uint8_t i = 0; i < POCSAG_MAX_FAVS; i++) {
		if (st->favs[i].used && st->favs[i].filter_on && st->favs[i].ric == ric)
			return true;
	}
	return false;
}

uint32_t pocsag_preset_freq(uint8_t preset)
{
	switch (preset) {
	case POCSAG_PRESET_SE1: return 16980000u; /* 169.8000 MHz Minicall SE 1 */
	case POCSAG_PRESET_SE2: return 16143750u; /* 161.4375 MHz Minicall SE 2 */
	case POCSAG_PRESET_DAP: return 43998750u; /* 439.9875 MHz DAPNET EU/SE */
	default:                return 0u;        /* VFO: use radio's current frequency */
	}
}

const char *pocsag_preset_name(uint8_t preset)
{
	switch (preset) {
	case POCSAG_PRESET_SE1: return "SE1";
	case POCSAG_PRESET_SE2: return "SE2";
	case POCSAG_PRESET_DAP: return "DAP";
	default:                return "VFO";
	}
}

const char *pocsag_pwr_name(uint8_t pwr)
{
	switch (pwr) {
	case POCSAG_PWR_LOW:  return "LOW";
	case POCSAG_PWR_HIGH: return "HIGH";
	default:              return "BENCH";
	}
}

int pocsag_saved_find(const PocsagStore_t *st, uint32_t ric)
{
	for (uint8_t i = 0; i < POCSAG_MAX_SAVED; i++)
		if (st->saved[i].n && st->saved[i].ric == ric)
			return (int)i;
	return -1;
}

void pocsag_saved_put(PocsagStore_t *st, uint32_t ric, uint32_t addr_cw, const uint32_t *cw, uint8_t n)
{
	int i = pocsag_saved_find(st, ric);
	PocsagSaved_t *s;

	if (i < 0) {
		/* newest last: the oldest (slot 0) goes */
		memcpy(&st->saved[0], &st->saved[1], sizeof st->saved[0] * (POCSAG_MAX_SAVED - 1u));
		i = POCSAG_MAX_SAVED - 1u;
	}
	s = &st->saved[i];
	if (n > POCSAG_SAVED_CW)
		n = POCSAG_SAVED_CW;
	s->ric = ric;
	s->addr_cw = addr_cw;
	memcpy(s->cw, cw, n * 4u);
	s->n = (uint8_t)(n ? n : 1u);   /* a tone page keeps n 1 with an idle word */
	if (!n)
		s->cw[0] = POCSAG_IDLE;
}
