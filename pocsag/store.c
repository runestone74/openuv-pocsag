/* OpenUV POCSAG: Favorites, Multi-ID Filter, and 256-byte flash persistence. */
#include "store.h"
#include "pocsag.h"

static void put_u32(uint8_t *p, uint32_t v)
{
	p[0] = (uint8_t)(v & 0xFFu);
	p[1] = (uint8_t)((v >> 8) & 0xFFu);
	p[2] = (uint8_t)((v >> 16) & 0xFFu);
	p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

static uint32_t get_u32(const uint8_t *p)
{
	return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

void pocsag_store_defaults(PocsagStore_t *st)
{
	uint8_t *p = (uint8_t *)st;
	for (unsigned i = 0; i < sizeof *st; i++)
		p[i] = 0;

	st->magic       = POCSAG_STORE_MAGIC;
	st->tx_ric      = 1234567u;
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
}

bool pocsag_store_serialize(const PocsagStore_t *st, uint8_t out[POCSAG_STORE_BYTES])
{
	if (!st || !out)
		return false;
	for (unsigned i = 0; i < POCSAG_STORE_BYTES; i++)
		out[i] = 0;

	put_u32(out + 0,  POCSAG_STORE_MAGIC);
	put_u32(out + 4,  st->tx_ric);
	out[8]  = st->preset;
	out[9]  = st->baud;
	out[10] = st->pol;
	out[11] = st->filter_mode;
	out[12] = st->beep_on;
	out[13] = st->tx_power;
	out[14] = st->tx_func;
	out[15] = st->tx_type;
	out[16] = st->tx_msg_idx;
	out[17] = st->bg_listen;

	for (uint8_t i = 0; i < POCSAG_MAX_FAVS; i++) {
		uint8_t *f = out + 32u + (unsigned)i * 16u;
		put_u32(f + 0, st->favs[i].ric);
		put_u32(f + 4, st->favs[i].freq);
		f[8]  = st->favs[i].func;
		f[9]  = st->favs[i].baud;
		f[10] = st->favs[i].pol;
		f[11] = st->favs[i].type;
		f[12] = st->favs[i].filter_on;
		f[13] = st->favs[i].used;
	}
	return true;
}

bool pocsag_store_deserialize(PocsagStore_t *st, const uint8_t in[POCSAG_STORE_BYTES])
{
	if (!st || !in || get_u32(in) != POCSAG_STORE_MAGIC)
		return false;

	pocsag_store_defaults(st);
	st->tx_ric      = get_u32(in + 4) & 0x1FFFFFu;
	st->preset      = in[8]  < POCSAG_PRESET_COUNT ? in[8]  : POCSAG_PRESET_VFO;
	st->baud        = in[9]  <= POCSAG_BAUD_2400   ? in[9]  : POCSAG_BAUD_1200;
	st->pol         = in[10] <= POCSAG_POL_INV     ? in[10] : POCSAG_POL_NORM;
	st->filter_mode = in[11] ? 1u : 0u;
	st->beep_on     = in[12] ? 1u : 0u;
	st->tx_power    = in[13] < POCSAG_PWR_COUNT    ? in[13] : POCSAG_PWR_BENCH;
	st->tx_func     = in[14] & 3u;
	st->tx_type     = in[15] <= POCSAG_TYPE_TONE   ? in[15] : POCSAG_TYPE_NUM;
	st->tx_msg_idx  = in[16];
	st->bg_listen   = in[17] ? 1u : 0u;

	for (uint8_t i = 0; i < POCSAG_MAX_FAVS; i++) {
		const uint8_t *f = in + 32u + (unsigned)i * 16u;
		st->favs[i].ric       = get_u32(f + 0) & 0x1FFFFFu;
		st->favs[i].freq      = get_u32(f + 4);
		st->favs[i].func      = f[8] & 3u;
		st->favs[i].baud      = f[9] <= POCSAG_BAUD_2400 ? f[9] : POCSAG_BAUD_1200;
		st->favs[i].pol       = f[10] ? 1u : 0u;
		st->favs[i].type      = f[11] <= POCSAG_TYPE_TONE ? f[11] : POCSAG_TYPE_NUM;
		st->favs[i].filter_on = f[12] ? 1u : 0u;
		st->favs[i].used      = f[13] ? 1u : 0u;
	}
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
	for (volatile uint8_t i = idx; i + 1u < POCSAG_MAX_FAVS; i++) {
		uint8_t *dst = (uint8_t *)&st->favs[i];
		const uint8_t *src = (const uint8_t *)&st->favs[i + 1u];
		for (unsigned b = 0; b < sizeof(PocsagFav_t); b++)
			dst[b] = src[b];
	}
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
