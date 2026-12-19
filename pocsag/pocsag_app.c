/* OpenUV POCSAG: standalone POCSAG RX/TX pager monitor & tester for Baofeng UV-5R Mini.
 *
 * Features:
 * - Direct BK4819 2-FSK RX & TX at 512 / 1200 / 2400 bps, Normal or Inverted polarity
 * - Full ITU-R M.584-2 BCH(31,21) + even parity with up to 2-bit error correction
 * - Numeric (4-bit BCD, e.g. Motorola Bravo Express), Alphanumeric (7-bit ASCII), Tone-only
 * - Frequency presets: VFO, SE1 169.8000 MHz (Minicall), SE2 161.4375 MHz, DAP 439.9875 MHz
 * - Detail inspect screen showing all codes needed to TX (RIC, Func, Baud, Pol, Freq, raw hex)
 * - Favorites (up to 12) + Multi-ID Filter (ALL vs FILTER) persisted in 256-byte flash storage
 * - Selectable TX Power: BENCH (ultra-low default), LOW, HIGH (restores VFO power on exit)
 * - Background listening via APP_MODE / APP_Background with APP_Notify, APP_ModeSay & beep
 */
#include "app/userapp.h"
#include "driver/bk4819.h"
#include "bt/bt.h"
#include "store/calib.h"
#include "pocsag.h"
#include "store.h"

#define APP_MODE    1
#define APP_VERSION "1.1"
#define APP_SYSTEM  "1.0.22"
#define APP_NEEDS   "gAppMode"
#define APP_WARN    "POCSAG RX/TX pager tool. Use BENCH/LOW power and amateur bands (439.9875 MHz) for TX."

#define REG_2B       0x2Bu
#define REG_40       0x40u
#define FLAG_SYNC    (1u << 1)
#define FLAG_FULL    (1u << 12)
#define FLAG_DONE    (1u << 13)
#define RX_FLAGS     (FLAG_SYNC | FLAG_FULL | FLAG_DONE)
#define TX_DONE      (1u << 15)

#define LOG_MAX      16u
#define RX_TIMEOUT   600u /* ms before flushing partial/ended batch */

enum {
	VIEW_LOG = 0,
	VIEW_DETAIL,
	VIEW_FAVS,
	VIEW_TX,
	VIEW_INPUT,
};

enum {
	INPUT_TX_RIC = 0,
	INPUT_FAV_RIC,
	INPUT_TX_NUM,
};

enum {
	TX_FLD_RIC = 0,
	TX_FLD_FUNC,
	TX_FLD_TYPE,
	TX_FLD_BAUD,
	TX_FLD_POL,
	TX_FLD_PWR,
	TX_FLD_MSG,
	TX_FLD_COUNT,
};

static const char *const NUM_PRESETS[] = {
	"12345", "007-42", "9999", "112-00", "555-1234"
};
#define NUM_PRESET_CNT 5u

static const char *const ALPHA_PRESETS[] = {
	"TEST SA0RUN", "HELLO POCSAG", "PING 123", "CHECK 1 2 3"
};
#define ALPHA_PRESET_CNT 4u

typedef struct {
	PocsagStore_t st;
	PocsagRx_t    rx_dec;
	PocsagMsg_t   log[LOG_MAX];
	uint8_t       log_n;
	uint8_t       log_sel;

	/* Detail & Favs & TX UI state */
	uint8_t       view;
	uint8_t       det_mode;     /* 0 = NUM, 1 = ALPHA */
	uint8_t       fav_sel;
	uint8_t       tx_fld;
	char          tx_custom[40];
	/* Exact clone of a received message (raw codewords) */
	PocsagMsg_t   clone;
	bool          cl_valid;   /* a received message was loaded */
	bool          cl_raw;     /* CLONE: send the raw codewords; else RE-ENCODE */
	bool          tx_use_custom;
	char          tx_status[22];

	/* Keypad input view state */
	uint8_t       in_kind;
	uint8_t       in_ret_view;
	char          in_buf[40];
	uint8_t       in_len;
	uint8_t       in_max;

	/* BK4819 RX FIFO state */
	uint16_t      rx_raw[POCSAG_BATCH_WORDS * 2u];
	uint8_t       rx_n;
	bool          rx_in;
	uint16_t      rx_ms;
	uint16_t      syncs;
	uint16_t      rx_count;
	bool          redraw;
	bool          in_fg;

	/* Saved VFO state to restore cleanly on exit */
	uint32_t      orig_freq;
	uint8_t       orig_power;
	bool          orig_narrow;
	Modulation_t  orig_mod;
	uint16_t      orig_rx_tone;
	uint16_t      orig_tx_tone;
	bool          vfo_saved;
} Work;

/* Tiny static footprint (< 16 bytes) so APP_Background always succeeds */
static Work   *s_w;
static uint8_t s_mode;

/* ---- tiny string / uppercase helpers (OpenUV font is uppercase ASCII) ---- */
static void to_upper(char *s)
{
	while (*s) {
		if (*s >= 'a' && *s <= 'z')
			*s = (char)(*s - 32);
		s++;
	}
}

static char *put_u32_pad(char *o, uint32_t v, uint8_t digits)
{
	UI_FormatDec(o, v, digits);
	return o + digits;
}

static char *put_hex8(char *o, uint32_t v)
{
	UI_FormatHex(o, v, 8);
	return o + 8;
}

static char *put_freq_short(char *o, uint32_t f)
{
	/* "169.8000" (8 chars) from 10 Hz units */
	uint32_t mhz = f / 100000u;
	uint32_t rem = (f % 100000u) / 10u; /* 0..9999 (100 Hz units) */
	o = put_u32_pad(o, mhz, 3);
	*o++ = '.';
	o = put_u32_pad(o, rem, 4);
	*o = 0;
	return o;
}

static const char *tx_payload_str(const Work *w)
{
	if (w->st.tx_type == POCSAG_TYPE_TONE)
		return "(TONE ONLY)";
	if (w->tx_use_custom && w->tx_custom[0])
		return w->tx_custom;
	if (w->st.tx_type == POCSAG_TYPE_NUM) {
		return NUM_PRESETS[w->st.tx_msg_idx % NUM_PRESET_CNT];
	}
	return ALPHA_PRESETS[w->st.tx_msg_idx % ALPHA_PRESET_CNT];
}

/* ---- persistent flash storage (SYS_FEATURE_STORE) ---- */
static const StorageFeature_t *get_store(void)
{
	const StorageFeature_t *s = (const StorageFeature_t *)SYS_Feature(SYS_FEATURE_STORE, APPDATA_FEATURE_REV);
	if (!s || s->size < sizeof *s || !s->load || !s->save)
		return 0;
	return s;
}

static void store_load(Work *w)
{
	const StorageFeature_t *s = get_store();
	uint8_t buf[POCSAG_STORE_BYTES];

	pocsag_store_defaults(&w->st);
	if (s && s->load(POCSAG_STORE_KEY, buf, sizeof buf) == sizeof buf)
		pocsag_store_deserialize(&w->st, buf);
}

static void store_save(const Work *w)
{
	const StorageFeature_t *s = get_store();
	uint8_t buf[POCSAG_STORE_BYTES];

	if (s && pocsag_store_serialize(&w->st, buf))
		s->save(POCSAG_STORE_KEY, buf, sizeof buf);
}

/* ---- BK4819 2-FSK modem control ---- */
static void modem_off(void)
{
	BK4819_WriteRegister(BK4819_REG_59, 0x4000u);
	BK4819_WriteRegister(BK4819_REG_58, 0x0000u);
	BK4819_WriteRegister(BK4819_REG_70, 0x0000u);
	BK4819_WriteRegister(BK4819_REG_3F, (uint16_t)(BK4819_ReadRegister(BK4819_REG_3F) & ~RX_FLAGS));
	(void)BK4819_TakeFlags(RX_FLAGS);
}

static void rx_restart(Work *w)
{
	BK4819_WriteRegister(BK4819_REG_59, 0x4008u); /* clear RX FIFO + 32-bit sync */
	BK4819_WriteRegister(BK4819_REG_59, 0x0008u);
	(void)BK4819_TakeFlags(RX_FLAGS);
	BK4819_WriteRegister(BK4819_REG_59, 0x1008u); /* RX enable + 32-bit sync */
	w->rx_in = false;
	w->rx_n = 0;
}

static void rx_arm(Work *w)
{
	uint32_t sync = (w->st.pol == POCSAG_POL_INV) ? POCSAG_SYNC_INV : POCSAG_SYNC;

	BK4819_WriteRegister(BK4819_REG_70, 0x00E0u);
	BK4819_WriteRegister(BK4819_REG_72, pocsag_reg72(w->st.baud));
	BK4819_WriteRegister(BK4819_REG_58, 0x0301u); /* direct 2-FSK, max RX gain */
	BK4819_WriteRegister(BK4819_REG_5A, (uint16_t)(sync >> 16));
	BK4819_WriteRegister(BK4819_REG_5B, (uint16_t)(sync & 0xFFFFu));
	BK4819_WriteRegister(BK4819_REG_5C, 0x5625u); /* no CRC */
	BK4819_WriteRegister(BK4819_REG_5D, (uint16_t)((POCSAG_BATCH_WORDS * 4u) << 8)); /* 64 bytes */
	BK4819_WriteRegister(BK4819_REG_5E, (uint16_t)((64u << 3) | 2u)); /* almost full = 2 words */
	BK4819_WriteRegister(BK4819_REG_3F, (uint16_t)(BK4819_ReadRegister(BK4819_REG_3F) | RX_FLAGS));
	rx_restart(w);
}

static bool rx_armed(void)
{
	return (BK4819_ReadRegister(BK4819_REG_3F) & RX_FLAGS) == RX_FLAGS &&
	       BK4819_ReadRegister(BK4819_REG_58) == 0x0301u;
}

static void tune_preset(Work *w)
{
	uint32_t pf = pocsag_preset_freq(w->st.preset);

	gVfo.mod = MOD_FM;
	gVfo.narrow = false;
	gVfo.rx_tone = 0;
	gVfo.tx_tone = 0;
	if (pf != 0u) {
		APP_HoldSaves(true);
		APP_TuneFreq(pf);
	} else if (w->vfo_saved) {
		APP_HoldSaves(false);
		APP_TuneFreq(w->orig_freq);
	}
	RADIO_Apply();
	rx_arm(w);
}

/* ---- RX message callback ---- */
static void on_pocsag_msg(const PocsagMsg_t *msg, void *ctx)
{
	Work *w = (Work *)ctx;

	w->rx_count++;
	if (!pocsag_filter_match(&w->st, msg->ric))
		return;

	/* Insert newest at index 0 (per-element memcpy avoids compiler memmove synthesis) */
	for (volatile uint8_t i = LOG_MAX - 1u; i > 0u; i--)
		memcpy(&w->log[i], &w->log[i - 1u], sizeof w->log[0]);
	w->log[0] = *msg;
	if (w->log_n < LOG_MAX)
		w->log_n++;
	if (w->view == VIEW_DETAIL && w->log_sel + 1u < w->log_n)
		w->log_sel++;
	w->redraw = true;

	/* Wake screen / LED / envelope */
	APP_Notify();
	if (w->in_fg) {
		const LightFeature_t *lt = (const LightFeature_t *)SYS_Feature(SYS_FEATURE_LIGHT, 1u);
		if (lt && lt->backlight)
			lt->backlight(true);
	}

	/* Main screen bottom banner when running as MODULATION -> POCSAG */
	if (s_mode) {
		char banner[22];
		char txt[24];
		char *o = banner;

		o = put_u32_pad(o, msg->ric, 7);
		*o++ = ' ';
		if (msg->type == POCSAG_TYPE_TONE) {
			Put(o, "TONE");
		} else {
			if (msg->type == POCSAG_TYPE_NUM)
				pocsag_decode_num(msg->msg_cw, msg->n_words, txt, sizeof txt);
			else
				pocsag_decode_alpha(msg->msg_cw, msg->n_words, txt, sizeof txt);
			to_upper(txt);
			for (uint8_t k = 0; txt[k] && o < banner + 21; k++)
				*o++ = txt[k];
			*o = 0;
		}
		APP_ModeSay(banner, COLOR_RX);
	}

	/* Optional pager alert beep */
	if (w->st.beep_on)
		RADIO_Beep(1800u, 70u);
}

static void rx_poll(Work *w)
{
	uint16_t f;

	if (RADIO_State() == RADIO_TX)
		return;
	if (!rx_armed()) {
		rx_arm(w);
		return;
	}
	f = BK4819_TakeFlags(RX_FLAGS);
	if (f & FLAG_SYNC) {
		w->syncs++;
		w->rx_in = true;
		w->rx_n = 0;
		w->rx_ms = RX_TIMEOUT;
		w->redraw = true;
	}
	if (f & (FLAG_FULL | FLAG_DONE)) {
		uint8_t want = (f & FLAG_DONE) ? (uint8_t)(POCSAG_BATCH_WORDS * 2u) : (uint8_t)(w->rx_n + 2u);
		if (want > POCSAG_BATCH_WORDS * 2u)
			want = (uint8_t)(POCSAG_BATCH_WORDS * 2u);
		while (w->rx_n < want)
			w->rx_raw[w->rx_n++] = BK4819_ReadRegister(BK4819_REG_5F);
		w->rx_in = true;
		w->rx_ms = RX_TIMEOUT;
		if (w->rx_n >= POCSAG_BATCH_WORDS * 2u) {
			uint32_t batch[POCSAG_BATCH_WORDS];
			pocsag_unpack_rx_words(batch, w->rx_raw, w->st.pol);
			rx_restart(w);
			pocsag_rx_batch(&w->rx_dec, batch, gVfo.freq, w->st.baud, w->st.pol, on_pocsag_msg, w);
		}
	}
	if (w->rx_in || w->rx_dec.in_msg) {
		if (w->rx_ms <= gAppTickMs) {
			pocsag_rx_flush(&w->rx_dec, on_pocsag_msg, w);
			if (w->rx_in)
				rx_restart(w);
		} else {
			w->rx_ms = (uint16_t)(w->rx_ms - gAppTickMs);
		}
	}
}

/* ---- BK4819 POCSAG TX ---- */
static bool tx_wait_done(void)
{
	/* 512 bps * 144 bytes ~ 2.25 s; allow up to 3.5 s with watchdog clear */
	for (unsigned i = 0; i < 700u; i++) {
		SYSTEM_WatchdogClear();
		SYSTEM_DelayMs(5);
		if (BK4819_ReadRegister(BK4819_REG_0C) & 1u) {
			BK4819_WriteRegister(BK4819_REG_02, 0);
			if (BK4819_ReadRegister(BK4819_REG_02) & TX_DONE)
				return true;
		}
	}
	return false;
}

static void do_tx(Work *w)
{
	uint32_t batch[POCSAG_BATCH_WORDS];
	uint16_t fifo[POCSAG_TX_FIFO_WORDS];
	uint16_t saved_tone, r40, r2b;
	uint8_t  saved_power;
	const char *why;
	bool ok;

	if (w->cl_valid && w->cl_raw)
		pocsag_raw_batch(batch, w->clone.ric, w->clone.addr_cw, w->clone.msg_cw, w->clone.n_words);
	else
		pocsag_encode_batch(batch, w->st.tx_ric, w->st.tx_func, w->st.tx_type, tx_payload_str(w));
	pocsag_pack_tx_words(fifo, batch, w->st.pol);

	modem_off();
	APP_OwnSide();
	saved_tone  = gVfo.tx_tone;
	saved_power = gVfo.power;
	gVfo.tx_tone = 0;
	gVfo.power   = (w->st.tx_power == POCSAG_PWR_HIGH) ? POWER_HIGH : POWER_LOW;
	ok = RADIO_StartTx();
	gVfo.tx_tone = saved_tone;
	gVfo.power   = saved_power;

	if (!ok) {
		why = RADIO_TxRefusal();
		Put(w->tx_status, why ? why : "TX REFUSED");
		to_upper(w->tx_status);
		rx_arm(w);
		w->redraw = true;
		return;
	}

	/* Ultra-low bench power: scale calibrated LOW PA bias down to 1/4 with minimal gain */
	if (w->st.tx_power == POCSAG_PWR_BENCH) {
		uint16_t r36 = BK4819_ReadRegister(BK4819_REG_36);
		uint8_t bias = (uint8_t)((r36 >> 8) / 4u);
		if (bias < 1u)
			bias = 1u;
		BK4819_WriteRegister(BK4819_REG_36, (uint16_t)(((uint16_t)bias << 8) | 0x50u));
	}

	/* Mute mic and configure flat 2-FSK deviation (~4.5 kHz) */
	BK4819_WriteRegister(BK4819_REG_7D, (uint16_t)(BK4819_ReadRegister(BK4819_REG_7D) & ~0x1Fu));
	r40 = BK4819_ReadRegister(REG_40);
	r2b = BK4819_ReadRegister(REG_2B);
	BK4819_WriteRegister(REG_40, (uint16_t)((r40 & 0xF000u) | 1300u));
	BK4819_WriteRegister(REG_2B, 5u);

	uint16_t pre_word = (w->st.pol == POCSAG_POL_INV) ? 0x5555u : 0xAAAAu;
	BK4819_WriteRegister(BK4819_REG_70, 0x00E0u);
	BK4819_WriteRegister(BK4819_REG_72, pocsag_reg72(w->st.baud));
	BK4819_WriteRegister(BK4819_REG_58, 0x0301u);
	BK4819_WriteRegister(BK4819_REG_5A, pre_word);
	BK4819_WriteRegister(BK4819_REG_5B, pre_word);
	BK4819_WriteRegister(BK4819_REG_5C, 0x5625u);
	BK4819_WriteRegister(BK4819_REG_5D, (uint16_t)((POCSAG_TX_FIFO_WORDS * 2u) << 8)); /* 124 bytes */
	BK4819_WriteRegister(BK4819_REG_5E, (uint16_t)((64u << 3) | 2u));

	SYSTEM_DelayMs(25);
	BK4819_WriteRegister(BK4819_REG_59, 0xC0F8u); /* clear TX+RX FIFO, 16 B hw preamble, 32-bit sync */
	BK4819_WriteRegister(BK4819_REG_59, 0x00F8u);
	BK4819_WriteRegister(BK4819_REG_02, 0);
	BK4819_WriteRegister(BK4819_REG_3F, TX_DONE);
	for (uint8_t i = 0; i < POCSAG_TX_FIFO_WORDS; i++)
		BK4819_WriteRegister(BK4819_REG_5F, fifo[i]);
	BK4819_WriteRegister(BK4819_REG_59, 0x08F8u); /* TX enable */

	bool sent = tx_wait_done();

	BK4819_WriteRegister(BK4819_REG_59, 0x00F8u);
	BK4819_WriteRegister(BK4819_REG_02, 0);
	BK4819_WriteRegister(REG_40, r40);
	BK4819_WriteRegister(REG_2B, r2b);
	BK4819_WriteRegister(BK4819_REG_3F, 0);
	RADIO_EndTx();
	rx_arm(w);

	Put(w->tx_status, sent ? "TX SENT OK" : "TX TIMEOUT");
	w->redraw = true;
}

/* ---- drawing views (21 chars x 10 rows, uppercase ASCII) ---- */
static void draw_log(const Work *w)
{
	char line[24], right[12];
	char *o = right;

	o = Put(o, w->st.filter_mode ? "FLT " : "ALL ");
	o = PutInt(o, pocsag_baud_bps(w->st.baud));
	*o++ = (w->st.pol == POCSAG_POL_INV) ? 'I' : 'N';
	*o = 0;
	Clear("POCSAG", right);

	/* Row 0: Frequency + Preset + Sync count */
	o = put_freq_short(line, gVfo.freq);
	*o++ = ' ';
	o = Put(o, pocsag_preset_name(w->st.preset));
	o = Put(o, " S:");
	PutInt(o, w->syncs % 1000u);
	Print(0, line, COLOR_ACCENT);

	/* Row 1: Filter count + Beep + BG status */
	o = line;
	if (w->st.filter_mode) {
		o = Put(o, "FLT:");
		o = PutInt(o, pocsag_fav_active_filters(&w->st));
	} else {
		o = Put(o, "RX:ALL");
	}
	o = Put(o, w->st.beep_on ? " BP:ON" : " BP:OF");
	Put(o, w->st.bg_listen ? " BG:ON" : " BG:OF");
	Print(1, line, COLOR_INFO);

	/* Rows 2..8: Messages (7 visible rows) */
	if (w->log_n == 0u) {
		Print(2, "LISTENING...", COLOR_DIM);
		Print(3, "1:FREQ  4:BAUD  5:POL", COLOR_DIM);
		Print(4, "2:TX    3:FAVS  6:FLT", COLOR_DIM);
		Print(5, "7:BEEP  8:BG    0:CLR", COLOR_DIM);
		for (int r = 6; r <= 8; r++)
			Print(r, "", COLOR_TEXT);
	} else {
		uint8_t top = w->log_sel >= 7u ? (uint8_t)(w->log_sel - 6u) : 0u;
		for (uint8_t r = 0; r < 7u; r++) {
			uint8_t idx = (uint8_t)(top + r);
			if (idx >= w->log_n) {
				Print(2 + r, "", COLOR_TEXT);
				continue;
			}
			const PocsagMsg_t *m = &w->log[idx];
			char txt[16];
			o = line;
			*o++ = (idx == w->log_sel) ? '>' : ' ';
			o = put_u32_pad(o, m->ric, 7);
			*o++ = ' ';
			*o++ = 'F';
			*o++ = (char)('0' + (m->func & 3u));
			*o++ = ' ';
			if (m->type == POCSAG_TYPE_TONE) {
				Put(o, "TONE");
			} else {
				if (m->type == POCSAG_TYPE_NUM)
					pocsag_decode_num(m->msg_cw, m->n_words, txt, 10);
				else
					pocsag_decode_alpha(m->msg_cw, m->n_words, txt, 10);
				to_upper(txt);
				Put(o, txt);
			}
			Print(2 + r, line, idx == w->log_sel ? COLOR_RX : COLOR_TEXT);
		}
	}
	Print(9, "OK:DET 1:FQ 2:TX 3:FV", COLOR_DIM);
}

static void draw_detail(const Work *w)
{
	char line[24], txt[POCSAG_MAX_TEXT];
	char *o;

	if (w->log_sel >= w->log_n) {
		Clear("DETAIL", "");
		Print(4, "NO MESSAGE", COLOR_DIM);
		return;
	}
	const PocsagMsg_t *m = &w->log[w->log_sel];
	const char *mode_s = (m->type == POCSAG_TYPE_TONE) ? "TONE" : (w->det_mode ? "ALPHA" : "NUM");
	Clear("DETAIL", mode_s);

	o = Put(line, "RIC:");
	o = put_u32_pad(o, m->ric, 7);
	o = Put(o, " FUNC:");
	PutInt(o, m->func);
	Print(0, line, COLOR_ACCENT);

	o = Put(line, "BAUD:");
	o = PutInt(o, pocsag_baud_bps(m->baud));
	o = Put(o, " POL:");
	Put(o, m->pol ? "INV" : "NORM");
	Print(1, line, COLOR_TEXT);

	o = Put(line, "FREQ:");
	o = put_freq_short(o, m->freq);
	o = Put(o, " FIX:");
	PutInt(o, m->bch_fixed);
	Print(2, line, COLOR_INFO);

	/* Decoded message wrapped across rows 3..5 (up to 63 chars) */
	if (m->type == POCSAG_TYPE_TONE) {
		Put(txt, "(TONE ONLY PAGE)");
	} else if (w->det_mode == 0u) {
		pocsag_decode_num(m->msg_cw, m->n_words, txt, sizeof txt);
	} else {
		pocsag_decode_alpha(m->msg_cw, m->n_words, txt, sizeof txt);
	}
	to_upper(txt);
	uint8_t tlen = 0;
	while (txt[tlen])
		tlen++;
	for (uint8_t r = 0; r < 3u; r++) {
		uint8_t off = (uint8_t)(r * 21u);
		if (off < tlen) {
			uint8_t k = 0;
			while (k < 21u && txt[off + k]) {
				line[k] = txt[off + k];
				k++;
			}
			line[k] = 0;
			Print(3 + r, line, COLOR_RX);
		} else {
			Print(3 + r, "", COLOR_TEXT);
		}
	}

	/* Raw hex codewords for troubleshooting */
	o = Put(line, "ADR:");
	o = put_hex8(o, m->addr_cw);
	o = Put(o, " W:");
	PutInt(o, m->n_words);
	Print(6, line, COLOR_DIM);

	if (m->n_words > 0u) {
		o = Put(line, "M0:");
		o = put_hex8(o, m->msg_cw[0]);
		if (m->n_words > 1u) {
			*o++ = ' ';
			put_hex8(o, m->msg_cw[1]);
		}
		Print(7, line, COLOR_DIM);
	} else {
		Print(7, "M0: NONE", COLOR_DIM);
	}

	int fi = pocsag_fav_find(&w->st, m->ric);
	Print(8, fi >= 0 ? "IN FAVORITES" : "NOT IN FAVORITES", fi >= 0 ? COLOR_INFO : COLOR_DIM);
	Print(9, "1:FAV 2:TX *:NUM/ALP", COLOR_DIM);
}

static void draw_favs(const Work *w)
{
	char line[24];
	char *o;
	uint8_t cnt = pocsag_fav_count(&w->st);

	Clear("FAVS/FILTER", w->st.filter_mode ? "FILTER" : "ALL");

	o = Put(line, "MODE:");
	o = Put(o, w->st.filter_mode ? "FILTER (" : "ALL (");
	o = PutInt(o, pocsag_fav_active_filters(&w->st));
	Put(o, " ON)");
	Print(0, line, w->st.filter_mode ? COLOR_WARN : COLOR_INFO);

	if (cnt == 0u) {
		Print(2, "NO FAVORITES YET", COLOR_DIM);
		Print(3, "PRESS 1 TO ADD RIC", COLOR_DIM);
		Print(4, "OR SAVE FROM DETAIL", COLOR_DIM);
		for (int r = 5; r <= 8; r++)
			Print(r, "", COLOR_TEXT);
	} else {
		uint8_t top = w->fav_sel >= 7u ? (uint8_t)(w->fav_sel - 6u) : 0u;
		for (uint8_t r = 0; r < 7u; r++) {
			uint8_t idx = (uint8_t)(top + r);
			if (idx >= cnt) {
				Print(1 + r, "", COLOR_TEXT);
				continue;
			}
			const PocsagFav_t *f = &w->st.favs[idx];
			o = line;
			*o++ = (idx == w->fav_sel) ? '>' : ' ';
			o = Put(o, f->filter_on ? "[*] " : "[ ] ");
			o = put_u32_pad(o, f->ric, 7);
			*o++ = ' ';
			*o++ = 'F';
			*o++ = (char)('0' + f->func);
			*o++ = ' ';
			o = PutInt(o, pocsag_baud_bps(f->baud) / 100u);
			*o++ = f->pol ? 'I' : 'N';
			*o = 0;
			Print(1 + r, line, idx == w->fav_sel ? COLOR_ACCENT : COLOR_TEXT);
		}
		const PocsagFav_t *sf = &w->st.favs[w->fav_sel < cnt ? w->fav_sel : 0u];
		o = put_freq_short(line, sf->freq ? sf->freq : gVfo.freq);
		o = Put(o, " ");
		Put(o, sf->type == POCSAG_TYPE_ALPHA ? "ALPHA" : sf->type == POCSAG_TYPE_TONE ? "TONE" : "NUM");
		Print(8, line, COLOR_DIM);
	}
	Print(9, "OK:FLT 1:ADD 2:TX 0:D", COLOR_DIM);
}

static void draw_tx(const Work *w)
{
	char line[24];
	char *o;
	uint32_t batch[POCSAG_BATCH_WORDS];
	uint8_t slot = (uint8_t)((w->st.tx_ric & 7u) * 2u);

	Clear(w->cl_valid ? (w->cl_raw ? "TX CLONE" : "TX RE-ENC") : "POCSAG TX", pocsag_pwr_name(w->st.tx_power));

	o = Put(line, "FRQ:");
	o = put_freq_short(o, gVfo.freq);
	*o++ = ' ';
	Put(o, pocsag_preset_name(w->st.preset));
	Print(0, line, COLOR_INFO);

	o = line;
	*o++ = (w->tx_fld == TX_FLD_RIC) ? '>' : ' ';
	o = Put(o, "RIC : ");
	put_u32_pad(o, w->st.tx_ric, 7);
	Print(1, line, w->tx_fld == TX_FLD_RIC ? COLOR_ACCENT : COLOR_TEXT);

	o = line;
	*o++ = (w->tx_fld == TX_FLD_FUNC) ? '>' : ' ';
	o = Put(o, "FUNC:");
	o = PutInt(o, w->st.tx_func);
	*o++ = ' ';
	*o++ = (w->tx_fld == TX_FLD_TYPE) ? '>' : ' ';
	o = Put(o, "TYP:");
	Put(o, w->st.tx_type == POCSAG_TYPE_ALPHA ? "ALP" : w->st.tx_type == POCSAG_TYPE_TONE ? "TON" : "NUM");
	Print(2, line, (w->tx_fld == TX_FLD_FUNC || w->tx_fld == TX_FLD_TYPE) ? COLOR_ACCENT : COLOR_TEXT);

	o = line;
	*o++ = (w->tx_fld == TX_FLD_BAUD) ? '>' : ' ';
	o = Put(o, "BD:");
	o = PutInt(o, pocsag_baud_bps(w->st.baud));
	*o++ = ' ';
	*o++ = (w->tx_fld == TX_FLD_POL) ? '>' : ' ';
	o = Put(o, "POL:");
	Put(o, w->st.pol ? "INV" : "NRM");
	Print(3, line, (w->tx_fld == TX_FLD_BAUD || w->tx_fld == TX_FLD_POL) ? COLOR_ACCENT : COLOR_TEXT);

	o = line;
	*o++ = (w->tx_fld == TX_FLD_PWR) ? '>' : ' ';
	o = Put(o, "PWR : ");
	o = Put(o, pocsag_pwr_name(w->st.tx_power));
	if (w->st.tx_power == POCSAG_PWR_BENCH)
		Put(o, " (MIN)");
	Print(4, line, w->tx_fld == TX_FLD_PWR ? COLOR_WARN : COLOR_TEXT);

	o = line;
	*o++ = (w->tx_fld == TX_FLD_MSG) ? '>' : ' ';
	o = Put(o, "MSG:");
	const char *ps = tx_payload_str(w);
	for (uint8_t k = 0; ps[k] && o < line + 21; k++)
		*o++ = ps[k];
	*o = 0;
	Print(5, line, w->tx_fld == TX_FLD_MSG ? COLOR_ACCENT : COLOR_TEXT);

	/* Live codeword preview for troubleshooting */
	if (w->cl_valid && w->cl_raw)
		pocsag_raw_batch(batch, w->clone.ric, w->clone.addr_cw, w->clone.msg_cw, w->clone.n_words);
	else
		pocsag_encode_batch(batch, w->st.tx_ric, w->st.tx_func, w->st.tx_type, ps);
	o = Put(line, "ADR:");
	o = put_hex8(o, batch[slot]);
	o = Put(o, " F");
	PutInt(o, w->st.tx_ric & 7u);
	Print(6, line, COLOR_DIM);

	o = Put(line, "CW1:");
	if (slot + 1u < POCSAG_BATCH_WORDS && batch[slot + 1u] != POCSAG_IDLE)
		put_hex8(o, batch[slot + 1u]);
	else
		Put(o, "IDLE");
	Print(7, line, COLOR_DIM);

	if (w->tx_status[0]) {
		Print(8, w->tx_status, COLOR_TX);
	} else if (w->cl_valid) {
		/* MATCH: our encoder rebuilds the received codewords bit for bit; DIFF: it does not */
		bool same = pocsag_clone_matches(&w->clone, ps);
		o = Put(line, w->cl_raw ? "RAW " : "ENC ");
		Put(o, same ? "EXACT MATCH" : "DIFF FROM RX");
		Print(8, line, same ? COLOR_RX : COLOR_WARN);
	} else {
		Print(8, "READY (OK=SEND)", COLOR_TX);
	}
	Print(9, "OK:TX *:ED 0:CLN #:NUM", COLOR_DIM);
}

static void draw_input(const Work *w)
{
	char line[24];
	const char *title = (w->in_kind == INPUT_TX_NUM) ? "EDIT NUM MSG" : "ENTER RIC";
	Clear(title, "0-9");

	Print(1, w->in_kind == INPUT_TX_NUM ? "DIGITS (*=- #=SPACE):" : "7-DIGIT RIC (0-2097151):", COLOR_INFO);
	char *o = Put(line, w->in_buf);
	if (w->in_len < w->in_max)
		Put(o, "_");
	PrintBig(50, line, COLOR_ACCENT);
	Print(8, "MENU:SAVE  DOWN:BKSP", COLOR_DIM);
	Print(9, "EXIT:CANCEL", COLOR_DIM);
}

static void start_input(Work *w, uint8_t kind, uint8_t ret_view, uint8_t max_len, const char *init)
{
	w->in_kind = kind;
	w->in_ret_view = ret_view;
	w->in_max = max_len;
	w->in_len = 0;
	while (init && init[w->in_len] && w->in_len < max_len) {
		w->in_buf[w->in_len] = init[w->in_len];
		w->in_len++;
	}
	w->in_buf[w->in_len] = 0;
	w->view = VIEW_INPUT;
	w->redraw = true;
}

static uint32_t parse_u32(const char *s)
{
	uint32_t v = 0;
	while (*s >= '0' && *s <= '9') {
		v = v * 10u + (uint32_t)(*s - '0');
		s++;
	}
	return v & 0x1FFFFFu;
}

/* ---- key handling ---- */
static AppsResult_t key_input(Work *w, KEY_Code_t k)
{
	int d = KEY_Digit(k);

	if (k == KEY_ACT_EXIT) {
		w->view = w->in_ret_view;
		w->redraw = true;
		return APPS_STAY;
	}
	if (k == KEY_ACT_DOWN && w->in_len > 0u) {
		w->in_buf[--w->in_len] = 0;
		w->redraw = true;
		return APPS_STAY;
	}
	if (d >= 0 && w->in_len < w->in_max) {
		w->in_buf[w->in_len++] = (char)('0' + d);
		w->in_buf[w->in_len] = 0;
		w->redraw = true;
		return APPS_STAY;
	}
	if (w->in_kind == INPUT_TX_NUM && w->in_len < w->in_max) {
		if (k == KEY_STAR) {
			w->in_buf[w->in_len++] = '-';
			w->in_buf[w->in_len] = 0;
			w->redraw = true;
			return APPS_STAY;
		}
		if (k == KEY_HASH) {
			w->in_buf[w->in_len++] = ' ';
			w->in_buf[w->in_len] = 0;
			w->redraw = true;
			return APPS_STAY;
		}
	}
	if (k == KEY_ACT_MENU) {
		if (w->in_kind != INPUT_FAV_RIC)
			w->cl_valid = false;
		if (w->in_kind == INPUT_TX_RIC && w->in_len > 0u) {
			w->st.tx_ric = parse_u32(w->in_buf);
			store_save(w);
		} else if (w->in_kind == INPUT_FAV_RIC && w->in_len > 0u) {
			uint32_t ric = parse_u32(w->in_buf);
			pocsag_fav_add_or_update(&w->st, ric, gVfo.freq, 0, w->st.baud, w->st.pol, POCSAG_TYPE_NUM, true);
			store_save(w);
		} else if (w->in_kind == INPUT_TX_NUM) {
			Put(w->tx_custom, w->in_buf);
			w->tx_use_custom = w->in_len > 0u;
		}
		w->view = w->in_ret_view;
		w->redraw = true;
	}
	return APPS_STAY;
}

static AppsResult_t key_tx(Work *w, KEY_Code_t k)
{
	if (k == KEY_ACT_EXIT) {
		w->view = VIEW_LOG;
		w->redraw = true;
		return APPS_STAY;
	}
	if (k == KEY_ACT_UP) {
		w->tx_fld = (uint8_t)((w->tx_fld + TX_FLD_COUNT - 1u) % TX_FLD_COUNT);
		w->redraw = true;
		return APPS_STAY;
	}
	if (k == KEY_ACT_DOWN) {
		w->tx_fld = (uint8_t)((w->tx_fld + 1u) % TX_FLD_COUNT);
		w->redraw = true;
		return APPS_STAY;
	}
	if (k == KEY_1) {
		w->st.preset = (uint8_t)((w->st.preset + 1u) % POCSAG_PRESET_COUNT);
		tune_preset(w);
		store_save(w);
		w->redraw = true;
		return APPS_STAY;
	}
	if (k == KEY_ACT_MENU) {
		do_tx(w);
		return APPS_STAY;
	}
	if (k == KEY_STAR) {
		switch (w->tx_fld) {
		case TX_FLD_RIC: {
			char buf[10];
			put_u32_pad(buf, w->st.tx_ric, 7);
			buf[7] = 0;
			start_input(w, INPUT_TX_RIC, VIEW_TX, 7, buf);
			return APPS_STAY;
		}
		case TX_FLD_FUNC:
			w->cl_valid = false;
			w->st.tx_func = (uint8_t)((w->st.tx_func + 1u) & 3u);
			break;
		case TX_FLD_TYPE:
			w->cl_valid = false;
			w->st.tx_type = (uint8_t)((w->st.tx_type + 1u) % 3u);
			break;
		case TX_FLD_BAUD:
			w->st.baud = (uint8_t)((w->st.baud + 1u) % 3u);
			rx_arm(w);
			break;
		case TX_FLD_POL:
			w->st.pol = w->st.pol ? 0u : 1u;
			rx_arm(w);
			break;
		case TX_FLD_PWR:
			w->st.tx_power = (uint8_t)((w->st.tx_power + 1u) % POCSAG_PWR_COUNT);
			break;
		case TX_FLD_MSG:
			w->cl_valid = false;
			w->tx_use_custom = false;
			w->st.tx_msg_idx++;
			break;
		default:
			break;
		}
		store_save(w);
		w->redraw = true;
		return APPS_STAY;
	}
	if (k == KEY_0 && w->cl_valid) {
		w->cl_raw = !w->cl_raw;
		w->tx_status[0] = 0;
		w->redraw = true;
		return APPS_STAY;
	}
	if (k == KEY_HASH && w->st.tx_type == POCSAG_TYPE_NUM) {
		start_input(w, INPUT_TX_NUM, VIEW_TX, 16, w->tx_use_custom ? w->tx_custom : "");
		return APPS_STAY;
	}
	return APPS_STAY;
}

static AppsResult_t key_favs(Work *w, KEY_Code_t k)
{
	uint8_t cnt = pocsag_fav_count(&w->st);

	if (k == KEY_ACT_EXIT) {
		w->view = VIEW_LOG;
		w->redraw = true;
		return APPS_STAY;
	}
	if (k == KEY_ACT_UP && cnt > 0u) {
		w->fav_sel = (uint8_t)((w->fav_sel + cnt - 1u) % cnt);
		w->redraw = true;
		return APPS_STAY;
	}
	if (k == KEY_ACT_DOWN && cnt > 0u) {
		w->fav_sel = (uint8_t)((w->fav_sel + 1u) % cnt);
		w->redraw = true;
		return APPS_STAY;
	}
	if (k == KEY_ACT_MENU && cnt > 0u) {
		pocsag_fav_toggle_filter(&w->st, w->fav_sel);
		store_save(w);
		w->redraw = true;
		return APPS_STAY;
	}
	if (k == KEY_6 || k == KEY_STAR) {
		w->st.filter_mode = w->st.filter_mode ? 0u : 1u;
		store_save(w);
		w->redraw = true;
		return APPS_STAY;
	}
	if (k == KEY_1) {
		start_input(w, INPUT_FAV_RIC, VIEW_FAVS, 7, "");
		return APPS_STAY;
	}
	if (k == KEY_2 && cnt > 0u) {
		const PocsagFav_t *f = &w->st.favs[w->fav_sel];
		w->st.tx_ric  = f->ric;
		w->st.tx_func = f->func;
		w->st.tx_type = f->type;
		w->st.baud    = f->baud;
		w->st.pol     = f->pol;
		w->cl_valid = false;
		w->tx_use_custom = false;
		w->tx_status[0] = 0;
		rx_arm(w);
		store_save(w);
		w->view = VIEW_TX;
		w->redraw = true;
		return APPS_STAY;
	}
	if (k == KEY_0 && cnt > 0u) {
		pocsag_fav_remove(&w->st, w->fav_sel);
		cnt = pocsag_fav_count(&w->st);
		if (w->fav_sel >= cnt && cnt > 0u)
			w->fav_sel = (uint8_t)(cnt - 1u);
		store_save(w);
		w->redraw = true;
		return APPS_STAY;
	}
	return APPS_STAY;
}

static AppsResult_t key_detail(Work *w, KEY_Code_t k)
{
	if (k == KEY_ACT_EXIT) {
		w->view = VIEW_LOG;
		w->redraw = true;
		return APPS_STAY;
	}
	if (w->log_sel >= w->log_n)
		return APPS_STAY;

	const PocsagMsg_t *m = &w->log[w->log_sel];
	if (k == KEY_STAR) {
		w->det_mode = w->det_mode ? 0u : 1u;
		w->redraw = true;
		return APPS_STAY;
	}
	if (k == KEY_1) {
		pocsag_fav_add_or_update(&w->st, m->ric, m->freq, m->func, m->baud, m->pol, m->type, true);
		store_save(w);
		w->redraw = true;
		return APPS_STAY;
	}
	if (k == KEY_2) {
		w->st.tx_ric  = m->ric;
		w->st.tx_func = m->func;
		w->st.tx_type = m->type;
		w->st.baud    = m->baud;
		w->st.pol     = m->pol;
		w->tx_status[0] = 0;
		/* decoded payload into the editable MSG, raw codewords kept for an exact clone */
		w->tx_custom[0] = 0;
		if (m->type == POCSAG_TYPE_NUM)
			pocsag_decode_num(m->msg_cw, m->n_words, w->tx_custom, sizeof w->tx_custom);
		else if (m->type == POCSAG_TYPE_ALPHA)
			pocsag_decode_alpha(m->msg_cw, m->n_words, w->tx_custom, sizeof w->tx_custom);
		w->tx_use_custom = w->tx_custom[0] != 0;
		memcpy(&w->clone, m, sizeof w->clone);
		w->cl_valid = true;
		w->cl_raw = true;
		if (m->freq && m->freq != gVfo.freq) {
			w->st.preset = POCSAG_PRESET_VFO;
			APP_HoldSaves(true);
			APP_TuneFreq(m->freq);
			RADIO_Apply();
		}
		rx_arm(w);
		store_save(w);
		w->view = VIEW_TX;
		w->redraw = true;
		return APPS_STAY;
	}
	return APPS_STAY;
}

static AppsResult_t key_log(Work *w, KEY_Code_t k)
{
	if (k == KEY_ACT_EXIT)
		return APPS_EXIT;
	if (k == KEY_ACT_UP && w->log_n > 0u) {
		w->log_sel = (uint8_t)((w->log_sel + w->log_n - 1u) % w->log_n);
		w->redraw = true;
		return APPS_STAY;
	}
	if (k == KEY_ACT_DOWN && w->log_n > 0u) {
		w->log_sel = (uint8_t)((w->log_sel + 1u) % w->log_n);
		w->redraw = true;
		return APPS_STAY;
	}
	if (k == KEY_ACT_MENU && w->log_n > 0u) {
		w->det_mode = (w->log[w->log_sel].type == POCSAG_TYPE_ALPHA) ? 1u : 0u;
		w->view = VIEW_DETAIL;
		w->redraw = true;
		return APPS_STAY;
	}
	if (k == KEY_1) {
		w->st.preset = (uint8_t)((w->st.preset + 1u) % POCSAG_PRESET_COUNT);
		tune_preset(w);
		store_save(w);
		w->redraw = true;
		return APPS_STAY;
	}
	if (k == KEY_2) {
		w->tx_status[0] = 0;
		w->view = VIEW_TX;
		w->redraw = true;
		return APPS_STAY;
	}
	if (k == KEY_3) {
		w->view = VIEW_FAVS;
		w->redraw = true;
		return APPS_STAY;
	}
	if (k == KEY_4) {
		w->st.baud = (uint8_t)((w->st.baud + 1u) % 3u);
		rx_arm(w);
		store_save(w);
		w->redraw = true;
		return APPS_STAY;
	}
	if (k == KEY_5) {
		w->st.pol = w->st.pol ? 0u : 1u;
		rx_arm(w);
		store_save(w);
		w->redraw = true;
		return APPS_STAY;
	}
	if (k == KEY_6) {
		w->st.filter_mode = w->st.filter_mode ? 0u : 1u;
		store_save(w);
		w->redraw = true;
		return APPS_STAY;
	}
	if (k == KEY_7) {
		w->st.beep_on = w->st.beep_on ? 0u : 1u;
		store_save(w);
		w->redraw = true;
		return APPS_STAY;
	}
	if (k == KEY_8) {
		w->st.bg_listen = w->st.bg_listen ? 0u : 1u;
		store_save(w);
		w->redraw = true;
		return APPS_STAY;
	}
	if (k == KEY_0) {
		w->log_n = 0;
		w->log_sel = 0;
		w->syncs = 0;
		w->rx_count = 0;
		w->redraw = true;
		return APPS_STAY;
	}
	return APPS_STAY;
}

/* ---- app lifecycle ---- */
static void disarm(Work *w)
{
	modem_off();
	if (w->vfo_saved) {
		gVfo.power   = w->orig_power;
		gVfo.narrow  = w->orig_narrow;
		gVfo.mod     = w->orig_mod;
		gVfo.rx_tone = w->orig_rx_tone;
		gVfo.tx_tone = w->orig_tx_tone;
		APP_HoldSaves(false);
		RADIO_Apply();
	}
	free(w);
	s_w = 0;
}

static void behind(bool run)
{
	if (!s_w)
		return;
	if (!run) {
		modem_off();
		return;
	}
	rx_poll(s_w);
}

static void enter(void)
{
	s_mode = gAppMode ? 1u : 0u;
	if (!s_w) {
		Work *w = (Work *)malloc(sizeof *w);
		if (!w)
			return;
		memset(w, 0, sizeof *w);
		store_load(w);
		pocsag_rx_init(&w->rx_dec);
		w->orig_freq    = gVfo.freq;
		w->orig_power   = gVfo.power;
		w->orig_narrow  = gVfo.narrow;
		w->orig_mod     = gVfo.mod;
		w->orig_rx_tone = gVfo.rx_tone;
		w->orig_tx_tone = gVfo.tx_tone;
		w->vfo_saved    = true;
		s_w = w;
		if (!s_mode)
			tune_preset(w);
		else
			rx_arm(w);
	} else {
		rx_arm(s_w);
	}
	s_w->in_fg = true;
	s_w->redraw = true;
}

static AppsResult_t key(KEY_Code_t k)
{
	if (!s_w)
		return k == KEY_ACT_EXIT ? APPS_EXIT : APPS_STAY;

	switch (s_w->view) {
	case VIEW_DETAIL: return key_detail(s_w, k);
	case VIEW_FAVS:   return key_favs(s_w, k);
	case VIEW_TX:     return key_tx(s_w, k);
	case VIEW_INPUT:  return key_input(s_w, k);
	default:          return key_log(s_w, k);
	}
}

static AppsResult_t tick(bool full)
{
	if (!s_w) {
		if (full) {
			Clear("POCSAG", "ERR");
			Print(4, "OUT OF MEMORY", COLOR_WARN);
		}
		return APPS_STAY;
	}
	rx_poll(s_w);
	if (full || s_w->redraw) {
		s_w->redraw = false;
		switch (s_w->view) {
		case VIEW_DETAIL: draw_detail(s_w); break;
		case VIEW_FAVS:   draw_favs(s_w);   break;
		case VIEW_TX:     draw_tx(s_w);     break;
		case VIEW_INPUT:  draw_input(s_w);  break;
		default:          draw_log(s_w);    break;
		}
	}
	return APPS_STAY;
}

static void leave(void)
{
	if (!s_w)
		return;
	s_w->in_fg = false;
	if ((s_mode || s_w->st.bg_listen) && APP_Background(behind))
		return;
	disarm(s_w);
}

USER_APP_RX("POCSAG", enter, key, tick, leave,
	"UP/DN SCROLL\nMENU  DETAIL/SEND\n1     FREQ PRESET\n2     TX TESTER\n3     FAVS/FILTER\n4     BAUD 512/12/24\n5     POL NORM/INV\n6     ALL/FILTER\n7     ALERT BEEP\n8     BG LISTEN\n0     CLEAR LOG\nEXIT  LEAVE/BG");
