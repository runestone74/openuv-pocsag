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
void *malloc(size_t n);
void  free(void *p);
#include "store/calib.h"
#include "pocsag.h"
#include "store.h"

#define APP_MODE    1
#define APP_VERSION "1.5"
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

#define LOG_MAX       16u
#define RX_TIMEOUT    600u  /* ms before flushing partial/ended batch */
#define RX_CAP_BYTES  2048u /* 11-bit BK4819v3 REG_5D max = 1024 words = up to 30 consecutive batches */
#define RX_CAP_WORDS  (RX_CAP_BYTES / 2u)
#define RX_FULL_WORDS 2u    /* RX FIFO almost-full threshold (2 words = 4 bytes = 1 codeword) */
#define RX_FIFO_DEPTH 8u    /* BK4819 physical RX FIFO depth in 16-bit words */

enum {
	VIEW_LOG = 0,
	VIEW_DETAIL,
	VIEW_FAVS,
	VIEW_TX,
	VIEW_INPUT,
	VIEW_HELP,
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
	uint8_t       help_pg;
	bool          dirty;      /* settings changed, not yet saved */
	uint8_t       help_ret;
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

	/* BK4819 RX FIFO state (multi-batch streaming) */
	uint16_t      rx_raw[POCSAG_BATCH_WORDS * 2u];
	uint8_t       rx_n;
	uint16_t      rx_total;
	bool          rx_sync;
	bool          rx_in;
	bool          beep_pend;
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

/* HH:MM (secs false) or HH:MM:SS from milliseconds */
static char *put_clock(char *o, uint32_t ms, bool secs)
{
	uint32_t s = ms / 1000u;

	o = put_u32_pad(o, (s / 3600u) % 100u, 2);
	*o++ = ':';
	o = put_u32_pad(o, s / 60u % 60u, 2);
	if (secs) {
		*o++ = ':';
		o = put_u32_pad(o, s % 60u, 2);
	}
	*o = 0;
	return o;
}

/* a message's text as NUM or ALPHA, upper case ("TONE" for a tone page) */
static void msg_text(const PocsagMsg_t *m, char *out, uint8_t len, bool alpha)
{
	if (m->type == POCSAG_TYPE_TONE)
		Put(out, "TONE");
	else if (alpha)
		pocsag_decode_alpha(m->msg_cw, m->n_words, out, len);
	else
		pocsag_decode_num(m->msg_cw, m->n_words, out, len);
	to_upper(out);
}

static const char *tx_payload_str(const Work *w)
{
	if (w->st.tx_type == POCSAG_TYPE_TONE)
		return "(TONE ONLY)";
	if (w->tx_use_custom && w->tx_custom[0])
		return w->tx_custom;
	if (w->st.tx_use_msg && w->st.tx_msg[0])
		return w->st.tx_msg;
	return w->st.tx_type == POCSAG_TYPE_NUM ? "12345" : "TEST N0CALL";
}

/* the message the numeric editor starts from */
static const char *tx_msg_edit(const Work *w)
{
	if (w->tx_use_custom)
		return w->tx_custom;
	return w->st.tx_use_msg ? w->st.tx_msg : "";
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

/* OpenUV takes one save per app every 5 s: mark dirty here, write from tick() and leave() */
static void store_save(Work *w)
{
	w->dirty = true;
}

static void store_flush(Work *w)
{
	const StorageFeature_t *s = get_store();
	uint8_t buf[POCSAG_STORE_BYTES];

	if (w->dirty && s && pocsag_store_serialize(&w->st, buf) && s->save(POCSAG_STORE_KEY, buf, sizeof buf))
		w->dirty = false;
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
	w->rx_total = 0;
	w->rx_sync = false;
}

/* direct 2-FSK, no CRC, FIFO almost full at RX_FULL_WORDS; len in bytes (1..2048), 11-bit REG_5D = len - 1 */
static void modem_set(uint8_t baud, uint32_t sync, uint16_t len)
{
	uint16_t n = (uint16_t)((len - 1u) & 0x7FFu);

	BK4819_WriteRegister(BK4819_REG_70, 0x00E0u);
	BK4819_WriteRegister(BK4819_REG_72, pocsag_reg72(baud));
	BK4819_WriteRegister(BK4819_REG_58, baud == POCSAG_BAUD_2400 ? 0x0309u : 0x0301u);
	BK4819_WriteRegister(BK4819_REG_5A, (uint16_t)(sync >> 16));
	BK4819_WriteRegister(BK4819_REG_5B, (uint16_t)sync);
	BK4819_WriteRegister(BK4819_REG_5C, 0x5625u);
	BK4819_WriteRegister(BK4819_REG_5D, (uint16_t)(((n & 0xFFu) << 8) | ((n >> 8) << 5)));
	BK4819_WriteRegister(BK4819_REG_5E, (uint16_t)((64u << 3) | RX_FULL_WORDS));
}

static void rx_arm(Work *w)
{
	modem_set(w->st.baud, w->st.pol ? POCSAG_SYNC_INV : POCSAG_SYNC, RX_CAP_BYTES);
	BK4819_WriteRegister(BK4819_REG_3F, (uint16_t)(BK4819_ReadRegister(BK4819_REG_3F) | RX_FLAGS));
	rx_restart(w);
}

static bool rx_armed(void)
{
	return (BK4819_ReadRegister(BK4819_REG_3F) & RX_FLAGS) == RX_FLAGS &&
	       (BK4819_ReadRegister(BK4819_REG_58) & 1u) != 0u &&
	       (BK4819_ReadRegister(BK4819_REG_70) & 0x0080u) != 0u;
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

	if (!pocsag_filter_match(&w->st, msg->ric))
		return;

	/* One row per RIC; identical repeats within 15 s refresh timestamp without recounting or double-beeping */
	bool dup = false;
	int old = pocsag_log_put(w->log, &w->log_n, LOG_MAX, msg, gAppsUptimeMs, &dup);
	if (old == (int)w->log_sel)
		w->log_sel = 0;
	else if ((old < 0 || old > (int)w->log_sel) && w->log_sel + 1u < w->log_n)
		w->log_sel++;
	w->redraw = true;
	if (dup)
		return;

	/* Wake screen / LED / envelope */
	APP_Notify();

	/* Main screen bottom banner when running as MODULATION -> POCSAG */
	if (s_mode) {
		char banner[22];
		char txt[24];
		char *o = banner;

		o = put_u32_pad(o, msg->ric, 7);
		*o++ = ' ';
		msg_text(msg, txt, 14, msg->type == POCSAG_TYPE_ALPHA);
		Put(o, txt);
		APP_ModeSay(banner, COLOR_RX);
	}

	/* Defer alert beep until RX burst ends so BK4819 beep never interrupts Batch 2+ */
	if (w->st.beep_on)
		w->beep_pend = true;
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
		w->rx_total = 0;
		w->rx_sync = false;
		w->rx_ms = RX_TIMEOUT;
		w->redraw = true;
	}
	if (f & (FLAG_FULL | FLAG_DONE)) {
		uint16_t rem = w->rx_total < RX_CAP_WORDS ? (uint16_t)(RX_CAP_WORDS - w->rx_total) : 0u;
		uint8_t nread = (f & FLAG_DONE)
			? (uint8_t)(rem < RX_FIFO_DEPTH ? rem : RX_FIFO_DEPTH)
			: (uint8_t)(rem < RX_FULL_WORDS ? rem : RX_FULL_WORDS);
		bool restarted = false;

		while (nread--) {
			uint16_t wd = BK4819_ReadRegister(BK4819_REG_5F);
			w->rx_total++;
			w->rx_raw[w->rx_n++] = wd;
			if (!w->rx_sync) {
				if (w->rx_n >= POCSAG_BATCH_WORDS * 2u) {
					uint32_t batch[POCSAG_BATCH_WORDS];
					pocsag_unpack_rx_words(batch, w->rx_raw, w->st.pol);
					pocsag_rx_batch(&w->rx_dec, batch, gVfo.freq, w->st.baud, w->st.pol, on_pocsag_msg, w);
					w->rx_n = 0;
					w->rx_sync = true;
				}
			} else if (w->rx_n >= 2u) {
				if (pocsag_sync_match(w->rx_raw[0], w->rx_raw[1], w->st.pol)) {
					w->syncs++;
					w->rx_sync = false;
					w->rx_n = 0;
					w->rx_ms = RX_TIMEOUT;
					w->redraw = true;
				} else {
					pocsag_rx_flush(&w->rx_dec, on_pocsag_msg, w);
					rx_restart(w);
					restarted = true;
					break;
				}
			}
		}
		if (!restarted) {
			if ((f & FLAG_DONE) || w->rx_total >= RX_CAP_WORDS) {
				pocsag_rx_flush(&w->rx_dec, on_pocsag_msg, w);
				rx_restart(w);
			} else {
				w->rx_in = true;
				w->rx_ms = RX_TIMEOUT;
			}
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
	if (!w->rx_in && w->beep_pend) {
		w->beep_pend = false;
		RADIO_Beep(1800u, 70u);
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

	/* Minimal bench power: keep calibrated LOW PA bias above turn-on, PACTL=1 (bit 7), min PA Gain1/2 (0) */
	if (w->st.tx_power == POCSAG_PWR_BENCH) {
		uint16_t r36 = BK4819_ReadRegister(BK4819_REG_36);
		BK4819_WriteRegister(BK4819_REG_36, (uint16_t)((r36 & 0xFF00u) | 0xC0u));
	}

	/* Mute mic and configure flat 2-FSK deviation (~4.5 kHz) */
	BK4819_WriteRegister(BK4819_REG_7D, (uint16_t)(BK4819_ReadRegister(BK4819_REG_7D) & ~0x1Fu));
	r40 = BK4819_ReadRegister(REG_40);
	r2b = BK4819_ReadRegister(REG_2B);
	BK4819_WriteRegister(REG_40, (uint16_t)((r40 & 0xF000u) | 1300u));
	BK4819_WriteRegister(REG_2B, 5u);

	/* BK4819 2-FSK TX is inverted vs POCSAG NORM: 0x55555555 for NORM, 0xAAAAAAAA for INV */
	modem_set(w->st.baud, w->st.pol ? 0xAAAAAAAAu : 0x55555555u, (uint16_t)(POCSAG_TX_FIFO_WORDS * 2u));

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
	char line[24];
	char *o;

	Clear("POCSAG", w->st.pol ? "INV" : "NORM");

	/* Row 0: Frequency + Preset + Sync count */
	o = put_freq_short(line, gVfo.freq);
	*o++ = ' ';
	o = Put(o, pocsag_preset_name(w->st.preset));
	o = Put(o, " S:");
	PutInt(o, w->syncs % 1000u);
	Print(0, line, COLOR_ACCENT);

	/* Row 1: Filter count + Beep + BG status */
	o = PutInt(line, pocsag_baud_bps(w->st.baud));
	o = Put(o, w->st.filter_mode ? " FILTER" : " ALL");
	o = Put(o, w->st.beep_on ? " BP:ON" : " BP:OF");
	Put(o, w->st.bg_listen ? " BG:ON" : " BG:OF");
	Print(1, line, COLOR_INFO);

	/* Rows 2..8: Messages (7 visible rows) */
	if (w->log_n == 0u) {
		Print(2, "LISTENING...", COLOR_DIM);
	} else {
		uint8_t top = w->log_sel >= 7u ? (uint8_t)(w->log_sel - 6u) : 0u;
		for (uint8_t r = 0; r < 7u; r++) {
			uint8_t idx = (uint8_t)(top + r);
			if (idx >= w->log_n)
				break;
			const PocsagMsg_t *m = &w->log[idx];
			char txt[16];
			o = line;
			*o++ = (idx == w->log_sel) ? '>' : ' ';
			o = put_u32_pad(o, m->ric, 7);
			*o++ = ' ';
			if (m->count > 1u) {
				*o++ = 'X';
				o = PutInt(o, m->count);
				*o++ = ' ';
			}
			msg_text(m, txt, (uint8_t)(line + 22 - o), m->type == POCSAG_TYPE_ALPHA);
			Put(o, txt);
			Print(2 + r, line, idx == w->log_sel ? COLOR_RX : COLOR_TEXT);
		}
	}
	Print(9, "A/B: MANUAL  OK:DET", COLOR_DIM);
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
	o = Put(o, " X");
	PutInt(o, m->count);
	Print(2, line, COLOR_INFO);

	/* Decoded message wrapped across rows 3..5 (up to 63 chars) */
	msg_text(m, txt, sizeof txt, w->det_mode);
	{
		const char *p = txt;
		for (int r = 3; r < 6; r++) {
			uint8_t k = 0;
			while (k < 21u && *p)
				line[k++] = *p++;
			line[k] = 0;
			Print(r, line, COLOR_RX);
		}
	}

	/* Raw hex codewords for troubleshooting */
	o = Put(line, "ADR:");
	put_hex8(o, m->addr_cw);
	Print(6, line, COLOR_DIM);
	o = Put(line, "M:");
	o = put_hex8(o, m->n_words ? m->msg_cw[0] : POCSAG_IDLE);
	*o++ = ' ';
	put_hex8(o, m->n_words > 1u ? m->msg_cw[1] : POCSAG_IDLE);
	Print(7, line, COLOR_DIM);

	{
		uint32_t age = (gAppsUptimeMs - m->rx_ms) / 1000u;
		o = Put(line, "UP ");
		o = put_clock(o, m->rx_ms, true);
		o = Put(o, " AGE ");
		o = PutInt(o, (int)(age / 60u));
		*o++ = 'M';
		o = PutInt(o, (int)(age % 60u));
		Put(o, "S");
		Print(8, line, COLOR_INFO);
	}
	Print(9, "1:FAV 2:TX *:NUM/ALP", COLOR_DIM);
}

static void draw_favs(const Work *w)
{
	char line[24];
	char *o;
	uint8_t cnt = pocsag_fav_count(&w->st);

	Clear("FAVORITES", w->st.filter_mode ? "FILTER" : "ALL");

	if (cnt == 0u) {
		Print(2, "NO FAVORITES (1=ADD)", COLOR_DIM);
	} else {
		uint8_t top = w->fav_sel >= 7u ? (uint8_t)(w->fav_sel - 6u) : 0u;
		for (uint8_t r = 0; r < 7u; r++) {
			uint8_t idx = (uint8_t)(top + r);
			if (idx >= cnt)
				break;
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
	}
	Print(9, "OK:FLT 1:ADD 2:TX 0:D", COLOR_DIM);
}

/* one TX field: '>' on the selected one */
static char *fld(char *o, const Work *w, uint8_t f, const char *label)
{
	*o++ = w->tx_fld == f ? '>' : ' ';
	return Put(o, label);
}

static void draw_tx(const Work *w)
{
	char line[24];
	char *o;
	uint32_t batch[POCSAG_BATCH_WORDS];
	uint8_t slot = (uint8_t)((w->st.tx_ric & 7u) * 2u);
	const char *ps = tx_payload_str(w);

	Clear(w->cl_valid ? (w->cl_raw ? "TX CLONE" : "TX RE-ENC") : "POCSAG TX", pocsag_pwr_name(w->st.tx_power));
	o = put_freq_short(line, gVfo.freq);
	*o++ = ' ';
	Put(o, pocsag_preset_name(w->st.preset));
	Print(0, line, COLOR_INFO);

	o = fld(line, w, TX_FLD_RIC, "RIC ");
	put_u32_pad(o, w->st.tx_ric, 7);
	o[7] = 0;
	Print(1, line, COLOR_TEXT);
	o = fld(line, w, TX_FLD_FUNC, "FUNC ");
	*o++ = (char)('0' + w->st.tx_func);
	o = fld(o, w, TX_FLD_TYPE, "TYPE ");
	Put(o, w->st.tx_type == POCSAG_TYPE_ALPHA ? "ALP" : w->st.tx_type == POCSAG_TYPE_TONE ? "TON" : "NUM");
	Print(2, line, COLOR_TEXT);
	o = fld(line, w, TX_FLD_BAUD, "BAUD ");
	o = PutInt(o, pocsag_baud_bps(w->st.baud));
	o = fld(o, w, TX_FLD_POL, w->st.pol ? "INV" : "NORM");
	Print(3, line, COLOR_TEXT);
	o = fld(line, w, TX_FLD_PWR, "PWR ");
	Put(o, pocsag_pwr_name(w->st.tx_power));
	Print(4, line, COLOR_WARN);
	o = fld(line, w, TX_FLD_MSG, "MSG ");
	for (uint8_t k = 0; ps[k] && o < line + 21; k++)
		*o++ = ps[k];
	*o = 0;
	Print(5, line, COLOR_ACCENT);

	/* the codewords that will be sent */
	if (w->cl_valid && w->cl_raw)
		pocsag_raw_batch(batch, w->clone.ric, w->clone.addr_cw, w->clone.msg_cw, w->clone.n_words);
	else
		pocsag_encode_batch(batch, w->st.tx_ric, w->st.tx_func, w->st.tx_type, ps);
	o = Put(line, "ADR:");
	put_hex8(o, batch[slot]);
	Print(6, line, COLOR_DIM);
	o = Put(line, "CW1:");
	put_hex8(o, slot + 1u < POCSAG_BATCH_WORDS ? batch[slot + 1u] : POCSAG_IDLE);
	Print(7, line, COLOR_DIM);

	if (w->tx_status[0]) {
		Print(8, w->tx_status, COLOR_TX);
	} else if (w->cl_valid) {
		/* EXACT MATCH: our encoder rebuilds the received codewords bit for bit */
		bool same = pocsag_clone_matches(&w->clone, ps);
		o = Put(line, w->cl_raw ? "RAW " : "ENC ");
		Put(o, same ? "EXACT MATCH" : "DIFF FROM RX");
		Print(8, line, same ? COLOR_RX : COLOR_WARN);
	} else {
		Print(8, "MENU = SEND", COLOR_TX);
	}
	Print(9, "A/B: MANUAL", COLOR_DIM);
}

static void draw_input(const Work *w)
{
	char line[24];
	const char *title = (w->in_kind == INPUT_TX_NUM) ? "EDIT NUM MSG" : "ENTER RIC";
	Clear(title, "0-9");

	char *o = Put(line, w->in_buf);
	if (w->in_len < w->in_max)
		Put(o, "_");
	PrintBig(50, line, COLOR_ACCENT);
	Print(9, "MENU OK DN DEL EXIT", COLOR_DIM);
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

/* ---- A/B manual: one packed string, 9 lines a page ---- */
static const char HELP[] =
	"RX LOG\nRIC [XN] MESSAGE\nMENU DETAIL\n1 VFO/SE1/SE2/DAP\n2 TX  3 FAVORITES\n4 BAUD 5 POLARITY\n6 ALL/FILTER\n7 BEEP  8 BG\n0 CLEAR\n"
	"DETAIL\nUPTIME, AGE, HEX\n* NUM/ALPHA\n1 SAVE FAV+MSG\n2 CLONE TO TX\nTX 0: RAW/RE-ENC\nEXACT MATCH = 1:1\n\n\n"
	"FAVORITES (8)\nMENU FILTER ID\n1 ADD RIC\n2 TX WITH SAVED MSG\n  (LAST 2 MSGS)\n6 ALL/FILTER\n0 DELETE\n\n\n"
	"TX\nUP/DN FIELD\n* EDIT/CYCLE\n* ON MSG/#: EDIT NUM\nMENU SEND\n3 SAVE FAV+MSG\nPWR BENCH=MIN\n  DEFAULT\n\n"
	"BACKGROUND\nMODULATION->POCSAG\n  OR BG:ON + EXIT\nNEW MSG: SCREEN,\n  LED, BANNER, BEEP\nTX ONLY WHERE\n  LICENSED\n\n\n";
#define HELP_PAGES 5u

static void draw_help(const Work *w)
{
	const char *p = HELP;
	char line[22], right[6];
	uint8_t n = 0, r = 0, k;

	while (n < w->help_pg * 9u && *p)
		if (*p++ == '\n')
			n++;
	right[0] = (char)('1' + w->help_pg);
	right[1] = '/';
	right[2] = (char)('0' + HELP_PAGES);
	right[3] = 0;
	Clear("MANUAL", right);
	for (; r < 9u; r++) {
		for (k = 0; *p && *p != '\n' && k < 21u; k++)
			line[k] = *p++;
		line[k] = 0;
		if (*p == '\n')
			p++;
		Print(r, line, r ? COLOR_TEXT : COLOR_ACCENT);
	}
	Print(9, "UP/DN PAGE A/B EXIT", COLOR_DIM);
}

/* ---- key handling ---- */
static AppsResult_t key_input(Work *w, KEY_Code_t k)
{
	int d = KEY_Digit(k);

	if (k == KEY_ACT_EXIT) {
		w->view = w->in_ret_view;
		return APPS_STAY;
	}
	if (k == KEY_ACT_DOWN && w->in_len > 0u) {
		w->in_buf[--w->in_len] = 0;
		return APPS_STAY;
	}
	{
		char ch = d >= 0 ? (char)('0' + d) : w->in_kind != INPUT_TX_NUM ? 0 : k == KEY_STAR ? '-' : k == KEY_HASH ? ' ' : 0;
		if (ch) {
			if (w->in_len < w->in_max) {
				w->in_buf[w->in_len++] = ch;
				w->in_buf[w->in_len] = 0;
			}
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
			pocsag_store_set_msg(&w->st, w->in_buf);   /* kept in flash across power cycles */
			store_save(w);
		}
		w->view = w->in_ret_view;
	}
	return APPS_STAY;
}

/* A message into TX: all fields, its text into MSG and its raw codewords for an exact clone */
static void load_tx(Work *w, const PocsagMsg_t *m)
{
	w->st.tx_ric  = m->ric;
	w->st.tx_func = m->func;
	w->st.tx_type = m->type;
	w->st.baud    = m->baud;
	w->st.pol     = m->pol;
	w->tx_status[0] = 0;
	msg_text(m, w->tx_custom, sizeof w->tx_custom, m->type == POCSAG_TYPE_ALPHA);
	w->tx_use_custom = m->type != POCSAG_TYPE_TONE && w->tx_custom[0];
	pocsag_store_set_msg(&w->st, w->tx_use_custom ? w->tx_custom : "");
	memcpy(&w->clone, m, sizeof w->clone);
	w->cl_valid = m->addr_cw != 0;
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
}

/* RIC + settings into Favorites and the codewords into a saved message (flash) */
static void save_fav(Work *w, uint32_t ric, uint32_t freq, uint8_t func, uint8_t type,
                     uint32_t addr_cw, const uint32_t *cw, uint8_t n)
{
	pocsag_fav_add_or_update(&w->st, ric, freq, func, w->st.baud, w->st.pol, type, true);
	pocsag_saved_put(&w->st, ric, addr_cw, cw, n);
	Put(w->tx_status, "SAVED TO FAVS");
	store_save(w);
}

static AppsResult_t key_tx(Work *w, KEY_Code_t k)
{
	if (k == KEY_ACT_EXIT) {
		w->view = VIEW_LOG;
		return APPS_STAY;
	}
	if (k == KEY_ACT_UP) {
		w->tx_fld = (uint8_t)((w->tx_fld + TX_FLD_COUNT - 1u) % TX_FLD_COUNT);
		return APPS_STAY;
	}
	if (k == KEY_ACT_DOWN) {
		w->tx_fld = (uint8_t)((w->tx_fld + 1u) % TX_FLD_COUNT);
		return APPS_STAY;
	}
	if (k == KEY_1) {
		w->st.preset = (uint8_t)((w->st.preset + 1u) % POCSAG_PRESET_COUNT);
		tune_preset(w);
		store_save(w);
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
			if (w->st.tx_type == POCSAG_TYPE_NUM) {
				start_input(w, INPUT_TX_NUM, VIEW_TX, POCSAG_TX_MSG_MAX, tx_msg_edit(w));
				return APPS_STAY;
			}
			w->cl_valid = false;
			w->tx_use_custom = false;
			w->st.tx_use_msg = 0u;
			break;
		default:
			break;
		}
		store_save(w);
		return APPS_STAY;
	}
	if (k == KEY_3) {
		uint32_t b[POCSAG_BATCH_WORDS];
		uint8_t slot = (uint8_t)((w->st.tx_ric & 7u) * 2u), n;

		if (w->cl_valid && w->cl_raw)
			n = pocsag_raw_batch(b, w->clone.ric, w->clone.addr_cw, w->clone.msg_cw, w->clone.n_words);
		else
			n = pocsag_encode_batch(b, w->st.tx_ric, w->st.tx_func, w->st.tx_type, tx_payload_str(w));
		save_fav(w, w->st.tx_ric, gVfo.freq, w->st.tx_func, w->st.tx_type, b[slot], &b[slot + 1u],
		         (uint8_t)(n - slot - 1u));
		return APPS_STAY;
	}
	if (k == KEY_0 && w->cl_valid) {
		w->cl_raw = !w->cl_raw;
		w->tx_status[0] = 0;
		return APPS_STAY;
	}
	if (k == KEY_HASH && w->st.tx_type == POCSAG_TYPE_NUM) {
		start_input(w, INPUT_TX_NUM, VIEW_TX, POCSAG_TX_MSG_MAX, tx_msg_edit(w));
		return APPS_STAY;
	}
	return APPS_STAY;
}

static AppsResult_t key_favs(Work *w, KEY_Code_t k)
{
	uint8_t cnt = pocsag_fav_count(&w->st);

	if (k == KEY_ACT_EXIT) {
		w->view = VIEW_LOG;
		return APPS_STAY;
	}
	if (k == KEY_ACT_UP && cnt > 0u) {
		w->fav_sel = (uint8_t)((w->fav_sel + cnt - 1u) % cnt);
		return APPS_STAY;
	}
	if (k == KEY_ACT_DOWN && cnt > 0u) {
		w->fav_sel = (uint8_t)((w->fav_sel + 1u) % cnt);
		return APPS_STAY;
	}
	if (k == KEY_ACT_MENU && cnt > 0u) {
		pocsag_fav_toggle_filter(&w->st, w->fav_sel);
		store_save(w);
		return APPS_STAY;
	}
	if (k == KEY_6 || k == KEY_STAR) {
		w->st.filter_mode = w->st.filter_mode ? 0u : 1u;
		store_save(w);
		return APPS_STAY;
	}
	if (k == KEY_1) {
		start_input(w, INPUT_FAV_RIC, VIEW_FAVS, 7, "");
		return APPS_STAY;
	}
	if (k == KEY_2 && cnt > 0u) {
		const PocsagFav_t *f = &w->st.favs[w->fav_sel];
		PocsagMsg_t m;
		int s = pocsag_saved_find(&w->st, f->ric);

		memset(&m, 0, sizeof m);
		m.ric = f->ric;
		m.freq = f->freq;
		m.func = f->func;
		m.type = f->type;
		m.baud = f->baud;
		m.pol = f->pol;
		if (s >= 0) {
			const PocsagSaved_t *sv = &w->st.saved[s];
			m.addr_cw = sv->addr_cw;
			m.n_words = sv->cw[0] == POCSAG_IDLE ? 0u : sv->n;
			memcpy(m.msg_cw, sv->cw, sizeof sv->cw);
		}
		load_tx(w, &m);
		return APPS_STAY;
	}
	if (k == KEY_0 && cnt > 0u) {
		pocsag_fav_remove(&w->st, w->fav_sel);
		cnt = pocsag_fav_count(&w->st);
		if (w->fav_sel >= cnt && cnt > 0u)
			w->fav_sel = (uint8_t)(cnt - 1u);
		store_save(w);
		return APPS_STAY;
	}
	return APPS_STAY;
}

static AppsResult_t key_detail(Work *w, KEY_Code_t k)
{
	if (k == KEY_ACT_EXIT) {
		w->view = VIEW_LOG;
		return APPS_STAY;
	}
	if (w->log_sel >= w->log_n)
		return APPS_STAY;

	const PocsagMsg_t *m = &w->log[w->log_sel];
	if (k == KEY_STAR) {
		w->det_mode = w->det_mode ? 0u : 1u;
		return APPS_STAY;
	}
	if (k == KEY_1) {
		w->st.baud = m->baud;
		w->st.pol = m->pol;
		save_fav(w, m->ric, m->freq, m->func, m->type, m->addr_cw, m->msg_cw, m->n_words);
		return APPS_STAY;
	}
	if (k == KEY_2) {
		load_tx(w, m);
		return APPS_STAY;
	}
	return APPS_STAY;
}

static AppsResult_t key_log(Work *w, KEY_Code_t k)
{
	uint8_t n = w->log_n;

	switch (k) {
	case KEY_ACT_EXIT:
		return APPS_EXIT;
	case KEY_ACT_UP:
		if (n)
			w->log_sel = (uint8_t)((w->log_sel + n - 1u) % n);
		return APPS_STAY;
	case KEY_ACT_DOWN:
		if (n)
			w->log_sel = (uint8_t)((w->log_sel + 1u) % n);
		return APPS_STAY;
	case KEY_ACT_MENU:
		if (n) {
			w->det_mode = w->log[w->log_sel].type == POCSAG_TYPE_ALPHA;
			w->view = VIEW_DETAIL;
		}
		return APPS_STAY;
	case KEY_1:
		w->st.preset = (uint8_t)((w->st.preset + 1u) % POCSAG_PRESET_COUNT);
		tune_preset(w);
		break;
	case KEY_2:
		w->tx_status[0] = 0;
		w->view = VIEW_TX;
		return APPS_STAY;
	case KEY_3:
		w->view = VIEW_FAVS;
		return APPS_STAY;
	case KEY_4:
		w->st.baud = (uint8_t)((w->st.baud + 1u) % 3u);
		rx_arm(w);
		break;
	case KEY_5:
		w->st.pol ^= 1u;
		rx_arm(w);
		break;
	case KEY_6:
		w->st.filter_mode ^= 1u;
		break;
	case KEY_7:
		w->st.beep_on ^= 1u;
		break;
	case KEY_8:
		w->st.bg_listen ^= 1u;
		break;
	case KEY_0:
		w->log_n = 0;
		w->log_sel = 0;
		w->syncs = 0;
		return APPS_STAY;
	default:
		return APPS_STAY;
	}
	store_save(w);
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
	s_w->redraw = true;

	if (s_w->view == VIEW_HELP) {
		if (k == KEY_AB || k == KEY_ACT_EXIT)
			s_w->view = s_w->help_ret;
		else if (k == KEY_ACT_UP)
			s_w->help_pg = (uint8_t)((s_w->help_pg + HELP_PAGES - 1u) % HELP_PAGES);
		else if (k == KEY_ACT_DOWN)
			s_w->help_pg = (uint8_t)((s_w->help_pg + 1u) % HELP_PAGES);
		s_w->redraw = true;
		return APPS_STAY;
	}
	if (k == KEY_AB && s_w->view != VIEW_INPUT) {
		s_w->help_ret = s_w->view;
		s_w->help_pg = s_w->view == VIEW_DETAIL ? 1u : s_w->view == VIEW_FAVS ? 2u : s_w->view == VIEW_TX ? 3u : 0u;
		s_w->view = VIEW_HELP;
		s_w->redraw = true;
		return APPS_STAY;
	}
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
	/* try every foreground tick: OpenUV refuses a save inside its 5 s gap without touching the flash,
	 * so the change is written as soon as allowed instead of up to 6 s later (or never, if left first) */
	if (s_w->dirty)
		store_flush(s_w);
	if (full || s_w->redraw) {
		s_w->redraw = false;
		switch (s_w->view) {
		case VIEW_DETAIL: draw_detail(s_w); break;
		case VIEW_FAVS:   draw_favs(s_w);   break;
		case VIEW_TX:     draw_tx(s_w);     break;
		case VIEW_INPUT:  draw_input(s_w);  break;
		case VIEW_HELP:   draw_help(s_w);   break;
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
	store_flush(s_w);
	if ((s_mode || s_w->st.bg_listen) && APP_Background(behind))
		return;
	disarm(s_w);
}

USER_APP_RX("POCSAG", enter, key, tick, leave,
	"A/B   MANUAL\nUP/DN SCROLL\nMENU  DETAIL/SEND\n1     FREQ PRESET\n2     TX TESTER\n3     FAVS/FILTER\n4     BAUD\n5     POLARITY\n6     ALL/FILTER\n7     ALERT BEEP\n8     BG LISTEN\n0     CLEAR LOG\nEXIT  LEAVE/BG");
