# OpenUV POCSAG

Standalone **POCSAG RX/TX** pager monitor and tester app for the **Baofeng UV-5R Mini** running **OpenUV** firmware (`>= 1.0.22`).

Built as a standard OpenUV `.app.txt` bundle (`POCSAG.app.txt`) using the radio's BK4819 2-FSK hardware modem directly - no firmware modifications required.

## Features

- **POCSAG RX & TX (ITU-R M.584-2):**
  - Baud rates: **512**, **1200**, and **2400 bps**
  - Polarity: **Normal** (`NORM`) and **Inverted** (`INV`)
  - Full **BCH(31,21) + even parity** encoding on TX and up to **2-bit error correction** on RX
  - Decodes & encodes **Numeric** (4-bit BCD, ideal for Motorola Bravo Express), **Alphanumeric** (7-bit ASCII), and **Tone-only** pages
  - Multi-batch RX decoding across consecutive 16-codeword batches
- **Frequency Presets + Free VFO:**
  - `VFO` - Uses the radio's active VFO frequency (tune any frequency)
  - `SE1` - `169.8000 MHz` (Swedish Minicall 1, RX)
  - `SE2` - `161.4375 MHz` (Swedish Minicall 2, RX)
  - `DAP` - `439.9875 MHz` (DAPNET EU/SE Amateur POCSAG, TX-friendly)
- **Full Codeword Inspection (Detail View):**
  - Displays every parameter needed to transmit to a heard pager: **RIC (7-digit capcode)**, **Function (0-3)**, **Baud rate**, **Polarity**, **Frequency**, **BCH corrections**, decoded text (toggleable between Numeric and Alphanumeric), and **raw 32-bit hex codewords** (`ADR` + `M0`/`M1`).
  - One-key **Save to Favorites** (`1`) and one-key **Load into TX Tester** (`2`).
- **Favorites & Multi-ID Filter (Persisted in Flash):**
  - Save up to **12 Favorites** (RIC, frequency, function, baud, polarity, type, and individual filter toggle `[*]` / `[ ]`) in OpenUV's 256-byte app flash storage (`SYS_FEATURE_STORE`).
  - Switch between `ALL` (capture and alert on every page) and `FILTER` (only show/alert on messages matching one or more enabled Favorite IDs).
  - Manually enter any 7-digit RIC via the keypad.
- **Selectable TX Power (Defaults to Lowest Power):**
  - `BENCH` *(default)* - Ultra-low bench-test power (scales calibrated `POWER_LOW` PA bias down to 1/4 with minimal gain `0x50`) for desk testing next to a pager without interfering with anyone nearby.
  - `LOW` - Radio's calibrated `POWER_LOW`.
  - `HIGH` - Radio's calibrated `POWER_HIGH`.
  - Always enforces OpenUV's `RADIO_TxRefusal()` / TX lock checks and restores your original `gVfo.power` and VFO settings cleanly.
- **Background Listening & Alerts:**
  - Supports OpenUV's native background mode (`#define APP_MODE 1` + `APP_Background`).
  - Leave the app with `BG:ON`, or set `MODULATION -> POCSAG` on the main screen to keep decoding in the background.
  - On a matching message: wakes the screen & backlight, flashes the green LED 3x, shows the top-bar envelope (`APP_Notify`), displays a 21-character bottom banner on the main screen for 8 seconds (`APP_ModeSay`), and plays an optional pager alert beep (`RADIO_Beep`).

## Key Controls

### Monitor / RX Log (Main Screen)
| Key | Action |
| --- | --- |
| `UP` / `DOWN` | Scroll captured messages |
| `MENU` | Open **Detail / Inspect** view for selected message |
| `1` | Cycle frequency preset (`VFO` -> `SE1` -> `SE2` -> `DAP`) |
| `2` | Open **TX Tester** |
| `3` | Open **Favorites & Filter** list |
| `4` | Cycle baud rate (`512` / `1200` / `2400` bps) |
| `5` | Toggle FSK polarity (`NORM` / `INV`) |
| `6` | Toggle filter mode (`ALL` / `FILTER`) |
| `7` | Toggle pager alert beep (`ON` / `OFF`) |
| `8` | Toggle background listening on EXIT (`BG:ON` / `BG:OF`) |
| `0` | Clear RX log & sync counter |
| `EXIT` | Leave app (continues listening in background when `BG:ON` or in `MODULATION -> POCSAG`) |

### Detail / Inspect View
| Key | Action |
| --- | --- |
| `1` | Save pager RIC & parameters to Favorites (filter enabled) |
| `2` | Load RIC, Func, Baud, Pol & Type into **TX Tester** |
| `*` | Toggle decoded view between `NUM` (4-bit BCD) and `ALPHA` (7-bit ASCII) |
| `EXIT` | Return to RX log |

### Favorites & Multi-ID Filter View
| Key | Action |
| --- | --- |
| `UP` / `DOWN` | Select Favorite |
| `MENU` | Toggle `[*]` / `[ ]` filter enable for selected Favorite |
| `1` | Manually add a RIC via keypad |
| `2` | Load selected Favorite into **TX Tester** |
| `6` or `*` | Toggle global filter mode (`ALL` / `FILTER`) |
| `0` | Delete selected Favorite |
| `EXIT` | Return to RX log |

### TX Tester View
| Key | Action |
| --- | --- |
| `UP` / `DOWN` | Select field (`RIC`, `FUNC`, `TYPE`, `BAUD`, `POL`, `PWR`, `MSG`) |
| `*` | Edit or cycle selected field |
| `#` | Enter custom numeric message digits (`0-9`, `*`=`-`, `#`=space) when `TYPE:NUM` |
| `1` | Cycle frequency preset |
| `MENU` | Transmit POCSAG batch (respects TX lock & selected TX power) |
| `EXIT` | Return to RX log |

## Exact Message Cloning (v1.1)

Check whether a transmitted page is a bit-for-bit copy of a received one:

1. On the RX log, select a captured message with `UP`/`DOWN` and press `MENU` (Detail view).
2. Press `2` (Load into TX). RIC, Func, Type, Baud and Pol are copied, the radio is tuned to the message's frequency, the decoded text is put into `MSG:`, and the raw received codewords are kept. The TX title shows `TX CLONE`.
3. Row 8 of the TX screen shows:
   - `RAW EXACT MATCH` - sending the raw captured codewords, and our own encoder rebuilds exactly the same codewords.
   - `RAW DIFF FROM RX` - sending the raw codewords, but re-encoding the text would differ (for example padding or unusual characters from the original sender).
4. Press `0` to switch between `TX CLONE` (raw codewords) and `TX RE-ENC` (re-encoded from the fields); the row then shows `ENC EXACT MATCH` or `ENC DIFF FROM RX`. `ADR:` and `CW1:` always show the codewords that will be sent, to compare with the Detail view.
5. Press `MENU` to transmit. TX power stays as selected (default `BENCH`).
6. Editing RIC, Func, Type or MSG leaves clone mode and the message is re-encoded. Changing Baud, Pol or Power keeps the clone.

Only the first batch is cloned (address + up to 15 message codewords, at most 12 kept per message).

## Motorola Bravo Express Testing Notes

1. **Sniffing your pager's RIC & settings:** Tune to your pager's frequency (e.g. `SE1 169.8000 MHz` or `VFO`), set Filter to `ALL`, and send a real test page to your Motorola Bravo Express. Open the captured entry with `MENU` to read its exact **RIC**, **Func** (usually `0` for numeric), **Baud** (usually `1200` or `512`), and **Polarity**. Press `1` to save it to Favorites.
2. **Bench TX testing:** Only transmit on frequencies where you are licensed (e.g. `DAP 439.9875 MHz` on the 70 cm amateur band, or into a dummy load / shielded bench setup). Keep `PWR` set to `BENCH (MIN)` for desk tests.

## Installation (OpenUV Web Builder)

1. Open the OpenUV **Make an app** web builder in Chrome or Edge.
2. Load `POCSAG.app.txt` from this repository.
3. Click **Build and install** with your UV-5R Mini connected via USB-C or Bluetooth.
4. Open via `MENU -> APPS -> POCSAG` (or select `MODULATION -> POCSAG` on the main screen for background mode).

## Building & Running Host Tests

```bash
make test    # Build & run 328 C unit-test assertions (BCH, BCD, ASCII, TX/RX loopback, Filter, Store)
make syntax  # Compile-check all C files against OpenUV headers with -Wall -Wextra -Werror
make bundle  # Generate POCSAG.app.txt
```
