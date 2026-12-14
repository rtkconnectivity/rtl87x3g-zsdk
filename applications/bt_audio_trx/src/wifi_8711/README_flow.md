<!--
Copyright (c) 2026, Realtek Semiconductor Corporation

SPDX-License-Identifier: LicenseRef-Realtek-5-Clause
-->

# wifi_8711 SPI Data Flow

How the `wifi_8711` module moves data between this MCU and the external Realtek
8711 WiFi module: the M2S/S2M handshake, the uplink and downlink paths, and the
AT command engine that drives them.

Scope: the SPI **master** side (`CONFIG_WIFI_8711_ROLE_MASTER`) plus the AT
command path (`CONFIG_WIFI_8711_CMD`), as built by the `-S wifi_8711` snippet on
`rtl87x3g_bt_audio_trx/rtl8773gtp`.

## 1. Topology

```
 RTL87x3G (SPI master, this app)            RTL8711 (SPI slave, ameba atcmd)      PC
 +--------------------------------+        +------------------------------+     +------+
 | wifi_8711 task   (prio 2)      |        | atcmd engine + lwIP          |     | TCP  |
 | spi_tp_tx task   (prio 1)      |<-SPI1->| SPI slave, full duplex       |<-WiFi->| srv  |
 | app task (cmd / BLE / upload)  |  +2 IO |                              |     +------+
 +--------------------------------+        +------------------------------+
```

The master only ever speaks AT commands. All WiFi association, DHCP and TCP
socket work happens inside the slave; the master never sees an IP stack.

Source layout:

| File | Role |
|---|---|
| `app_spi_master_zephyr.c` | SPI transport: handshake, DMA buffers, direction decision |
| `app_spi_common.c` | the single RX frame dispatcher + DLPS refcount + task messaging |
| `app_spi_atcmd.c` | AT engine: queue, one command in flight, timeouts, reply parsing |
| `spi_atcmd_bulk.c` | RX byte tap and the low-priority TX blast task |
| `spi_tcp_tp_test.c` | throughput test driver (actions 0..9) |
| `../app/app_wifi_data_path.c` | transparent DATA traffic: uplink push + downlink reassembly (application layer, not the module) |
| `wifi_8711_app.c` | the dedicated task, its queue, and module init |

## 2. Signals

Four SPI lines plus two handshake GPIOs. Pin assignment comes from `board.h`
macros, so it is per board; the values below are the `rtl8773gtp` ones.

| Signal | Direction | board.h macro | Pad | Notes |
|---|---|---|---|---|
| SCK | M -> S | `PIN_SPI1_CLK` | P4_2 | 50 MHz (`spi-max-frequency`), sourced from PLL1 |
| MISO | S -> M | `PIN_SPI1_MISO` | P4_3 | `rx-sample-delay = <1>` |
| MOSI | M -> S | `PIN_SPI1_MOSI` | P4_4 | |
| CSN | M -> S | `PIN_SPI1_CSN` | P4_5 | driven by the SPI1 controller, not a GPIO |
| M2S | M -> S | `PIN_M2S_GPIO` | see board.h | `GPIO_ACTIVE_LOW`, output |
| S2M | S -> M | `PIN_S2M_GPIO` | see board.h | `GPIO_ACTIVE_HIGH`, input, `GPIO_INT_EDGE_TO_ACTIVE` |

Polarity is declared in `snippets/wifi_8711/wifi_8711.overlay` under
`wifi_8711_resources` (binding `spi_m2s2m-gpio`). Because M2S is `ACTIVE_LOW`,
`m2s_gpio_set_level(SPI_GPIO_STATE_ACTIVE)` drives the pad **low**; the code only
ever deals in ACTIVE / INACTIVE and never in pad levels.

M2S and S2M are **not** chip select. CS is asserted by the SPI1 controller for
the duration of a transfer. M2S/S2M are attention lines that serialise who may
start a transaction:

```
  M2S (master -> slave)   "I want to start a transaction."
                          Asserted in trigger_next_tx(), deasserted in spi_done_cb().

  S2M (slave -> master)   Two meanings on one wire:
                          (a) ack: "my SPI slave DMA is armed, you may clock now"
                          (b) attention: "I have data for you" (AT reply / TCP downlink)
```

The master does not distinguish (a) from (b), and does not need to. Every rising
S2M edge runs the same code path; the **direction** of the resulting transfer is
decided by whether the master has anything queued to send. See section 4.

## 3. Frame format

One wire format for both directions, shared with the bulk path:

Authoritative spec: ameba-rtos `component/at_cmd/atcmd_spi_protocol.md` (section
numbers below refer to it).

```
  [ 'A' ][ 'T' ][ LenL ][ LenH ][ Payload(N) ][ Checksum32(4, LE) ]
  <------ SPI_FRAME_HDR_LEN = 4 ----->          <-- SPI_FRAME_CKSUM_LEN = 4 -->
```

- Every transaction clocks a fixed `SPI_XMIT_SIZE` (16 KB) regardless of payload
  size; `Len` bounds the meaningful part and the rest is don't-care padding.
  The master does **not** zero its padding, so the receiver must honour `Len`.
- `Len` is little-endian and capped at `SPI_FRAME_PAYLOAD_MAX` (16376 =
  `SPI_XMIT_SIZE - 8`). One byte more and the slave logs `recv_len error` and
  drops the **whole** frame (spec 2 / 4.3).
- The `'A' 'T'` magic is what `spi_done_cb()` tests to decide whether the MISO
  bytes of a transfer are a real frame or just idle noise. A magic-less frame is
  normal, not an error: it is what the slave clocks back when it has no downlink
  data of its own.
- The trailing checksum is **not a CRC32** (spec 3). It is a sum of big-endian
  16-bit word pairs over header+payload into a `u32` with no carry wrap, stored
  little-endian at `buf[4 + Len]` - i.e. its offset moves with `Len`. We leave it
  reserved and unchecked: the slave ships `CHECKSUM_EN 0`, and turning it on
  requires **both** sides rebuilt or every frame fails validation.
- The payload starts at **offset 4** in both directions, with nothing tagging its
  kind. Inbound TCP data is recognised by content, not by the header: it arrives
  text-wrapped as a `"[$][SKT][DATA]"` record and is matched on that tag.

## 4. One transaction, signal by signal

### 4a. Uplink (master has data)

```
time -------------------------------------------------------------------->

M2S   ----+ (ACTIVE)                                          +----------
          +----------------------------------------------------+
          ^ trigger_next_tx()                                  ^ spi_done_cb()

S2M   -------------+---------------------------+
      -------------+  (rising edge = armed)    +-----------
                   ^ s2m_gpio_isr() -> app_spi_msg_send(IO_SPI_MASTER_TRIGGER)

CSN   --------------------+                +---------------   (SPI1 controller)
                          +----------------+
SCK   --------------------  ~~~~~~~~~~~~~~  ----------------   16 KB @ 50 MHz
MOSI  --------------------  [AT][Len][payload][Cksum]  ------
MISO  --------------------  (no magic, discarded)    --------

       |  hs  | hop |         xfer          |
          ^slave response  ^ISR to task hop   ^time actually clocking
       (SPI_TP_PROFILE=1 reports these three separately)
```

1. `trigger_next_tx()` takes the per-transfer DLPS lock
   (`app_spi_disable_dlps(APP_SPI_XFER_BIT)`) and asserts M2S.
2. The slave sees M2S, arms its own slave DMA, and asserts S2M.
3. `s2m_gpio_isr()` runs in ISR context and does nothing but post
   `IO_SPI_MASTER_TRIGGER` to the wifi_8711 task.
4. `app_spi_master_send_raw_data_trigger()` picks the frame and thus the
   direction:
   - `s_prefill_len != 0` -> a zero-copy blast frame already sitting in
     `tx_dma_buf`; nothing is popped or copied.
   - otherwise pop one length-prefixed record from `tx_ring` into `tx_dma_buf`.
   - `frame_len > 0` means **uplink**: `tx_only = true`, and RX is pointed at
     `rx_storage[0]` as a discard sink with `rx_i` left at -1.
   - `spi_transceive_cb(..., spi_done_cb, &s_ctx)`.
5. `spi_done_cb()` (ISR context) skips RX handling when `rx_idx < 0`, deasserts
   M2S, then either returns the DMA buffer to the blast producer
   (`k_sem_give(&s_tx_buf_free)`) or drains the next ring frame; if the ring is
   empty it goes idle and re-checks once to close the producer race.

**Why uplink still supplies an RX buffer.** The Zephyr SPI driver
`k_malloc()`s a 16 KB bounce buffer for any full-duplex transfer whose `rx_buf`
is NULL. Once the TCP server is up there is less than 16 KB free in `heap_sram`,
so that per-frame allocation fails with `-ENOMEM` ("spi rx dma malloc fail") and
the uplink dies. Pointing RX at a persistent discard sink keeps the driver on
its no-malloc path. Do not "simplify" this to a NULL rx_buf.

### 4b. Downlink (slave has data)

```
M2S   ----------+ (asserted by the trigger as an ack)         +------
                +---------------------------------------------+
S2M   --+----------------------------------+
      --+ ^ slave asserts: "I have data"   +------
          ^ s2m_gpio_isr() -> IO_SPI_MASTER_TRIGGER
                       (ring empty and no prefill => downlink)

MOSI  ---------  tx_dma_buf[0] = 0xFF (SPI_CMD_SYNC_INVALID) dummy  ---
MISO  ---------  [AT][Len][payload][Cksum]                          ---
```

The downlink path must receive, so it claims one of the `SPI_RX_NSLOTS` (= 1)
ping-pong slots. Only the magic byte of the TX buffer is clobbered so the slave
cannot mistake the dummy for a real frame; the rest is left as-is (the slave
bounds its read by `Len`, and padding never enters a checksum nobody computes).

If no slot is free the transfer is **abandoned**, not queued: `master_idle` goes
back to 1, M2S is deasserted and `SPI_SEND_ERR_BUSY` is returned. The slave will
re-assert S2M, and `rx_buf_return()` re-kicks a deferred transfer once a slot
frees. This is deliberate back-pressure; falling back to a heap allocation here
live-locks the path (same `-ENOMEM` as above).

## 5. AT command send path

```
caller (app_cmd / ai_record / spi_tcp_tp_test / spi_file_upload)
   |
   | app_spi_atcmd_queue_fill(cmd, param, raw, raw_len, app_cb, done_cb, ctx)
   |    os_mem_alloc() one T_AT_CMD_QUEUE node; param AND raw are COPIED onto it
   |    os_queue_in(&at_cmd_queue)
   | app_spi_atcmd_trigger_send_flow()
   |    posts WIFI_8711_EVENT_ATCMD_FLOW_CTRL to the wifi_8711 task
   v
[wifi_8711 task] spi_atcmd_flow_ctrl_handler()      strictly one cmd in flight
   |   s_cur_cmd != ATCMD_NUM ? -> log "busy" and return
   |   peek the head node; look up at_cmd_table[cmd]
   |   has_data_phase ? publish s_dataph_data / s_dataph_len for the ">>>" step
   |   s_cur_cmd = cmd                 claim the slot BEFORE the wire
   |   cmd_send(cmd, param):
   |      malloc(packet_len); build ['A']['T'][Len][prefix + param + CRLF][Cksum]
   |      app_spi_master_send_raw_data(buf, packet_len)
   |      os_mem_free(buf)
   |   wait_rsp ? app_start_timer(timeout_ms) : complete immediately with OK
   v
app_spi_master_send_raw_data()
   |   tx_ring_put_record(): [Len LE 2B][frame] into tx_ring
   |      (PSRAM, SPI_TX_RING_FRAMES = 4; full -> SPI_SEND_ERR_BUSY, caller retries)
   |   atomic_cas(&master_idle, 1, 0) ? trigger_next_tx() : let spi_done_cb continue
   v
section 4a
```

The payload is copied onto the queue node rather than referenced because it is
read much later, at the `">>>"` prompt. Callers build successive frames in one
static scratch buffer, so holding a pointer made the first command transmit the
second command's bytes.

Command table (`at_cmd_table` in `app_spi_atcmd.c`):

| Command | Text | Timeout | Data phase |
|---|---|---|---|
| `ATCMD_WLCONN` | `AT+WLCONN=` | 20 s | |
| `ATCMD_WLDISCONN` | `AT+WLDISCONN` | 10 s | |
| `ATCMD_SKTCFG` | `AT+SKTCFG=` | 10 s | |
| `ATCMD_SKTSERVER` | `AT+SKTSERVER=` | 10 s | |
| `ATCMD_SKTCLIENT` | `AT+SKTCLIENT=` | 15 s | |
| `ATCMD_SKTSTATE` | `AT+SKTSTATE` | 10 s | |
| `ATCMD_SKTDEL` | `AT+SKTDEL=` | 5 s | |
| `ATCMD_SENDRAW` | `AT+SKTSENDRAW=` | 10 s | yes (`">>>"`) |

The engine parses the replies itself (section 6) and closes each command on its
own terminal line or its timeout, so the queue can never be stalled by an
application that forgets to report completion. What it does **not** parse is
transparent DATA: the tt markers and the inbound `[$][SKT][DATA]` records belong
to `../app/app_wifi_data_path.c`.

## 6. Downlink, end to end

```
PC --TCP--> 8711 (auto_rcv=1) --assert S2M--> master
   |
   v [ISR]  s2m_gpio_isr()                      -> IO_SPI_MASTER_TRIGGER
   v [task] app_spi_master_send_raw_data_trigger()   ring empty => downlink
   |    claim rx_slots[i], rx.buf = rx_storage[i]  (16 KB, on-chip SRAM)
   |    app_spi_disable_dlps(APP_SPI_XFER_BIT)   <- this path too, see section 8
   |    spi_transceive_cb()
   v [ISR]  spi_done_cb()
   |    rxbuf[0]=='A' && rxbuf[1]=='T' ?
   |      yes -> fill the pooled s_rx_msgs[rx_idx] (no malloc in this context)
   |              app_spi_msg_send(IO_SPI_MASTER_DATA_IN, msg)
   |      no  -> rx_buf_return() right here, saving one task hop
   v [task] app_spi_master_rx_parser()
   |    rgs_parser_cb(msg->ptr, msg->len)   parses in place, no 16 KB clone
   |    rx_buf_return(msg->index)
   |    if TX is queued (ring or prefill) and the bus went idle -> trigger_next_tx()
   v app_spi_rx_frame_cb()            the single routing point, app_spi_common.c
   |   validate magic, Len <= data_len, Len != 0
   |   0. the data filter claims the frame (it opens or continues a
   |      "[$][SKT][DATA]" record) -> skip the tap below, it is record bytes
   |   1. spi_atcmd_bulk_rx_tap(payload_len)
   |        inside a TP window, or payload_len > BULK_AT_LINE_MAX (1024):
   |        count the bytes, trace "rx pkt #N size=M", swallow the frame
   |   2. anything else -> the app's data filter (app_spi_rx_set_data_filter)
   v dataph_rx_filter()                  ../app/app_wifi_data_path.c
   |   reassembles a CONTINUOUS byte stream across frames, because a
   |   "[$][SKT][DATA][<link>][<len>]:<binary>" record routinely straddles
   |   frames and its binary body may contain CRLF, '[' and ']'
   |   - on a complete header: consume exactly <len> body bytes and feed them to
   |     spi_file_upload_on_tcp_rx(); they never reach the line parser
   |   - a partial header is held until the next frame completes it
   |   - everything else is AT text -> app_spi_at_text_forward()
   v spi_atcmd_rcv_cb()                     app_spi_atcmd.c
   |   append to s_rx_buf (a frame may end mid-line), then atcmd_parser_process()
   |   - the data path's raw hook sees the unsplit bytes first and eats the tt
   |     marker ">>>", which carries no CRLF and would never become a line
   |   - skip leading CR/LF padding, split on CRLF, then at_rsp_on_line() per line
   |   - the half line after the last newline is compacted to the buffer head and
   |     waits for the next frame - unless it already holds an OK / ERROR, which
   |     is emitted right away (the module sometimes omits the final newline)
   v at_rsp_on_line()
       "[$]" prefix, or nothing in flight -> process_unsolicited_msg()
           "ATCMD READY"       -> AT_EVT_MODULE_READY      (slave boot banner)
           "wifi got ip"       -> parse the IP, AT_EVT_WIFI_GOT_IP
           "wifi connected"    -> recorded in s_cmd_result, not broadcast
           "wifi disconnected" -> AT_EVT_WIFI_DISCONNECTED
           other               -> AT_EVT_UNKNOWN_DATA
       otherwise -> rsp_classify_line(): LINE_OK / LINE_ERROR(:n) / LINE_DATA
           LINE_DATA -> at_cmd_table[cur].rsp_func(line), command keeps running
           a terminal line -> spi_atcmd_complete_current():
               stop the timer, notify the data path (cmd_close), clear
               s_cur_cmd, dequeue and free the node, invoke done_cb, then
               trigger the next command
```

Raw TCP payload is tapped off before the AT parser on purpose: it contains no
newlines, so feeding it to the line assembler only overflows the line buffer.
Note the tap classifies by the nature of the frame, not only by the TP window -
a frame longer than `BULK_AT_LINE_MAX` is bulk data even outside a window,
because no AT response line is ever that long.

## 7. Uplink, end to end (AT+SKTSENDRAW)

`AT+SKTSENDRAW` is two-phase. The number of bytes pushed after the prompt must
equal `<total>` exactly, or the slave never answers `OK`.

```
app_spi_atcmd_sendraw_stream(link_id, total, done_cb, ctx)
   |  s_sendraw_stream = true; s_stream_total = total
   |  queue_fill_cb(ATCMD_SENDRAW, "<id>,<total>", raw = NULL, 0, done_cb, ctx)
   v
phase 1:  "AT+SKTSENDRAW=1,10485760\r\n"  --uplink frame-->  slave
   v
slave replies ">>>"   (no CRLF, so it is never a complete line)
   v  downlink path of section 6 -> the data path's raw hook, before line split
   v  dataph_raw_rx() -> dataph_on_prompt()      ../app/app_wifi_data_path.c
   |    consume ">>>" out of the buffer; a terminal OK may follow right behind
   |    it in the same frame, so leave that for the line parser
   |    s_dataph_pushed = true      pushed at most once per command
   |    spi_atcmd_bulk_on_prompt(&timeout):
   |       stream or bulk -> post T_TP_TX_MSG to the spi_tp_tx task, and
   |          app_spi_atcmd_rearm_timeout(TP_STREAM_TIMEOUT_MS(total))
   |          because the table's 10 s cannot cover a multi-MB push
   |       small frame (e.g. a START/END event) -> app_spi_atcmd_send_raw_frame()
   |          inline
   v
phase 2 [spi_tp_tx task, prio 1]  tp_tx_blast(total)
   |  app_spi_master_tx_progress_begin(total_pkts)
   |  app_spi_disable_dlps(APP_SPI_BLAST_BIT)     one lock for the whole blast
   |  pm_cpu_freq_req(&h, SPI_BLAST_CPU_MHZ /* 200 */, &actual)
   |  while (sent < total) - the ONLY normal exit, no marker; s_push_abort is
   |                         polled per frame as the backstop, see below:
   |    tp_tx_blast_frame():
   |     app_spi_master_tx_wait_free()      k_sem_take, blocks and yields
   |     app_spi_master_tx_dma_buf()        the single 16 KB SRAM DMA buffer
   |     fill it: app_spi_sd_source_read() if an SD source is open, else a
   |              0..127 ramp; a same-length frame reuses the resident bytes
   |     write the [AT][Len] header
   |     app_spi_master_send_prefilled(frame_len)
   |        s_prefill_len = len
   |        atomic_cas(&master_idle, 1, 0) ? trigger_next_tx() : wait for the cb
   |     -> section 4a; spi_done_cb's k_sem_give unblocks the next iteration
   |  app_spi_sd_source_close(); tx_progress_end()
   |  app_spi_enable_dlps(APP_SPI_BLAST_BIT); pm_cpu_freq_clear()
   v
slave leaves tt mode and replies "OK" (or "ERROR: <n>"). No "<<<".
   v  downlink path -> line parser
   v  "OK" -> spi_atcmd_complete_current() -> dataph_on_cmd_close()
   |    -> dataph_exit(): aborts the push if still running, then done_cb
```

**The push ends by counting, not by a marker.** The slave's `"<<<"` is commented
out in `atcmd_tt_mode_end()` (spec 5.1), so it never arrives and
`dataph_on_end()` is a dead path - kept only for firmware that re-enables it.
The push loops therefore exit on `sent == total`, which makes the exact byte
count the contract: push one byte too few and the slave never answers `OK`.

**Known exposure: an abnormal tt exit is invisible.** The slave also leaves tt
mode on a socket send failure (`ERROR: 2`) or its 30 ms tt timeout (`ERROR: 4`),
having pushed fewer than `<total>` bytes. Without `"<<<"` there is no in-band
warning, so the TX task keeps streaming into a slave already back in AT mode; the
bytes are parsed as command lines (`unknown command` flood) and the link
desyncs. Our backstop is `dataph_exit()`: whatever closes the command - that
`ERROR`, our own timeout, or an engine reset - aborts a push that is still
running, checked once per frame so the frame on the wire still completes. That
bounds the damage but cannot prevent it; only re-enabling `"<<<"` on the slave
would (spec 7.5, "the one scenario that cannot be handled gracefully").

**Waiting for `">>>"` must also watch for `ERROR`.** tt mode can fail to start
at all (tt ring already present, heap exhausted, `RingBuffer_Create` failure), in
which case the slave sends neither `">>>"` nor `"<<<"`, only `"ERROR: 4"`
(spec 5.1). The engine's per-command timeout and terminal-line handling cover
this - the data phase is never a blocking wait on the prompt.

**Never push before `">>>"`.** Data sent early does not merely get misparsed: the
slave `RingBuffer_Reset()`s its 4 KB command ring before dispatching the command,
so those bytes are discarded **silently** (spec 7.5 #1). The peer sees a short
transfer with no error anywhere.

**One transfer at a time.** From `">>>"` until the command closes, the slave reads
everything on the wire as payload, so nothing else may be injected. The AT half
is enforced by the engine (the SENDRAW stays in flight for the whole data phase
and only one command runs at a time); `app_wifi_data_path_is_busy()` exposes the
same gate to app code that pushes frames of its own.

**Cap every frame at 16376 payload bytes, and never emit a lone `'<'`.** Both
push loops slice at `SPI_XMIT_SIZE - 8`, so the cap holds automatically; a longer
`Len` would make the slave drop the whole frame. Separately, three consecutive
single-byte frames carrying `'<'` (`Len == 1`) are the slave's early-termination
signal (spec 7.5), so a data stream must never produce one. Our frames are
full-size except the final tail, which is only ever one frame - so this cannot
trigger, but a future chunking change must preserve that.

**Keep draining RX while pushing.** Each transaction is full-duplex, so the MISO
half of an uplink frame can carry the peer's downlink data or the terminal `OK`
(spec 7.8). Our uplink discards MISO into a sink (section 4a) - which is correct
only because the slave announces data of its own with a **separate** S2M edge
that the trigger then services as a downlink. It is not safe to also drop those.

**Never push the data phase inline from `dataph_on_prompt()`.** That hook runs
on the wifi_8711 task while it still owns the RX slot, and the TX ring needs that
slot released before the next transfer can be triggered - pushing inline
deadlocks. Hand it to `spi_tp_tx` instead.

**Why the prefill path exists.** The ring path touches 16 KB three times per
frame (producer into the PSRAM ring, then PSRAM to SRAM in the trigger). The
prefill path lets the producer write the SRAM DMA buffer directly, with a
one-count semaphore (`s_tx_buf_free`) for flow control. The ring is now used
only by small AT command frames.

## 8. Timing constraints that are easy to break

**DLPS must track real busy/idle, not a per-frame flag.**
`APP_DLPS_ENTER_CHECK_SPI` is a single hardware bit, so `app_spi_common.c` keeps
a software refcount (`app_spi_xmit_status_bitmask`, guarded by `os_lock()`
because `disable` is also called from ISR context):

- `APP_SPI_XFER_BIT` - taken and released per transfer. Both
  `trigger_next_tx()` **and** the downlink submit point take it; a slave-initiated
  downlink is kicked straight from the s2m ISR and never passes through
  `trigger_next_tx()`.
- `APP_SPI_BLAST_BIT` - held for the whole blast session, so a momentarily empty
  ring mid-blast cannot let the hardware bit drop.

The bug this closed: parsing frame N's RX cleared the single-bit lock that frame
N+1's trigger had just set, a DLPS wake reconfigured the SPI1 master clock under
the in-flight DMA, the completion callback was lost, and the pump stalled
permanently.

**AHB/GDMA clock, not SCK, is the real ceiling.** SCK comes from PLL1 and is
independent of the CPU clock, but the GDMA/AHB path that feeds the 32-deep SPI
FIFO runs at the system clock, which this app pins at 40 MHz. Each
request-arbitrate-burst cycle costs around 2.35 us, and the master stalls SCK
silently between bursts (measured: about 50 percent duty, 5031 us for a 16 KB
frame against a theoretical 2621 us). Hence `pm_cpu_freq_req(200 MHz)` for the
duration of a blast. It is a per-blast floor request and does not touch the
global `clk_mgr` baseline.

**ISR context.** Both `s2m_gpio_isr()` and `spi_done_cb()` run in ISR context.
They post messages and fill pooled structs only - never `malloc`, never re-arm a
transfer that could block. `s_rx_msgs` is pooled per slot for exactly this
reason.

**Watchdog.** `wifi_8711_task()` calls `wdg_kick()` once per loop. During a blast
the platform never reaches the sleep path that normally refreshes the watchdog,
and trigger/RX events arrive here every frame, so kicking here keeps the dog fed
while the pump is making progress. The blast task deliberately does **not** kick:
if the m2s/s2m handshake ever deadlocks, no messages reach this task, and the
watchdog reset recovers the stuck pump.

**One RX slot.** `SPI_RX_NSLOTS` is 1 because the SRAM region is exactly
`tx_dma_buf` (16 KB) + `rx_storage` (16 KB). Going back to a 2-slot ping-pong
needs the SRAM region enlarged first.

## 9. Throughput test entry point

`CMD_SPI_TCP_TP_TEST = 0x8441`, dispatched from `src/cmd/app_cmd.c` to
`app_spi_tcp_tp_handle_cmd()`:

```
  AA <seq> <len LE:2> 41 84 <action> [params...]
```

| Action | Meaning | Params |
|---|---|---|
| 0 | init | |
| 1 | wifi connect | ASCII `"ssid,password"` |
| 2 | create server | port LE16 |
| 3 | start uplink | link_id / chunk / duration (redirects to blast when `TP_UPLINK_USE_BLAST`) |
| 4 | stop | |
| 5 | query state | issues `AT+SKTSTATE` |
| 6 | auto run | port / chunk / duration + `"ssid,pwd"` |
| 7 | start downlink | link_id / duration LE16 |
| 8 | create client | ip 4B / port LE16 / link_id |
| 9 | start uplink blast | link_id / total LE32 |

With `TP_PARAMS_FROM_MACRO == 1` (the current default) the frame parameters are
ignored and the `TP_CFG_*` macros in `spi_tcp_tp_test.h` are used instead.

Downlink measurement arms the RX byte tap for the requested window:

```
app_spi_tcp_tp_start_downlink(link_id, duration_s)
    app_spi_atcmd_rx_bytes_start()        s_rx_count_en = true
    state = TP_ST_RECVING; app_start_timer(duration_s * 1000)
      every frame in the window: app_spi_rx_frame_cb -> spi_atcmd_bulk_rx_tap()
        s_rx_payload_bytes += payload_len, swallow the frame
    on timeout: tp_finish_downlink() prints "downlink rate=..."
```
