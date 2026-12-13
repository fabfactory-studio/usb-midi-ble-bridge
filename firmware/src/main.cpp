// ============================================================================
//  USB-MIDI -> BLE-MIDI bridge  -  LilyGO T-Display S3
//  USB-MIDI keyboard/piano (USB host on the board's USB-C)  <->  any BLE-MIDI device
//
//  The ESP32 is a BLE-MIDI *central* (like a phone/iPad would be):
//    scans for a device advertising the standard BLE-MIDI service,
//    connects, and sends MIDI to it.
//
//  Two modes, chosen at power-up:
//    PC mode   - the USB-C is plugged into a PC (detected automatically, or
//                hold KEY while powering up). USB host stays OFF, so COM-port
//                logs and firmware upload keep working. BLE + demo song work.
//    HOST mode - anything else (OTG hub + piano). The USB-C becomes a USB host,
//                reads the piano's USB-MIDI and forwards it to the BLE device.
//                Logs go to UART0 (GPIO43 TX / GPIO44 RX) and the LCD.
//                To flash again: plug into the PC and reset (PC mode is detected),
//                or hold BOOT, tap RST, release BOOT.
//
//  MIDI channels 1-16 (e.g. on an M-VAVE FM-1 the parts are ch1-4)
//  Buttons:  BOOT (GPIO0)  = short: piano plays which MIDI channel (cycles 1-16)
//                            long (1 s): play/stop demo song
//            KEY  (GPIO14) = master volume (CC7 on ch1-16): hold to ramp,
//                            each new press goes the other way (down, up, down...)
//                            the level is saved and re-sent on every connect
//            BOOT + KEY together (0.8 s) = BLE device -> piano on/off (saved).
//                            When on, notes the BLE device sends are also played on the
//                            piano (its USB-MIDI OUT), on MIDI channel 1.
// ============================================================================
#include <Arduino.h>
#include <stdarg.h>
#include <NimBLEDevice.h>
#include <Arduino_GFX_Library.h>
#include <Preferences.h>
#include "usb/usb_host.h"

extern "C" void USBHostBoardInit(void);  // weak no-op in the core

// ---------- settings ---------------------------------------------------------
static const char *NAME_HINT = "";       // optional: also accept a device whose name contains this
static const uint16_t BPM    = 112;      // demo song tempo

static const uint8_t CH_PAD = 0, CH_BASS = 1, CH_LEAD = 2, CH_DRUM = 3;

// 808 kit notes (General MIDI drum map) - change if the FM-1 maps its kit differently
static const uint8_t DR_KICK = 36, DR_SNARE = 38, DR_CLAP = 39, DR_CHH = 42, DR_OHH = 46, DR_CRASH = 49;

// ---------- BLE-MIDI UUIDs (Apple / MMA spec) --------------------------------
static NimBLEUUID MIDI_SERVICE("03b80e5a-ede8-4b33-a751-6ce34ec4c700");
static NimBLEUUID MIDI_CHAR   ("7772e5db-3868-4112-a1a9-f2669d106bf3");

// Bright green for "connected" (RGB565_GREEN is a dark 0x0400 and hard to read on the LCD)
#define COL_OK 0x07E0

// ---------- T-Display S3 pins -------------------------------------------------
#define PIN_LCD_POWER 15
#define PIN_LCD_BL    38
#define PIN_BTN_BOOT   0
#define PIN_BTN_KEY   14

Arduino_DataBus *bus = new Arduino_ESP32PAR8Q(
    7 /*DC*/, 6 /*CS*/, 8 /*WR*/, 9 /*RD*/,
    39, 40, 41, 42, 45, 46, 47, 48 /*D0..D7*/);
Arduino_GFX *gfx = new Arduino_ST7789(bus, 5 /*RST*/, 1 /*rotation*/, true /*IPS*/,
                                      170, 320, 35, 0, 35, 0);

// ---------- logging -----------------------------------------------------------
static bool pcMode = false;
static void logf(const char *fmt, ...) {
  char b[192];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(b, sizeof(b), fmt, ap);
  va_end(ap);
  Serial0.print(b);
  if (pcMode) Serial.print(b);
}

// ---------- display -----------------------------------------------------------
//  y=6   title
//  y=36  BLE status
//  y=64  USB status
//  y=92  part (size 3)
//  y=128 last MIDI event
//  y=152 footer (song / buttons)
static void drawLine(int y, int h, uint16_t col, uint8_t size, const String &s) {
  gfx->fillRect(0, y, 320, h, RGB565_BLACK);
  gfx->setTextColor(col);
  gfx->setTextSize(size);
  gfx->setCursor(6, y + 1);
  gfx->print(s);
}
static void bleLine(uint16_t col, const String &s)  { drawLine(36, 20, col, 2, s); }

// USB status is written by the USB task, drawn by loop()
static char usbText[40] = "USB: -";
static volatile uint16_t usbColor = RGB565_LIGHTGREY;
static volatile bool usbDirty = true;
static void setUsb(uint16_t col, const char *fmt, ...) {
  char b[40];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(b, sizeof(b), fmt, ap);
  va_end(ap);
  memcpy(usbText, b, sizeof(b));
  usbColor = col;
  usbDirty = true;
  logf("[USB] %s\n", b);
}

static const uint8_t NUM_CH = 16;  // MIDI channels the piano can be sent to
static uint8_t partCh = 0;  // channel the piano plays (0..15)
// BLE device -> piano: notes received over BLE are also sent to the piano's USB-MIDI OUT.
// Toggle with BOOT + KEY held together for ~1 s (saved in flash).
static bool bleToUsb = false;  // off by default
static const int8_t PIANO_OUT_CH = 0;  // channel used towards the piano (0 = ch1); -1 = keep the device's channel
static void drawPart() {
  drawLine(92, 28, RGB565_CYAN, 3, "-> ch" + String(partCh + 1));
  gfx->setTextSize(2);
  gfx->setTextColor(bleToUsb ? COL_OK : RGB565_DARKGREY);
  gfx->setCursor(170, 100);
  gfx->print(bleToUsb ? "<- BLE ON" : "<- BLE off");
}

// ---------- BLE state ---------------------------------------------------------
static NimBLEClient *client = nullptr;
static NimBLERemoteCharacteristic *midiChr = nullptr;
static std::string peerName;

// ---------- BLE-MIDI send (batched) -------------------------------------------
// One BLE packet = [header 0x80|ts_hi] then per message [0x80|ts_lo] [status] [data...].
static uint8_t pkt[128];
static size_t pktLen = 0;

static size_t maxPkt() {
  size_t m = client ? client->getMTU() : 23;
  m = (m > 3) ? m - 3 : 20;
  return m < sizeof(pkt) ? m : sizeof(pkt);
}
static void flushMidi() {
  if (pktLen > 1 && midiChr && client && client->isConnected())
    midiChr->writeValue(pkt, pktLen, false);  // write without response
  pktLen = 0;
}
// len = number of MIDI bytes (1..3), status included
static void queueMidi(uint8_t status, uint8_t d1, uint8_t d2, uint8_t len = 3) {
  if (!midiChr) return;
  if (pktLen + 1 + len > maxPkt()) flushMidi();
  uint16_t ts = millis() & 0x1FFF;  // 13-bit ms timestamp
  if (pktLen == 0) pkt[pktLen++] = 0x80 | ((ts >> 7) & 0x3F);
  pkt[pktLen++] = 0x80 | (ts & 0x7F);
  pkt[pktLen++] = status;
  if (len > 1) pkt[pktLen++] = d1;
  if (len > 2) pkt[pktLen++] = d2;
}
static void allNotesOff(uint8_t ch) {
  queueMidi(0xB0 | ch, 64, 0);   // sustain off
  queueMidi(0xB0 | ch, 123, 0);  // all notes off
}

// ============================================================================
//  USB-MIDI host
// ============================================================================
struct UsbMsg { uint8_t st, d1, d2, len; };
static QueueHandle_t usbQ = nullptr;

static usb_host_client_handle_t usbClient = nullptr;
static usb_device_handle_t usbDev = nullptr;
static usb_transfer_t *usbXfer = nullptr;
static uint8_t usbIntf = 0, usbEp = 0;
static uint16_t usbMps = 64;
static volatile bool xferBusy = false;
// OUT direction (BLE device -> piano). usbOutEp == 0 when the piano has no MIDI OUT endpoint.
static QueueHandle_t outQ = nullptr;
static usb_transfer_t *usbOutXfer = nullptr;
static volatile uint8_t usbOutEp = 0;
static uint16_t usbOutMps = 64;
static volatile bool outBusy = false;
static volatile bool closePending = false;
static volatile bool usbGoneNotesOff = false;
static char usbName[24] = "";

// Without this callback (CONFIG_USB_HOST_ENABLE_ENUM_FILTER_CALLBACK is on in the
// Arduino libs) ESP-IDF silently refuses to enumerate every device.
static bool enumFilter(const usb_device_desc_t *, uint8_t *bConfigurationValue) {
  *bConfigurationValue = 1;
  return true;
}

// One USB-MIDI event packet = 4 bytes: [cable|CIN] [midi0] [midi1] [midi2]
static void usbMidiPacket(const uint8_t *p) {
  uint8_t len;
  switch (p[0] & 0x0F) {
    case 0x8: case 0x9: case 0xA: case 0xB: case 0xE: len = 3; break;
    case 0xC: case 0xD:                               len = 2; break;
    default: return;  // sysex, system common, real-time: not forwarded
  }
  if (p[1] < 0x80 || p[1] >= 0xF0) return;
  UsbMsg m = {p[1], p[2], p[3], len};
  xQueueSend(usbQ, &m, 0);
}

static void submitIn() {
  usbXfer->device_handle = usbDev;
  usbXfer->bEndpointAddress = usbEp;
  usbXfer->num_bytes = usbMps;
  xferBusy = usb_host_transfer_submit(usbXfer) == ESP_OK;
}

static void xferCb(usb_transfer_t *t) {
  if (t->status == USB_TRANSFER_STATUS_COMPLETED) {
    for (int i = 0; i + 3 < t->actual_num_bytes; i += 4) usbMidiPacket(t->data_buffer + i);
    if (usbDev && !closePending) { submitIn(); return; }
  } else if (t->status != USB_TRANSFER_STATUS_NO_DEVICE && t->status != USB_TRANSFER_STATUS_CANCELED) {
    logf("[USB] transfer status %d\n", (int)t->status);
  }
  xferBusy = false;
}

static void outCb(usb_transfer_t *) { outBusy = false; }

// Send queued messages to the piano as USB-MIDI event packets (cable 0). Called from loop().
static void pumpUsbOut() {
  if (!usbDev || closePending || !usbOutEp || outBusy) return;
  uint8_t *p = usbOutXfer->data_buffer;
  int n = 0;
  UsbMsg m;
  while (n + 4 <= usbOutMps && xQueueReceive(outQ, &m, 0) == pdTRUE) {
    p[n++] = m.st >> 4;  // code index number = status high nibble for channel messages
    p[n++] = m.st;
    p[n++] = m.d1;
    p[n++] = m.d2;
  }
  if (!n) return;
  usbOutXfer->device_handle = usbDev;
  usbOutXfer->bEndpointAddress = usbOutEp;
  usbOutXfer->num_bytes = n;
  outBusy = true;
  if (usb_host_transfer_submit(usbOutXfer) != ESP_OK) outBusy = false;
}

// Queue a message for the piano (from the BLE task or loop())
static void sendToPiano(uint8_t st, uint8_t d1, uint8_t d2, uint8_t len) {
  if (!outQ || !usbOutEp) return;
  if (PIANO_OUT_CH >= 0) st = (st & 0xF0) | PIANO_OUT_CH;
  UsbMsg m = {st, d1, d2, len};
  xQueueSend(outQ, &m, 0);
}
static void pianoAllNotesOff() {
  if (outQ) xQueueReset(outQ);
  sendToPiano(0xB0, 123, 0, 3);
}

static void strDescToAscii(const usb_str_desc_t *s, char *out, size_t n) {
  out[0] = 0;
  if (!s) return;
  size_t chars = (s->bLength - 2) / 2, k = 0;
  for (size_t i = 0; i < chars && k + 1 < n; i++) {
    uint16_t c = s->wData[i];
    out[k++] = (c >= 32 && c < 127) ? (char)c : '?';
  }
  out[k] = 0;
}

static void deviceAdded(uint8_t addr) {
  usb_device_handle_t dev = nullptr;
  if (usb_host_device_open(usbClient, addr, &dev) != ESP_OK) { logf("[USB] open %u failed\n", addr); return; }

  const usb_device_desc_t *dd = nullptr;
  const usb_config_desc_t *cfg = nullptr;
  usb_device_info_t info;
  usb_host_get_device_descriptor(dev, &dd);
  usb_host_device_info(dev, &info);
  char name[24];
  strDescToAscii(info.str_desc_product, name, sizeof(name));
  if (!name[0] && dd) snprintf(name, sizeof(name), "%04X:%04X", dd->idVendor, dd->idProduct);
  logf("[USB] device %u: '%s' %04X:%04X class %02X\n", addr, name, dd ? dd->idVendor : 0,
       dd ? dd->idProduct : 0, dd ? dd->bDeviceClass : 0);

  if (dd && dd->bDeviceClass == USB_CLASS_HUB) {  // the hub itself: nothing to do
    usb_host_device_close(usbClient, dev);
    return;
  }
  if (usbDev || usb_host_get_active_config_descriptor(dev, &cfg) != ESP_OK) {
    usb_host_device_close(usbClient, dev);
    return;
  }

  // Look for an Audio / MIDI-Streaming interface with an IN (bulk or interrupt) endpoint
  const usb_intf_desc_t *cur = nullptr;
  bool vendorSeen = false, found = false;
  int off = 0;
  const usb_standard_desc_t *d = (const usb_standard_desc_t *)cfg;
  while (!found && (d = usb_parse_next_descriptor(d, cfg->wTotalLength, &off)) != nullptr) {
    if (d->bDescriptorType == USB_B_DESCRIPTOR_TYPE_INTERFACE) {
      cur = (const usb_intf_desc_t *)d;
      if (cur->bInterfaceClass == USB_CLASS_VENDOR_SPEC) vendorSeen = true;
    } else if (d->bDescriptorType == USB_B_DESCRIPTOR_TYPE_ENDPOINT && cur &&
               cur->bInterfaceClass == USB_CLASS_AUDIO && cur->bInterfaceSubClass == 3 &&
               cur->bAlternateSetting == 0) {
      const usb_ep_desc_t *ep = (const usb_ep_desc_t *)d;
      uint8_t type = ep->bmAttributes & USB_BM_ATTRIBUTES_XFERTYPE_MASK;
      if ((ep->bEndpointAddress & USB_B_ENDPOINT_ADDRESS_EP_DIR_MASK) &&
          (type == USB_BM_ATTRIBUTES_XFER_BULK || type == 3 /*interrupt*/)) {
        usbIntf = cur->bInterfaceNumber;
        usbEp = ep->bEndpointAddress;
        usbMps = ep->wMaxPacketSize & 0x7FF;
        if (usbMps == 0 || usbMps > 64) usbMps = 64;
        found = true;
      }
    }
  }

  // Second pass: the OUT (bulk or interrupt) endpoint of the same interface, if there is one
  usbOutEp = 0;
  if (found) {
    cur = nullptr;
    off = 0;
    d = (const usb_standard_desc_t *)cfg;
    while ((d = usb_parse_next_descriptor(d, cfg->wTotalLength, &off)) != nullptr) {
      if (d->bDescriptorType == USB_B_DESCRIPTOR_TYPE_INTERFACE) {
        cur = (const usb_intf_desc_t *)d;
      } else if (d->bDescriptorType == USB_B_DESCRIPTOR_TYPE_ENDPOINT && cur &&
                 cur->bInterfaceNumber == usbIntf && cur->bAlternateSetting == 0) {
        const usb_ep_desc_t *ep = (const usb_ep_desc_t *)d;
        uint8_t type = ep->bmAttributes & USB_BM_ATTRIBUTES_XFERTYPE_MASK;
        if (!(ep->bEndpointAddress & USB_B_ENDPOINT_ADDRESS_EP_DIR_MASK) &&
            (type == USB_BM_ATTRIBUTES_XFER_BULK || type == 3 /*interrupt*/)) {
          usbOutMps = ep->wMaxPacketSize & 0x7FF;
          if (usbOutMps == 0 || usbOutMps > 64) usbOutMps = 64;
          usbOutEp = ep->bEndpointAddress;
          break;
        }
      }
    }
  }

  if (!found) {
    if (vendorSeen) setUsb(RGB565_RED, "USB: %.12s vendor mode", name);
    else            setUsb(RGB565_RED, "USB: %.14s not MIDI", name);
    usb_host_device_close(usbClient, dev);
    return;
  }
  if (usb_host_interface_claim(usbClient, dev, usbIntf, 0) != ESP_OK) {
    setUsb(RGB565_RED, "USB: claim failed");
    usb_host_device_close(usbClient, dev);
    return;
  }
  usbDev = dev;
  memcpy(usbName, name, sizeof(usbName));
  logf("[USB] MIDI interface %u, IN endpoint 0x%02X, MPS %u, OUT endpoint 0x%02X\n", usbIntf, usbEp, usbMps,
       usbOutEp);
  setUsb(COL_OK, "USB: %.18s", name);
  submitIn();
}

static void deviceGone(usb_device_handle_t dev) {
  if (dev != usbDev) { usb_host_device_close(usbClient, dev); return; }
  closePending = true;
  usb_host_endpoint_halt(dev, usbEp);
  usb_host_endpoint_flush(dev, usbEp);
  if (usbOutEp) {
    usb_host_endpoint_halt(dev, usbOutEp);
    usb_host_endpoint_flush(dev, usbOutEp);
  }
}

static void clientEvent(const usb_host_client_event_msg_t *msg, void *) {
  if (msg->event == USB_HOST_CLIENT_EVENT_NEW_DEV) deviceAdded(msg->new_dev.address);
  else if (msg->event == USB_HOST_CLIENT_EVENT_DEV_GONE) deviceGone(msg->dev_gone.dev_hdl);
}

static void usbDaemonTask(void *) {
  for (;;) {
    uint32_t flags = 0;
    usb_host_lib_handle_events(portMAX_DELAY, &flags);
    if (flags & USB_HOST_LIB_EVENT_FLAGS_NO_CLIENTS) usb_host_device_free_all();
  }
}

static void usbClientTask(void *) {
  for (;;) {
    usb_host_client_handle_events(usbClient, pdMS_TO_TICKS(50));
    if (closePending && !xferBusy && !outBusy) {  // finish closing once the transfers have come back
      usb_host_interface_release(usbClient, usbDev, usbIntf);
      usb_host_device_close(usbClient, usbDev);
      usbDev = nullptr;
      usbOutEp = 0;
      closePending = false;
      usbGoneNotesOff = true;
      setUsb(RGB565_ORANGE, "USB: piano unplugged");
    }
  }
}

static bool startUsbHost() {
  USBHostBoardInit();
  usb_host_config_t hc = {};
  hc.intr_flags = ESP_INTR_FLAG_LEVEL1;
  hc.enum_filter_cb = enumFilter;
  esp_err_t err = usb_host_install(&hc);
  if (err != ESP_OK) { setUsb(RGB565_RED, "USB: host err %s", esp_err_to_name(err)); return false; }

  usb_host_client_config_t cc = {};
  cc.is_synchronous = false;
  cc.max_num_event_msg = 8;
  cc.async.client_event_callback = clientEvent;
  cc.async.callback_arg = nullptr;
  err = usb_host_client_register(&cc, &usbClient);
  if (err != ESP_OK) { setUsb(RGB565_RED, "USB: client err %s", esp_err_to_name(err)); return false; }

  usb_host_transfer_alloc(64, 0, &usbXfer);
  usbXfer->callback = xferCb;
  usbXfer->context = nullptr;
  usb_host_transfer_alloc(64, 0, &usbOutXfer);
  usbOutXfer->callback = outCb;
  usbOutXfer->context = nullptr;

  xTaskCreate(usbDaemonTask, "usbd", 4096, nullptr, 5, nullptr);
  xTaskCreate(usbClientTask, "usbc", 4096, nullptr, 5, nullptr);
  setUsb(RGB565_LIGHTGREY, "USB: plug in piano");
  return true;
}

// ---------- last event display ------------------------------------------------
static const char *NOTE_NAMES[] = {"C", "C#", "D", "D#", "E", "F", "F#", "G", "G#", "A", "A#", "B"};
static String lastText;
static bool lastDirty = false;
static uint32_t lastDraw = 0;

static void describe(const UsbMsg &m) {
  uint8_t t = m.st & 0xF0;
  char b[40];
  if (t == 0x90 && m.d2)       snprintf(b, sizeof(b), "Note %s%d  vel %u", NOTE_NAMES[m.d1 % 12], m.d1 / 12 - 1, m.d2);
  else if (t == 0x80 || t == 0x90) return;  // don't flood the display with note-offs
  else if (t == 0xB0)          snprintf(b, sizeof(b), "CC %u = %u", m.d1, m.d2);
  else if (t == 0xC0)          snprintf(b, sizeof(b), "Program %u", m.d1 + 1);
  else if (t == 0xE0)          snprintf(b, sizeof(b), "Pitch bend %d", (int)((m.d2 << 7) | m.d1) - 8192);
  else                         snprintf(b, sizeof(b), "%02X %02X %02X", m.st, m.d1, m.d2);
  lastText = b;
  lastDirty = true;
}

// ============================================================================
//  Master volume (KEY) - CC7 on all channels
// ============================================================================
static const uint8_t VOL_STEP = 2;         // CC7 units per ramp tick
static const uint32_t VOL_TICK_MS = 40;    // full range in about 2.5 s
static Preferences prefs;
static uint8_t masterVol = 100;
static int8_t volDir = -1;                 // direction of the next KEY press

static void sendVolume() {
  for (uint8_t ch = 0; ch < NUM_CH; ch++) queueMidi(0xB0 | ch, 7, masterVol);
  flushMidi();
}
static void drawVolume() {
  const int y = 152, bx = 118, bw = 196, bh = 14;
  gfx->fillRect(0, y, 320, 18, RGB565_BLACK);
  gfx->setTextColor(RGB565_YELLOW);
  gfx->setTextSize(2);
  gfx->setCursor(6, y + 1);
  gfx->printf("Vol%4u%c", masterVol, volDir < 0 ? 'v' : '^');
  gfx->drawRect(bx, y + 1, bw, bh, RGB565_YELLOW);
  int fill = (bw - 4) * masterVol / 127;
  gfx->fillRect(bx + 2, y + 3, fill, bh - 4, RGB565_YELLOW);
}
static void saveVolume() {
  prefs.putUChar("vol", masterVol);
  prefs.putChar("dir", volDir);
}

// ============================================================================
//  Demo song (BOOT long press) - checks the BLE side without the piano
// ============================================================================
static const uint8_t PAD_CHORDS[4][3] = {{57, 60, 64}, {53, 57, 60}, {55, 60, 64}, {55, 59, 62}};
static const uint8_t BASS_ROOT[4]     = {33, 29, 36, 31};
static const uint8_t BASS_STEP[]      = {0, 3, 6, 8, 10, 12, 14};
static const uint8_t BASS_OCT[]       = {0, 0, 12, 0, 0, 12, 0};

struct Ev { uint8_t step, note, len; };
static const Ev LEAD_AM[] = {{0, 76, 2}, {2, 74, 2}, {4, 72, 4}, {8, 69, 2}, {10, 72, 2}, {12, 74, 4}};
static const Ev LEAD_F[]  = {{0, 77, 4}, {4, 76, 2}, {6, 72, 2}, {8, 69, 6}, {14, 72, 2}};
static const Ev LEAD_C[]  = {{0, 76, 3}, {3, 79, 3}, {6, 76, 2}, {8, 74, 2}, {10, 72, 4}, {14, 74, 2}};
static const Ev LEAD_G[]  = {{0, 74, 4}, {4, 71, 2}, {6, 74, 2}, {8, 79, 6}, {14, 76, 2}};
struct Phrase { const Ev *ev; uint8_t n; };
#define PH(a) {a, (uint8_t)(sizeof(a) / sizeof(a[0]))}
static const Phrase LEAD[4] = {PH(LEAD_AM), PH(LEAD_F), PH(LEAD_C), PH(LEAD_G)};

enum : uint8_t { PAD = 1, BASS = 2, DRUMS = 4, HATS = 8, LEADP = 16, END = 32 };
struct Section { const char *name; uint8_t bars; uint8_t parts; };
static const Section SONG[] = {
    {"Intro",   4, PAD | HATS},
    {"Verse",   8, PAD | BASS | DRUMS | HATS},
    {"Chorus",  8, PAD | BASS | DRUMS | HATS | LEADP},
    {"Break",   4, PAD | LEADP},
    {"Verse 2", 4, PAD | BASS | DRUMS | HATS},
    {"Chorus",  8, PAD | BASS | DRUMS | HATS | LEADP},
    {"End",     1, END},
};
static const uint8_t NSEC = sizeof(SONG) / sizeof(SONG[0]);
static const uint32_t STEP_US = 60000000UL / BPM / 4;  // 16th notes

struct Active { uint8_t ch, note; uint32_t off; };
static Active active[64];
static uint8_t nActive = 0;
static bool playing = false;
static uint32_t tick = 0, nextStepUs = 0;
static uint8_t sec = 0, bar = 0, step = 0;

static void play(uint8_t ch, uint8_t note, uint8_t vel, uint8_t len) {
  queueMidi(0x90 | ch, note, vel);
  if (nActive < sizeof(active) / sizeof(active[0])) active[nActive++] = {ch, note, tick + len};
}
static void releaseNotes(bool all) {
  for (uint8_t i = 0; i < nActive;) {
    if (all || active[i].off <= tick) {
      queueMidi(0x80 | active[i].ch, active[i].note, 0);
      active[i] = active[--nActive];
    } else {
      i++;
    }
  }
}
static void showSongPos() {
  lastText = String("Song: ") + SONG[sec].name + " " + String(bar + 1) + "/" + String(SONG[sec].bars);
  lastDirty = true;
}
static void stopSong() {
  releaseNotes(true);
  for (uint8_t ch = 0; ch < NUM_CH; ch++) queueMidi(0xB0 | ch, 123, 0);
  flushMidi();
  playing = false;
  logf("[SONG] stopped\n");
  lastText = "Song stopped";
  lastDirty = true;
}
static void startSong() {
  nActive = 0;
  tick = 0;
  sec = bar = step = 0;
  playing = true;
  logf("[SONG] start\n");
  showSongPos();
  nextStepUs = micros();
}

static void doStep() {
  releaseNotes(false);
  if (sec >= NSEC) { stopSong(); return; }

  const Section &s = SONG[sec];
  const uint8_t chord = bar % 4;
  const bool lastBar = bar == s.bars - 1;
  const bool fill = lastBar && step >= 12 && sec + 1 < NSEC && (SONG[sec + 1].parts & DRUMS);

  if (s.parts & END) {
    if (step == 0) {
      for (uint8_t n : PAD_CHORDS[0]) play(CH_PAD, n, 90, 16);
      play(CH_BASS, BASS_ROOT[0], 115, 12);
      play(CH_LEAD, 69, 100, 12);
      play(CH_DRUM, DR_KICK, 127, 1);
      play(CH_DRUM, DR_CRASH, 110, 4);
    }
  } else {
    if ((s.parts & PAD) && step == 0)
      for (uint8_t n : PAD_CHORDS[chord]) play(CH_PAD, n, 80, 16);
    if (s.parts & BASS)
      for (uint8_t i = 0; i < sizeof(BASS_STEP); i++)
        if (BASS_STEP[i] == step) play(CH_BASS, BASS_ROOT[chord] + BASS_OCT[i], i == 0 ? 115 : 95, 2);
    if (s.parts & LEADP) {
      const Phrase &p = LEAD[chord];
      for (uint8_t i = 0; i < p.n; i++)
        if (p.ev[i].step == step) play(CH_LEAD, p.ev[i].note, 100, p.ev[i].len);
    }
    if (s.parts & DRUMS) {
      bool kick = (s.parts & LEADP) ? (step == 0 || step == 3 || step == 8 || step == 10)
                                    : (step == 0 || step == 7 || step == 8);
      if (kick) play(CH_DRUM, DR_KICK, 120, 1);
      if (!fill && (step == 4 || step == 12)) {
        play(CH_DRUM, DR_SNARE, 110, 1);
        play(CH_DRUM, DR_CLAP, 90, 1);
      }
      if (bar == 0 && step == 0 && (s.parts & LEADP)) play(CH_DRUM, DR_CRASH, 110, 4);
    }
    if ((s.parts & HATS) && !fill) {
      if (step == 14) play(CH_DRUM, DR_OHH, 80, 2);
      else if (step % 2 == 0) play(CH_DRUM, DR_CHH, step % 4 == 0 ? 85 : 55, 1);
    }
    if (fill) play(CH_DRUM, DR_SNARE, 70 + (step - 12) * 15, 1);
  }
  flushMidi();

  bool newBar = false;
  tick++;
  if (++step == 16) {
    step = 0;
    newBar = true;
    if (++bar >= s.bars) { bar = 0; sec++; }
  }
  if (newBar && sec < NSEC) {
    if (bar == 0) logf("[SONG] %s\n", SONG[sec].name);
    showSongPos();
  }
}

// ============================================================================
//  BLE connection
// ============================================================================
// ---------- follow device: a note received from the BLE device selects the piano's channel ----
// e.g. FM-1 with Melodee firmware sends the notes played on it on the selected part's channel.
static volatile int8_t followCh = -1;  // set from the BLE task, applied in loop()

static void parseBleIn(const uint8_t *d, size_t len) {  // BLE-MIDI packet from the device
  size_t i = 1;  // d[0] = header
  uint8_t st = 0;
  while (i < len) {
    if (d[i] & 0x80) {  // timestamp, maybe followed by a status byte
      i++;
      if (i < len && (d[i] & 0x80)) st = d[i++];
    }
    if (st < 0x80 || st >= 0xF0) {  // system / unknown: skip its data bytes
      while (i < len && !(d[i] & 0x80)) i++;
      continue;
    }
    uint8_t n = ((st & 0xE0) == 0xC0) ? 1 : 2;  // program change / pressure: 1 data byte
    if (i + n > len) break;
    if ((st & 0xF0) == 0x90 && d[i + 1] > 0 && (st & 0x0F) < NUM_CH) followCh = st & 0x0F;
    // BLE device -> piano: note on / off only (knobs and CCs of the device stay out of the piano)
    if (bleToUsb && ((st & 0xF0) == 0x80 || (st & 0xF0) == 0x90)) sendToPiano(st, d[i], d[i + 1], 3);
    i += n;
  }
}

static void setPart(uint8_t ch, const char *why) {
  if (ch == partCh) return;
  allNotesOff(partCh);
  flushMidi();
  partCh = ch;
  logf("[PART] piano -> ch%u (%s)\n", partCh + 1, why);
  drawPart();
}

class ClientCB : public NimBLEClientCallbacks {
  void onDisconnect(NimBLEClient *c, int reason) override {
    logf("[BLE] disconnected (reason %d)\n", reason);
    midiChr = nullptr;
    pianoAllNotesOff();  // don't leave notes hanging on the piano
  }
};
static ClientCB clientCB;

static void onBleNotify(NimBLERemoteCharacteristic *, uint8_t *data, size_t len, bool) {
  if (len == 3 && data[2] == 0xFE) return;  // active sensing only
  parseBleIn(data, len);
  char b[160];
  int k = snprintf(b, sizeof(b), "[BLE in]");
  for (size_t i = 0; i < len && k < (int)sizeof(b) - 4; i++) k += snprintf(b + k, sizeof(b) - k, " %02X", data[i]);
  logf("%s\n", b);
}

static bool scanAndConnect() {
  if (!client) {
    client = NimBLEDevice::createClient();
    client->setClientCallbacks(&clientCB, false);
    client->setConnectionParams(6, 12, 0, 200);  // 7.5-15 ms interval: low latency
  }
  // Address of the last device we connected to (saved in flash)
  String savedAddr = prefs.isKey("addr") ? prefs.getString("addr", "") : String();
  uint8_t savedType = prefs.getUChar("atype", 1);

  bleLine(RGB565_CYAN, "BLE: scanning for MIDI");
  logf("[BLE] scanning 4 s ...\n");
  NimBLEScan *scan = NimBLEDevice::getScan();
  scan->setActiveScan(true);
  scan->setInterval(100);
  scan->setWindow(99);
  NimBLEScanResults res = scan->getResults(4000, false);

  const NimBLEAdvertisedDevice *target = nullptr, *nameMatch = nullptr, *savedMatch = nullptr;
  for (auto it = res.begin(); it != res.end(); ++it) {
    const NimBLEAdvertisedDevice *d = *it;
    bool isMidi = d->isAdvertisingService(MIDI_SERVICE);
    bool nameHit = NAME_HINT[0] && d->haveName() && d->getName().find(NAME_HINT) != std::string::npos;
    bool saved = savedAddr.length() && savedAddr.equalsIgnoreCase(d->getAddress().toString().c_str());
    if (isMidi || nameHit || saved || d->haveName())
      logf("  %s  rssi %d  name '%s'  adv %u%s%s%s%s\n", d->getAddress().toString().c_str(), d->getRSSI(),
           d->getName().c_str(), d->getAdvType(), d->isConnectable() ? "" : " (not connectable)",
           isMidi ? "  [MIDI]" : "", nameHit ? "  [name match]" : "", saved ? "  [saved]" : "");
    if (isMidi && (!target || saved)) target = d;  // prefer the last device used
    if (nameHit && !nameMatch) nameMatch = d;
    if (saved && !savedMatch) savedMatch = d;
  }
  if (!target) target = nameMatch;
  if (!target) target = savedMatch;

  bool ok = false;
  if (target) {
    peerName = target->getName();
    logf("[BLE] connecting to '%s' (%s)\n", peerName.c_str(), target->getAddress().toString().c_str());
    bleLine(RGB565_YELLOW, String("BLE: connecting ") + peerName.c_str());
    NimBLEAdvertisedDevice copy = *target;
    scan->clearResults();
    client->setConnectTimeout(8000);
    ok = client->connect(&copy);
  } else {
    scan->clearResults();
    if (savedAddr.length()) {
      // Not advertising in a way we recognise: try the saved address directly
      logf("[BLE] not seen in scan, trying saved device %s\n", savedAddr.c_str());
      bleLine(RGB565_YELLOW, "BLE: trying saved device");
      peerName = "";
      client->setConnectTimeout(3000);
      ok = client->connect(NimBLEAddress(std::string(savedAddr.c_str()), savedType));
    }
    if (!ok) {
      logf("[BLE] no MIDI device found\n");
      bleLine(RGB565_RED, "BLE: no MIDI device");
      delay(500);
      return false;
    }
  }
  if (!ok) {
    logf("[BLE] connect failed\n");
    bleLine(RGB565_RED, "BLE: connect failed");
    delay(1000);
    return false;
  }

  NimBLERemoteService *svc = client->getService(MIDI_SERVICE);
  if (!svc) {
    logf("[BLE] device has no MIDI service\n");
    client->disconnect();
    bleLine(RGB565_RED, "BLE: no MIDI service");
    delay(1000);
    return false;
  }
  midiChr = svc->getCharacteristic(MIDI_CHAR);
  if (!midiChr) {
    logf("[BLE] no MIDI characteristic\n");
    client->disconnect();
    return false;
  }
  if (peerName.empty()) {  // direct connect: read the device name
    NimBLERemoteService *gap = client->getService(NimBLEUUID((uint16_t)0x1800));
    NimBLERemoteCharacteristic *nm = gap ? gap->getCharacteristic(NimBLEUUID((uint16_t)0x2A00)) : nullptr;
    peerName = nm ? std::string(nm->readValue()) : std::string("BLE MIDI");
  }
  if (midiChr->canNotify()) midiChr->subscribe(true, onBleNotify);

  NimBLEAddress a = client->getPeerAddress();
  prefs.putString("addr", a.toString().c_str());
  prefs.putUChar("atype", a.getType());
  logf("[BLE] connected to '%s' %s (type %u), MTU %u\n", peerName.c_str(), a.toString().c_str(),
       a.getType(), client->getMTU());
  bleLine(COL_OK, String("BLE: ") + peerName.c_str());
  return true;
}

// ============================================================================
//  Arduino
// ============================================================================
void setup() {
  pinMode(PIN_LCD_POWER, OUTPUT);
  digitalWrite(PIN_LCD_POWER, HIGH);
  pinMode(PIN_LCD_BL, OUTPUT);
  digitalWrite(PIN_LCD_BL, HIGH);
  pinMode(PIN_BTN_BOOT, INPUT_PULLUP);
  pinMode(PIN_BTN_KEY, INPUT_PULLUP);

  Serial0.begin(115200);  // UART0 on GPIO43/44: logs in every mode
  Serial.begin(115200);   // native USB (Serial/JTAG): only usable in PC mode

  gfx->begin();
  gfx->fillScreen(RGB565_BLACK);
  drawLine(6, 22, RGB565_WHITE, 2, "MIDI USB <-> BLE MIDI");
  bleLine(RGB565_LIGHTGREY, "BLE: -");
  prefs.begin("bridge", false);
  bleToUsb = prefs.getBool("b2u2", false);
  drawPart();
  masterVol = prefs.getUChar("vol", 100);
  volDir = prefs.getChar("dir", -1) < 0 ? -1 : 1;
  drawVolume();

  // PC on the USB-C? (it sends USB frames). Give it time to enumerate.
  uint32_t t0 = millis();
  while (millis() - t0 < 1500 && !Serial.isPlugged()) delay(20);
  bool keyHeld = digitalRead(PIN_BTN_KEY) == LOW;
  pcMode = Serial.isPlugged() || keyHeld;
  logf("\n=== MIDI USB <-> BLE-MIDI bridge ===\n");
  logf("mode: %s%s\n", pcMode ? "PC (USB host off)" : "USB HOST", keyHeld ? " (KEY held)" : "");

  usbQ = xQueueCreate(256, sizeof(UsbMsg));
  outQ = xQueueCreate(128, sizeof(UsbMsg));
  if (pcMode) {
    setUsb(RGB565_LIGHTGREY, "USB: PC mode, host off");
  } else {
    Serial.end();  // the native USB port becomes the USB host
    startUsbHost();
  }

  NimBLEDevice::init("ESP32-MIDI-Bridge");
  NimBLEDevice::setPower(9);  // dBm
  NimBLEDevice::setSecurityAuth(false, false, false);  // "just works", no bonding
}

static void handleButtons() {
  static bool bootPrev = true, keyPrev = true, bootLongDone = false;
  static uint32_t lastPoll = 0, bootDownAt = 0, lastVolTick = 0;
  if (millis() - lastPoll < 20) return;  // 20 ms poll = debounce
  lastPoll = millis();

  bool boot = digitalRead(PIN_BTN_BOOT) == HIGH;  // HIGH = released
  bool key = digitalRead(PIN_BTN_KEY) == HIGH;

  // BOOT + KEY together for 0.8 s: toggle BLE device -> piano. Other button actions are
  // suspended until both buttons are released again.
  static bool comboOn = false, comboDone = false;
  static uint32_t comboAt = 0;
  if (!boot && !key && !comboOn) { comboOn = true; comboDone = false; comboAt = millis(); }
  if (comboOn) {
    if (!comboDone && millis() - comboAt > 800) {
      comboDone = true;
      bleToUsb = !bleToUsb;
      prefs.putBool("b2u2", bleToUsb);
      if (!bleToUsb) pianoAllNotesOff();
      logf("[MODE] BLE device -> piano %s\n", bleToUsb ? "ON" : "off");
      drawPart();
    }
    if (boot && key) comboOn = false;
    bootLongDone = true;  // no channel change / demo song when the BOOT button is released
    bootPrev = boot;
    keyPrev = key;
    return;
  }

  // BOOT: short = next MIDI channel for the piano, long (1 s) = demo song
  if (!boot && bootPrev) { bootDownAt = millis(); bootLongDone = false; }
  if (!boot && !bootLongDone && millis() - bootDownAt > 1000) {
    bootLongDone = true;
    if (playing) stopSong();
    else if (midiChr) startSong();
  }
  if (boot && !bootPrev && !bootLongDone) {
    setPart((partCh + 1) % NUM_CH, "BOOT");
  }

  // KEY: master volume. Held = ramp in volDir; each release flips the direction.
  bool keyDown = !key && keyPrev;
  if (!key && (keyDown || millis() - lastVolTick >= VOL_TICK_MS)) {
    lastVolTick = millis();
    int v = (int)masterVol + volDir * VOL_STEP;
    v = v < 0 ? 0 : (v > 127 ? 127 : v);
    if (v != masterVol) {
      masterVol = v;
      sendVolume();
      drawVolume();
    }
  }
  if (key && !keyPrev) {
    volDir = -volDir;
    saveVolume();
    drawVolume();
    logf("[VOL] master volume %u\n", masterVol);
  }

  bootPrev = boot;
  keyPrev = key;
}

// ---------- PC-mode test commands (one per line on the COM port) ---------------
//   sweep          play C4 on MIDI channels 1..16, one after the other
//   note <ch> [n]  play note n (default 60) on channel ch (1..16)
//   msg <text>     show a message on the LCD
static void testNote(uint8_t ch, uint8_t note) {
  drawLine(92, 28, RGB565_MAGENTA, 3, "TEST ch " + String(ch + 1));
  logf("[TEST] ch %u note %u\n", ch + 1, note);
  queueMidi(0x90 | ch, note, 110);
  flushMidi();
  delay(700);
  queueMidi(0x80 | ch, note, 0);
  flushMidi();
  delay(800);
}
static void serialCommands() {
  static String line;
  while (Serial.available()) {
    char c = Serial.read();
    if (c != '\n' && c != '\r') { line += c; continue; }
    line.trim();
    if (line == "sweep") {
      for (uint8_t ch = 0; ch < 16 && midiChr; ch++) testNote(ch, 60);
      logf("[TEST] sweep done\n");
      drawPart();
    } else if (line.startsWith("note ")) {
      int ch = 0, n = 60;
      sscanf(line.c_str() + 5, "%d %d", &ch, &n);
      if (ch >= 1 && ch <= 16 && n >= 0 && n < 128) testNote(ch - 1, n);
      drawPart();
    } else if (line == "gatt" && client && client->isConnected()) {
      for (NimBLERemoteService *svc : client->getServices(true)) {
        logf("[GATT] service %s\n", svc->getUUID().toString().c_str());
        for (NimBLERemoteCharacteristic *ch : svc->getCharacteristics(true)) {
          logf("[GATT]   char %s  %s%s%s%s%s\n", ch->getUUID().toString().c_str(),
               ch->canRead() ? "read " : "", ch->canWrite() ? "write " : "",
               ch->canWriteNoResponse() ? "writeNR " : "", ch->canNotify() ? "notify " : "",
               ch->canIndicate() ? "indicate" : "");
          if (ch->canRead()) {
            std::string v = ch->readValue();
            char b[120];
            int k = 0;
            for (size_t i = 0; i < v.size() && i < 24; i++) k += snprintf(b + k, sizeof(b) - k, "%02X ", (uint8_t)v[i]);
            b[k] = 0;
            logf("[GATT]     value (%u) %s\n", (unsigned)v.size(), b);
          }
        }
      }
      logf("[GATT] done\n");
    } else if (line == "disc" && client && client->isConnected()) {  // clean BLE disconnect
      logf("[TEST] clean disconnect\n");
      client->disconnect();
    } else if (line.startsWith("addr ")) {  // addr <mac> [type]: set the saved device address
      char mac[24] = "";
      int type = 1;
      sscanf(line.c_str() + 5, "%23s %d", mac, &type);
      prefs.putString("addr", mac);
      prefs.putUChar("atype", type);
      logf("[TEST] saved device address %s type %d\n", mac, type);
    } else if (line.startsWith("msg ")) {
      drawLine(92, 56, RGB565_MAGENTA, 2, line.substring(4));
      logf("[TEST] msg %s\n", line.c_str() + 4);
    }
    line = "";
  }
}

void loop() {
  // display updates coming from the USB task
  if (usbDirty) { usbDirty = false; drawLine(64, 20, usbColor, 2, usbText); }
  if (lastDirty && millis() - lastDraw > 60) {
    lastDirty = false;
    lastDraw = millis();
    drawLine(128, 20, RGB565_WHITE, 2, lastText);
  }

  if (!client || !client->isConnected() || !midiChr) {
    playing = false;
    nActive = 0;
    pktLen = 0;
    if (pcMode) serialCommands();
    if (scanAndConnect()) {
      xQueueReset(usbQ);  // drop anything played while we were not connected
      sendVolume();  // the device gets the saved master volume on every connect
      logf("[VOL] sent master volume %u\n", masterVol);
    }
    return;
  }

  // follow device: a note received from it selects the piano's channel
  if (followCh >= 0) {
    int8_t ch = followCh;
    followCh = -1;
    setPart(ch, "BLE");
  }

  // piano -> BLE device
  UsbMsg m;
  bool any = false;
  while (xQueueReceive(usbQ, &m, 0) == pdTRUE) {
    queueMidi((m.st & 0xF0) | partCh, m.d1, m.d2, m.len);
    describe(m);
    any = true;
  }
  if (usbGoneNotesOff) { usbGoneNotesOff = false; allNotesOff(partCh); any = true; }
  if (any) flushMidi();

  // BLE device -> piano
  pumpUsbOut();

  // demo song
  if (playing && (int32_t)(micros() - nextStepUs) >= 0) {
    doStep();
    nextStepUs += STEP_US;
    if ((int32_t)(micros() - nextStepUs) > (int32_t)(4 * STEP_US)) nextStepUs = micros();
  }

  handleButtons();
  if (pcMode) serialCommands();
  delay(1);
}
