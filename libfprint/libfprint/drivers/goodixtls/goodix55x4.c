// Goodix Tls driver for libfprint

// Copyright (C) 2021 Alexander Meiler <alex.meiler@protonmail.com>
// Copyright (C) 2021 Matthieu CHARETTE <matthieu.charette@gmail.com>
// Copyright (C) 2021 Alireza S.N. <alireza6677@gmail.com>

// This library is free software; you can redistribute it and/or
// modify it under the terms of the GNU Lesser General Public
// License as published by the Free Software Foundation; either
// version 2.1 of the License, or (at your option) any later version.

// This library is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
// Lesser General Public License for more details.

// You should have received a copy of the GNU Lesser General Public
// License along with this library; if not, write to the Free Software
// Foundation, Inc., 51 Franklin Street, Fifth Floor, Boston, MA 02110-1301 USA

#include "fp-device.h"
#include "fp-image-device.h"
#include "fp-image.h"
#include "fpi-context.h"
#include "fpi-image-device.h"
#include "fpi-image.h"
#include "fpi-ssm.h"
#include "glibconfig.h"
#include "gusb/gusb-device.h"
#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#define FP_COMPONENT "goodixtls55x4"

#include <glib.h>
#include <string.h>

#include "drivers_api.h"
#include "goodix.h"
#include "goodix55x4.h"
#include "goodix_proto.h"

#define GOODIX55X4_WIDTH 108
#define GOODIX55X4_HEIGHT 88
#define GOODIX55X4_SCAN_WIDTH 108
#define GOODIX55X4_FRAME_SIZE (GOODIX55X4_WIDTH * GOODIX55X4_HEIGHT)
// For every 4 pixels there are 6 bytes and there are 8 extra start bytes and 5
// extra end
#define GOODIX55X4_RAW_FRAME_SIZE                                              \
  (GOODIX55X4_HEIGHT * GOODIX55X4_SCAN_WIDTH) / 4 * 6

// Capture flow reverse-engineered from Lenovo's Windows driver (Wbdi.dll,
// LogicMilanFSeries.c / MilanFSer*.c / FpMcuCmd.c) for 27c6:55a4:
//  - the config is patched with this sensor's OTP calibration (tcode, FDT
//    delta, FDT offset) before upload;
//  - FDT (finger detect) thresholds are computed from live per-area readings
//    ("manual" FDT), so the MCU's finger-down event fires on a real touch;
//  - the image is read immediately on the finger-down event: ridges on this
//    sensor are only visible during the first moments of contact;
//  - finger-up thresholds come from the values in the finger-down event.
#define GOODIX55X4_FDT_AREAS 12
#define GOODIX55X4_FDT_LEN (GOODIX55X4_FDT_AREAS * 2)
#define GOODIX55X4_DEFAULT_TCODE 0x80
#define GOODIX55X4_DEFAULT_DELTA 0x15
// Image sensing time code: 3/5 of the OTP-calibrated value keeps ridge valleys
// open when a moist fingertip couples strongly.
#define GOODIX55X4_IMAGE_TCODE_NUM 3
#define GOODIX55X4_IMAGE_TCODE_DEN 5
#define GOODIX55X4_GATE_TCODE 0x90
// Ridge score and valley-depth gates scaled by image tcode / 0x90.
#define GOODIX55X4_MIN_RIDGE_ENROLL 16.0
#define GOODIX55X4_MIN_RIDGE_VERIFY 14.0
#define GOODIX55X4_MIN_COHERENCE_ENROLL 0.0
#define GOODIX55X4_MIN_COHERENCE_VERIFY 0.0
#define GOODIX55X4_MIN_VALLEY_ENROLL 0.18
#define GOODIX55X4_MIN_VALLEY_VERIFY 0.10

// Tuning without rebuilding via fprintd environment variables:
// GOODIX55X4_ENROLL_GATE, GOODIX55X4_VERIFY_GATE, GOODIX55X4_MATCH_THRESHOLD.
static double env_double(const char *name, double fallback) {
  const char *v = g_getenv(name);
  if (!v || !*v)
    return fallback;
  gchar *end = NULL;
  double d = g_ascii_strtod(v, &end);
  return (end && *end == '\0' && d >= 0 && d < 100000) ? d : fallback;
}

// Let a lifted finger clear the sensor before re-reading the FDT base.
#define GOODIX55X4_SETTLE_MS 250
#define GOODIX55X4_BASE_TYPICAL 4300
#define GOODIX55X4_BASE_MIN_PERCENT 94
#define GOODIX55X4_BASE_FINGER_PERCENT 80
#define GOODIX55X4_BASE_DRIFT_PERCENT 90
#define GOODIX55X4_BASE_RISE_PERCENT 102
#define GOODIX55X4_BASE_WAIT_READS 6
#define GOODIX55X4_ENROLL_LIFT_READS 4
#define GOODIX55X4_VERIFY_LIFT_READS 55
#define GOODIX55X4_LIFT_WAIT_READS 20
// Debug aid: if this directory exists, every capture is saved there.
#define GOODIX55X4_DEBUG_DIR "/var/lib/fprint/debug"

typedef enum {
  GOODIX55X4_LED_UNKNOWN = 0,
  GOODIX55X4_LED_OFF,
  GOODIX55X4_LED_ON,
} Goodix55X4LedState;

typedef unsigned short Goodix55X4Pix;

struct _FpiDeviceGoodixTls55X4 {
  FpiDeviceGoodixTls parent;

  guint8 *otp;

  GSList *frames;

  guint8 config[256];
  guint16 fdt_delta;
  guint16 fdt_vals[GOODIX55X4_FDT_AREAS];
  guint16 event_vals[GOODIX55X4_FDT_AREAS];
  guint16 event_touch_flag;
  guint16 image_tcode;
  guint32 base_sum;
  guint32 base_max;
  guint32 base_prev;
  guint base_reads;
  guint finger_reads;
  gint64 armed_at;
  FpiSsm *scan_ssm;
  GSource *settle_source;
  int settle_state;
  gboolean deactivating;
  gboolean rearm_after_lift;
  Goodix55X4LedState led_state;
  gboolean led_want_on;
  gboolean led_active;

  Goodix55X4Pix empty_img[GOODIX55X4_FRAME_SIZE];
};

G_DECLARE_FINAL_TYPE(FpiDeviceGoodixTls55X4, fpi_device_goodixtls55x4, FPI,
                     DEVICE_GOODIXTLS55X4, FpiDeviceGoodixTls);

G_DEFINE_TYPE(FpiDeviceGoodixTls55X4, fpi_device_goodixtls55x4,
              FPI_TYPE_DEVICE_GOODIXTLS);

static void goodix55X4_reset_state(FpiDeviceGoodixTls55X4 *self) {}

// ---- ACTIVE SECTION START ----

enum activate_states {
  ACTIVATE_READ_AND_NOP,
  ACTIVATE_ENABLE_CHIP,
  ACTIVATE_NOP,
  ACTIVATE_CHECK_FW_VER,
  ACTIVATE_CHECK_PSK,
  ACTIVATE_WRITE_PSK,
  ACTIVATE_RESET,
  ACTIVATE_SET_MCU_IDLE,
  ACTIVATE_READ_OTP,
  ACTIVATE_SET_MCU_CONFIG,
  ACTIVATE_NUM_STATES,
};

static void check_none(FpDevice *dev, gpointer user_data, GError *error) {
  if (error) {
    fpi_ssm_mark_failed(user_data, error);
    return;
  }

  fpi_ssm_next_state(user_data);
}

static void config_fix_checksum(guint8 *cfg) {
  guint16 sum = 0xA5A5;
  for (int i = 0; i < 254; i += 2)
    sum += cfg[i] | (cfg[i + 1] << 8);
  sum = 0x10000 - sum;
  cfg[254] = sum & 0xFF;
  cfg[255] = sum >> 8;
}

// Set a tag's 16-bit value inside the config section described by
// cfg[sect_byte] (offset) and cfg[sect_byte + 1] (size); entries are
// 4 bytes: tag (LE16), value (LE16). Mirrors Wbdi.dll 0x54db0.
static gboolean config_set_tag(guint8 *cfg, int sect_byte, guint16 tag,
                               guint16 value, gboolean keep_high) {
  int base = cfg[sect_byte], size = cfg[sect_byte + 1];
  for (int e = base; e + 3 < 256 && e < base + size; e += 4) {
    if ((cfg[e] | (cfg[e + 1] << 8)) == tag) {
      if (keep_high)
        value = ((cfg[e + 2] | (cfg[e + 3] << 8)) & 0xFF00) | value;
      cfg[e + 2] = value & 0xFF;
      cfg[e + 3] = value >> 8;
      return TRUE;
    }
  }
  return FALSE;
}

// OTP decoding from Wbdi.dll _MilanFSerGetTcodeAndDiffFromOtp (0x64530)
// and _MilanFSerGetFdtOffsetFromOtp (0x64370).
static void on_read_otp(FpDevice *dev, guint8 *data, guint16 len,
                        gpointer user_data, GError *error) {
  FpiDeviceGoodixTls55X4 *self = FPI_DEVICE_GOODIXTLS55X4(dev);
  guint16 tcode = GOODIX55X4_DEFAULT_TCODE, delta = GOODIX55X4_DEFAULT_DELTA;
  guint8 offset = 0;

  if (error) {
    fpi_ssm_mark_failed(user_data, error);
    return;
  }

  memcpy(self->config, goodix_55x4_config, sizeof(self->config));
  if (len >= 0x20 && data[0x16] != 0 && data[0x16] + data[0x17] == 0xFF) {
    guint8 v = data[0x16];
    tcode = ((v >> 4) + 1) << 4;
    delta = ((((v & 0xF) + 2) * 100) << 8) / tcode / 3 >> 4;
  } else {
    fp_warn("OTP calibration missing, using default tcode/delta");
  }
  if (len >= 0x20) {
    guint8 b = data[0x11];
    guint8 f0 = b & 3, f2 = (~b >> 2) & 3, f4 = (b >> 4) & 3;
    if (f0 == f4 || f0 == f2)
      offset = f0;
    else if (f4 == f2)
      offset = f4;
  }
  self->fdt_delta = delta;
  guint16 default_tcode =
      MAX(0x30, tcode * GOODIX55X4_IMAGE_TCODE_NUM /
                    GOODIX55X4_IMAGE_TCODE_DEN / 0x10 * 0x10);
  guint16 image_tcode = (guint16)env_double("GOODIX55X4_TCODE", default_tcode);
  if (image_tcode < 0x10 || image_tcode > 0x100)
    image_tcode = default_tcode;
  self->image_tcode = image_tcode;
  config_set_tag(self->config, 9, 0x5C, image_tcode, FALSE);

  guint16 trigger_delta = (guint16)env_double("GOODIX55X4_FDT_DELTA", delta);
  if (trigger_delta < 4 || trigger_delta > 0x7f)
    trigger_delta = delta;
  config_set_tag(self->config, 5, 0x82, (trigger_delta << 8) | 0x80, FALSE);
  if (offset > 0)
    config_set_tag(self->config, 5, 0x56, offset + 8, TRUE);
  config_fix_checksum(self->config);
  g_print("OTP calibration: tcode 0x%x (image 0x%x), fdt delta 0x%x "
          "(trigger 0x%x), fdt offset %u\n",
          tcode, image_tcode, delta, trigger_delta, offset);
  fpi_ssm_next_state(user_data);
}

static void check_firmware_version(FpDevice *dev, gchar *firmware,
                                   gpointer user_data, GError *error) {
  if (error) {
    fpi_ssm_mark_failed(user_data, error);
    return;
  }

  fp_dbg("Device firmware: \"%s\"", firmware);
  g_print("%s\n", firmware);

  const char *app = firmware ? strstr(firmware, "_RTSEC_APP_") : NULL;
  if (!firmware ||
      !g_str_has_prefix(firmware, GOODIX_55X4_FIRMWARE_FAMILY_PREFIX) ||
      !app) {
    g_set_error(&error, G_IO_ERROR, G_IO_ERROR_INVALID_DATA,
                "Invalid device firmware: \"%s\"", firmware);
    fpi_ssm_mark_failed(user_data, error);
    return;
  }

  guint64 rev = g_ascii_strtoull(app + strlen("_RTSEC_APP_"), NULL, 10);
  // Universal Lenovo firmware (>= 10060) drops the TLS session if sent 0xd4.
  goodix_set_skip_tls_established(dev, rev >= 10060);

  fpi_ssm_next_state(user_data);
}

static void check_reset(FpDevice *dev, gboolean success, guint16 number,
                        gpointer user_data, GError *error) {
  if (error) {
    fpi_ssm_mark_failed(user_data, error);
    return;
  }

  if (!success) {
    g_set_error(&error, G_IO_ERROR, G_IO_ERROR_FAILED,
                "Failed to reset device");
    fpi_ssm_mark_failed(user_data, error);
    return;
  }

  fp_dbg("Device reset number: %d", number);

  if (number != GOODIX_55X4_RESET_NUMBER) {
    g_set_error(&error, G_IO_ERROR, G_IO_ERROR_INVALID_DATA,
                "Invalid device reset number: %d", number);
    fpi_ssm_mark_failed(user_data, error);
    return;
  }

  fpi_ssm_next_state(user_data);
}

static void check_preset_psk_read(FpDevice *dev, gboolean success,
                                  guint32 flags, guint8 *psk, guint16 length,
                                  gpointer user_data, GError *error) {
  g_autofree gchar *psk_str = data_to_str(psk, length);

  if (error) {
    fpi_ssm_mark_failed(user_data, error);
    return;
  }

  if (!success) {
    g_set_error(&error, G_IO_ERROR, G_IO_ERROR_FAILED,
                "Failed to read PSK from device");
    fpi_ssm_mark_failed(user_data, error);
    return;
  }

  fp_dbg("Device PSK: 0x%s", psk_str);
  fp_dbg("Device PSK flags: 0x%08x", flags);

  if (flags != GOODIX_55X4_PSK_FLAGS) {
    g_set_error(&error, G_IO_ERROR, G_IO_ERROR_INVALID_DATA,
                "Invalid device PSK flags: 0x%08x", flags);
    fpi_ssm_mark_failed(user_data, error);
    return;
  }

  if (length != sizeof(goodix_55x4_psk_0)) {
    g_set_error(&error, G_IO_ERROR, G_IO_ERROR_INVALID_DATA,
                "Invalid device PSK: 0x%s", psk_str);
    fpi_ssm_mark_failed(user_data, error);
    return;
  }

  if (memcmp(psk, goodix_55x4_psk_0, sizeof(goodix_55x4_psk_0)) == 0) {
    /* Device already provisioned with the expected PMK hash; skip the write. */
    fpi_ssm_jump_to_state(user_data, ACTIVATE_RESET);
    return;
  }

  /* Device was provisioned with a different PSK (e.g. by Windows). Fall through
   * to ACTIVATE_WRITE_PSK to (re)provision it with the known white-box PSK so
   * the all-zeros TLS-PSK handshake will succeed. */
  fp_warn("Device PSK 0x%s does not match expected; will write known PSK to "
          "(re)provision the sensor",
          psk_str);
  fpi_ssm_next_state(user_data);
}

static void check_psk_write(FpDevice *dev, gboolean success, gpointer user_data,
                            GError *error) {
  if (error) {
    fpi_ssm_mark_failed(user_data, error);
    return;
  }
  if (!success) {
    g_set_error(&error, G_IO_ERROR, G_IO_ERROR_FAILED,
                "Failed to write PSK to device");
    fpi_ssm_mark_failed(user_data, error);
    return;
  }
  fp_info("Device PSK (re)provisioned successfully");
  fpi_ssm_next_state(user_data);
}

static void check_idle(FpDevice *dev, gpointer user_data, GError *err) {
  if (err) {
    fpi_ssm_mark_failed(user_data, err);
    return;
  }
  fpi_ssm_next_state(user_data);
}

static void check_sleep_realtek(FpDevice *dev, gboolean success,
                                gpointer user_data, GError *err) {
  if (err) {
    fpi_ssm_mark_failed(user_data, err);
    return;
  }
  if (!success) {
    fpi_ssm_mark_failed(user_data,
                        g_error_new(FP_DEVICE_ERROR, FP_DEVICE_ERROR_PROTO,
                                    "failed to put into sleep mode (realtek)"));
    return;
  }
  g_print("Device is now on sleep\n");
  fpi_ssm_next_state(user_data);
}

static void check_config_upload(FpDevice *dev, gboolean success,
                                gpointer user_data, GError *error) {
  if (error) {
    fpi_ssm_mark_failed(user_data, error);
  } else if (!success) {
    fpi_ssm_mark_failed(user_data,
                        g_error_new(FP_DEVICE_ERROR, FP_DEVICE_ERROR_PROTO,
                                    "failed to upload mcu config"));
  } else {
    fpi_ssm_next_state(user_data);
  }
}

static void activate_run_state(FpiSsm *ssm, FpDevice *dev) {
  switch (fpi_ssm_get_cur_state(ssm)) {
  case ACTIVATE_READ_AND_NOP:
    g_print("Read and NO OP\n");
    goodix_start_read_loop(dev);
    goodix_send_nop(dev, check_none, ssm);
    break;

  case ACTIVATE_ENABLE_CHIP:
    g_print("Enable Chip\n");
    goodix_send_enable_chip(dev, TRUE, check_none, ssm);
    break;

  case ACTIVATE_NOP:
    g_print("NO OP\n");
    goodix_send_nop(dev, check_none, ssm);
    break;

  case ACTIVATE_CHECK_FW_VER:
    g_print("Checking FW\n");
    goodix_send_firmware_version(dev, check_firmware_version, ssm);
    break;

  case ACTIVATE_CHECK_PSK:
    g_print("Checking PSK\n");
    goodix_send_preset_psk_read(dev, GOODIX_55X4_PSK_FLAGS, 32,
                                check_preset_psk_read, ssm);
    break;

  case ACTIVATE_WRITE_PSK:
    g_print("Writing PSK\n");
    goodix_send_preset_psk_write(dev, GOODIX_55X4_PSK_WRITE_FLAGS,
                                 goodix_55x4_psk_white_box,
                                 sizeof(goodix_55x4_psk_white_box), NULL,
                                 check_psk_write, ssm);
    break;

  case ACTIVATE_RESET:
    g_print("Reset Device\n");
    goodix_send_reset(dev, TRUE, 20, check_reset, ssm);
    break;

  case ACTIVATE_SET_MCU_IDLE:
    g_print("Device IDLE\n");
    goodix_send_mcu_switch_to_idle_mode(dev, 20, check_idle, ssm);
    break;

  case ACTIVATE_READ_OTP:
    g_print("Reading OTP\n");
    goodix_send_read_otp(dev, on_read_otp, ssm);
    break;

  case ACTIVATE_SET_MCU_CONFIG:
    g_print("Uploading calibrated Device Config\n");
    goodix_send_upload_config_mcu(dev, FPI_DEVICE_GOODIXTLS55X4(dev)->config,
                                  sizeof(FPI_DEVICE_GOODIXTLS55X4(dev)->config),
                                  NULL, check_config_upload, ssm);
    break;
  }
}

static void tls_activation_complete(FpDevice *dev, gpointer user_data,
                                    GError *error) {
  if (error) {
    fp_err("failed to complete tls activation: %s", error->message);
    fpi_image_device_activate_complete(FP_IMAGE_DEVICE(dev), error);
    return;
  }
  fpi_image_device_activate_complete(FP_IMAGE_DEVICE(dev), NULL);
}

static void activate_complete(FpiSsm *ssm, FpDevice *dev, GError *error) {
  G_DEBUG_HERE();
  if (!error)
    goodix_tls(dev, tls_activation_complete, NULL);
  else {
    fp_err("failed during activation: %s (code: %d)", error->message,
           error->code);
    fpi_image_device_activate_complete(FP_IMAGE_DEVICE(dev), error);
  }
}

// ---- ACTIVE SECTION END ----

// -----------------------------------------------------------------------------

// ---- SCAN SECTION START ----

enum SCAN_STAGES {
  SCAN_STAGE_FDT_MANUAL,
  SCAN_STAGE_BACKGROUND,
  SCAN_STAGE_LED_ON,
  SCAN_STAGE_FDT_DOWN,
  SCAN_STAGE_GET_IMG,
  SCAN_STAGE_FDT_UP,
  SCAN_STAGE_WAIT_LIFT,
  SCAN_STAGE_DONE,
  SCAN_STAGE_NUM,
};

enum SLEEP_STAGES {
  SLEEP_STAGE_LED_OFF,
  SLEEP_STAGE_SWITCH_TO_SLEEP_MODE,
  SLEEP_STAGE_SWITCH_TO_SLEEP_MODE_REALTEK,
  SLEEP_STAGE_DEACTIVATE,
  SLEEP_STAGE_NUM,
};

static gboolean scan_stopped(FpDevice *dev, FpiSsm *ssm);

static void goodix55x4_finish_led_cmd(FpDevice *dev, GError *error) {
  FpiDeviceGoodixTls55X4 *self = FPI_DEVICE_GOODIXTLS55X4(dev);

  if (error) {
    fp_warn("LED command failed, continuing without it: %s", error->message);
    g_error_free(error);
    self->led_state = GOODIX55X4_LED_UNKNOWN;
    return;
  }

  self->led_state =
      self->led_want_on ? GOODIX55X4_LED_ON : GOODIX55X4_LED_OFF;
  fp_dbg("LED now %s", self->led_want_on ? "on" : "off");
}

static void goodix55x4_led_done(FpDevice *dev, guint8 *data, guint16 len,
                                gpointer ssm, GError *error) {
  goodix55x4_finish_led_cmd(dev, error);
  if (ssm && !scan_stopped(dev, ssm))
    fpi_ssm_next_state(ssm);
}

static void on_sleep_led_done(FpDevice *dev, guint8 *data, guint16 len,
                              gpointer ssm, GError *error) {
  goodix55x4_finish_led_cmd(dev, error);
  fpi_ssm_next_state(ssm);
}

static void on_deinit_led_done(FpDevice *dev, guint8 *data, guint16 len,
                               gpointer user_data, GError *error) {
  FpImageDevice *img_dev = FP_IMAGE_DEVICE(user_data);
  GError *close_err = NULL;

  goodix55x4_finish_led_cmd(dev, error);
  goodix_dev_deinit(dev, &close_err);
  fpi_image_device_close_complete(img_dev, close_err);
}

static void goodix55x4_send_led_cmd(FpDevice *dev, gboolean on, guint timeout_ms,
                                    GoodixCmdCallback callback,
                                    gpointer user_data) {
  FpiDeviceGoodixTls55X4 *self = FPI_DEVICE_GOODIXTLS55X4(dev);
  guint8 payload[3] = {on ? 0x00 : 0x01, on ? 0x01 : 0x00, 0x32};

  self->led_active = on;
  self->led_state = GOODIX55X4_LED_UNKNOWN;
  self->led_want_on = on;
  // Goodix 0xae (GOODIX_CMD_QUERY_MCU_STATE) switches the sensor status LED.
  goodix_send_protocol(dev, GOODIX_CMD_QUERY_MCU_STATE, payload,
                       sizeof(payload), NULL, TRUE, timeout_ms, TRUE,
                       callback, user_data);
}

static void decode_frame(Goodix55X4Pix frame[GOODIX55X4_FRAME_SIZE],
                         const guint8 *raw_frame) {
  Goodix55X4Pix uncropped[GOODIX55X4_SCAN_WIDTH * GOODIX55X4_HEIGHT];
  Goodix55X4Pix *pix = uncropped;
  for (int i = 0; i < GOODIX55X4_RAW_FRAME_SIZE; i += 6) {
    const guint8 *chunk = raw_frame + i;
    *pix++ = ((chunk[0] & 0xf) << 8) + chunk[1];
    *pix++ = (chunk[3] << 4) + (chunk[0] >> 4);
    *pix++ = ((chunk[5] & 0xf) << 8) + chunk[2];
    *pix++ = (chunk[4] << 4) + (chunk[5] >> 4);
  }

  for (int y = 0; y != GOODIX55X4_HEIGHT; ++y) {
    for (int x = 0; x != GOODIX55X4_WIDTH; ++x) {
      const int idx = x + y * GOODIX55X4_SCAN_WIDTH;
      frame[x + y * GOODIX55X4_WIDTH] = uncropped[idx];
    }
  }
}

static int reflect101(int i, int n) {
  while (i < 0 || i >= n)
    i = i < 0 ? -i : 2 * n - 2 - i;
  return i;
}

// Separable Gaussian matching OpenCV's GaussianBlur for float images
// (kernel size round(8 * sigma + 1) | 1, BORDER_REFLECT_101).
static void gauss_blur(const float *in, float *out, int w, int h, double sigma) {
  int ksize = ((int)lround(sigma * 8 + 1)) | 1, r = ksize / 2;
  double *k = g_new(double, ksize), sum = 0;
  for (int i = 0; i < ksize; i++) {
    double x = i - r;
    k[i] = exp(-x * x / (2 * sigma * sigma));
    sum += k[i];
  }
  for (int i = 0; i < ksize; i++)
    k[i] /= sum;
  float *tmp = g_new(float, w * h);
  for (int y = 0; y < h; y++)
    for (int x = 0; x < w; x++) {
      double acc = 0;
      for (int i = 0; i < ksize; i++)
        acc += k[i] * in[y * w + reflect101(x + i - r, w)];
      tmp[y * w + x] = acc;
    }
  for (int y = 0; y < h; y++)
    for (int x = 0; x < w; x++) {
      double acc = 0;
      for (int i = 0; i < ksize; i++)
        acc += k[i] * tmp[reflect101(y + i - r, h) * w + x];
      out[y * w + x] = acc;
    }
  g_free(tmp);
  g_free(k);
}

static int cmp_float(const void *a, const void *b) {
  float fa = *(const float *)a, fb = *(const float *)b;
  return (fa > fb) - (fa < fb);
}

static float percentile(const float *v, int n, double pct) {
  float *c = g_memdup2(v, n * sizeof(float));
  qsort(c, n, sizeof(float), cmp_float);
  double pos = pct / 100.0 * (n - 1);
  int lo = (int)pos;
  float res = lo + 1 < n ? c[lo] + (c[lo + 1] - c[lo]) * (pos - lo) : c[lo];
  g_free(c);
  return res;
}

// Turn a raw 12-bit capture into the 8-bit image given to the matcher.
static void normalize_frame(Goodix55X4Pix *frame, Goodix55X4Pix *background,
                            guint8 *out) {
  const int w = GOODIX55X4_WIDTH, h = GOODIX55X4_HEIGHT, n = w * h;
  float *d = g_new(float, n), *f = g_new(float, n), *b = g_new(float, n);
  float *hp = g_new(float, n), *sd = g_new(float, n);

  for (int i = 0; i < n; i++)
    d[i] = f[i] = (float)background[i] - (float)frame[i];

  gauss_blur(f, b, w, h, 3);
  for (int y = 0; y < h; y++) {
    double row = 0;
    for (int x = 0; x < w; x++)
      row += f[y * w + x] - b[y * w + x];
    row /= w;
    for (int x = 0; x < w; x++)
      f[y * w + x] -= row;
  }

  gauss_blur(f, b, w, h, 4);
  for (int i = 0; i < n; i++) {
    hp[i] = f[i] - b[i];
    f[i] = hp[i] * hp[i];
  }
  gauss_blur(f, sd, w, h, 4);
  for (int i = 0; i < n; i++)
    sd[i] = sqrt(sd[i]);
  float eps = percentile(sd, n, 50) * 0.3f;

  gauss_blur(d, b, w, h, 6);
  float contact = percentile(b, n, 95) * 0.5f;

  for (int y = 0; y < h; y++)
    for (int x = 0; x < w; x++) {
      int i = y * w + x;
      gboolean touched = TRUE;
      for (int dy = -2; dy <= 2 && touched; dy++)
        for (int dx = -2; dx <= 2; dx++) {
          int yy = y + dy, xx = x + dx;
          if (yy >= 0 && yy < h && xx >= 0 && xx < w &&
              !(b[yy * w + xx] > contact)) {
            touched = FALSE;
            break;
          }
        }
      double v = touched ? hp[i] / (sd[i] + eps) * 50 + 128 : 128;
      out[i] = CLAMP(lround(v), 0, 255);
    }

  g_free(d);
  g_free(f);
  g_free(b);
  g_free(hp);
  g_free(sd);
}

static void box_blur(const double *in, double *out, int w, int h, int r) {
  double *integral = g_new0(double, (w + 1) * (h + 1));
  for (int y = 0; y < h; y++) {
    double row = 0;
    for (int x = 0; x < w; x++) {
      row += in[y * w + x];
      integral[(y + 1) * (w + 1) + x + 1] =
          integral[y * (w + 1) + x + 1] + row;
    }
  }
  for (int y = 0; y < h; y++) {
    int y0 = MAX(y - r, 0), y1 = MIN(y + r + 1, h);
    for (int x = 0; x < w; x++) {
      int x0 = MAX(x - r, 0), x1 = MIN(x + r + 1, w);
      double sum = integral[y1 * (w + 1) + x1] - integral[y0 * (w + 1) + x1] -
                   integral[y1 * (w + 1) + x0] + integral[y0 * (w + 1) + x0];
      out[y * w + x] = sum / ((y1 - y0) * (x1 - x0));
    }
  }
  g_free(integral);
}

#define GOODIX55X4_CONTACT_COUNTS 300
static double
frame_ridge_score_ex(Goodix55X4Pix frame[GOODIX55X4_FRAME_SIZE],
                     Goodix55X4Pix background[GOODIX55X4_FRAME_SIZE],
                     double *contact_share, double *contact_ridge) {
  const int w = GOODIX55X4_WIDTH, h = GOODIX55X4_HEIGHT, margin = 4;
  double *sub = g_new(double, GOODIX55X4_FRAME_SIZE);
  double *fine = g_new(double, GOODIX55X4_FRAME_SIZE);
  double *coarse = g_new(double, GOODIX55X4_FRAME_SIZE);
  double sum_sq = 0, touched_sq = 0;
  int count = 0, touched = 0;

  for (int i = 0; i < GOODIX55X4_FRAME_SIZE; i++)
    sub[i] = (double)background[i] - (double)frame[i];
  box_blur(sub, fine, w, h, 1);
  box_blur(sub, coarse, w, h, 3);
  for (int y = margin; y < h - margin; y++) {
    double mean = 0;
    for (int x = margin; x < w - margin; x++)
      mean += fine[y * w + x] - coarse[y * w + x];
    mean /= w - 2 * margin;
    for (int x = margin; x < w - margin; x++) {
      double v = fine[y * w + x] - coarse[y * w + x] - mean;
      sum_sq += v * v;
      count++;
      if (coarse[y * w + x] > GOODIX55X4_CONTACT_COUNTS) {
        touched_sq += v * v;
        touched++;
      }
    }
  }
  g_free(sub);
  g_free(fine);
  g_free(coarse);
  if (contact_share)
    *contact_share = (double)touched / count;
  if (contact_ridge)
    *contact_ridge = touched ? sqrt(touched_sq / touched) : 0;
  return sqrt(sum_sq / count);
}

static double frame_coherence(const guint8 *norm) {
  const int w = GOODIX55X4_WIDTH, h = GOODIX55X4_HEIGHT, n = w * h;
  float *f = g_new(float, n), *s = g_new(float, n);
  float *gxx = g_new(float, n), *gyy = g_new(float, n), *gxy = g_new(float, n);
  float *t = g_new(float, n);
  for (int i = 0; i < n; i++)
    f[i] = norm[i];
  gauss_blur(f, s, w, h, 2.0);
  for (int y = 0; y < h; y++)
    for (int x = 0; x < w; x++) {
#define P(yy, xx) s[reflect101(yy, h) * w + reflect101(xx, w)]
      float gx = (P(y - 1, x + 1) + 2 * P(y, x + 1) + P(y + 1, x + 1)) -
                 (P(y - 1, x - 1) + 2 * P(y, x - 1) + P(y + 1, x - 1));
      float gy = (P(y + 1, x - 1) + 2 * P(y + 1, x) + P(y + 1, x + 1)) -
                 (P(y - 1, x - 1) + 2 * P(y - 1, x) + P(y - 1, x + 1));
#undef P
      int i = y * w + x;
      gxx[i] = gx * gx;
      gyy[i] = gy * gy;
      gxy[i] = gx * gy;
    }
  gauss_blur(gxx, t, w, h, 6.0);
  memcpy(gxx, t, n * sizeof(float));
  gauss_blur(gyy, t, w, h, 6.0);
  memcpy(gyy, t, n * sizeof(float));
  gauss_blur(gxy, t, w, h, 6.0);
  memcpy(gxy, t, n * sizeof(float));

  int count = 0;
  for (int y = 0; y < h; y++)
    for (int x = 0; x < w; x++) {
      gboolean inside = TRUE;
      for (int dy = -4; dy <= 4 && inside; dy++)
        for (int dx = -4; dx <= 4; dx++) {
          int yy = y + dy, xx = x + dx;
          if (yy >= 0 && yy < h && xx >= 0 && xx < w &&
              norm[yy * w + xx] == 128) {
            inside = FALSE;
            break;
          }
        }
      if (!inside)
        continue;
      int i = y * w + x;
      double d = gxx[i] - gyy[i];
      t[count++] =
          sqrt(d * d + 4.0 * gxy[i] * gxy[i]) / (gxx[i] + gyy[i] + 1e-6);
    }
  double result = count > 200 ? percentile(t, count, 50) : 0;
  g_free(f);
  g_free(s);
  g_free(gxx);
  g_free(gyy);
  g_free(gxy);
  g_free(t);
  return result;
}

static double frame_valley_depth(Goodix55X4Pix *frame,
                                 Goodix55X4Pix *background) {
  const int w = GOODIX55X4_WIDTH, h = GOODIX55X4_HEIGHT, n = w * h;
  float *d = g_new(float, n), *b = g_new(float, n), *r = g_new(float, n);
  for (int i = 0; i < n; i++)
    d[i] = (float)background[i] - (float)frame[i];
  gauss_blur(d, b, w, h, 6);
  float contact = percentile(b, n, 95) * 0.5f;
  int count = 0;
  for (int y = 4; y < h - 4; y++)
    for (int x = 4; x < w - 4; x++) {
      gboolean inside = TRUE;
      for (int dy = -4; dy <= 4 && inside; dy++)
        for (int dx = -4; dx <= 4; dx++)
          if (!(b[(y + dy) * w + x + dx] > contact)) {
            inside = FALSE;
            break;
          }
      if (inside)
        r[count++] = d[y * w + x] / MAX(b[y * w + x], 1.0f);
    }
  double depth = count > 200 ? 1.0 - percentile(r, count, 10) : 0;
  g_free(d);
  g_free(b);
  g_free(r);
  return depth;
}

static void debug_dump(FpImage *img) {
  static guint counter = 0;
  if (!g_file_test(GOODIX55X4_DEBUG_DIR, G_FILE_TEST_IS_DIR))
    return;
  g_autofree gchar *path = g_strdup_printf(
      GOODIX55X4_DEBUG_DIR "/img-%" G_GINT64_FORMAT "-%03u.pgm",
      g_get_real_time() / G_USEC_PER_SEC, counter++);
  FILE *fd = fopen(path, "wb");
  if (!fd)
    return;
  fprintf(fd, "P5\n%u %u\n255\n", img->width, img->height);
  fwrite(img->data, 1, img->width * img->height, fd);
  fclose(fd);
  g_print("Debug: saved %s\n", path);
}

static void debug_dump_raw(Goodix55X4Pix *frame, Goodix55X4Pix *background,
                           double ridge, guint32 base, gboolean used,
                           const char *action) {
  static guint counter = 0;
  if (!g_file_test(GOODIX55X4_DEBUG_DIR, G_FILE_TEST_IS_DIR))
    return;
  g_autofree gchar *path = g_strdup_printf(
      GOODIX55X4_DEBUG_DIR "/raw-%" G_GINT64_FORMAT "-%03u-%s-r%02d-b%u-%s.bin",
      g_get_real_time() / G_USEC_PER_SEC, counter++, action, (int)ridge, base,
      used ? "used" : "retry");
  FILE *fd = fopen(path, "wb");
  if (!fd)
    return;
  fwrite(frame, sizeof(Goodix55X4Pix), GOODIX55X4_FRAME_SIZE, fd);
  fwrite(background, sizeof(Goodix55X4Pix), GOODIX55X4_FRAME_SIZE, fd);
  fclose(fd);
}

static guint8 *fdt_payload(guint8 mode, const guint16 *words) {
  guint8 *p = g_malloc(2 + GOODIX55X4_FDT_LEN);
  p[0] = mode;
  p[1] = 1;
  for (int i = 0; i < GOODIX55X4_FDT_AREAS; i++) {
    p[2 + 2 * i] = words[i] & 0xFF;
    p[3 + 2 * i] = words[i] >> 8;
  }
  return p;
}

static void parse_fdt_words(guint16 *out, const guint8 *data, guint16 len) {
  const guint8 *vals = data + len - GOODIX55X4_FDT_LEN;
  for (int i = 0; i < GOODIX55X4_FDT_AREAS; i++)
    out[i] = vals[2 * i] | (vals[2 * i + 1] << 8);
}

static void on_settled(FpDevice *dev, gpointer ssm) {
  FpiDeviceGoodixTls55X4 *self = FPI_DEVICE_GOODIXTLS55X4(dev);
  self->settle_source = NULL;
  fpi_ssm_jump_to_state(ssm, self->settle_state);
}

static void jump_after_settle(FpDevice *dev, FpiSsm *ssm, int state) {
  FpiDeviceGoodixTls55X4 *self = FPI_DEVICE_GOODIXTLS55X4(dev);
  if (self->deactivating) {
    fpi_ssm_mark_completed(ssm);
    return;
  }
  self->settle_state = state;
  self->settle_source =
      fpi_device_add_timeout(dev, GOODIX55X4_SETTLE_MS, on_settled, ssm, NULL);
}

// A reply that arrives after deactivation started must not drive the scan
// any further (the device may already be asleep or closed).
static gboolean scan_stopped(FpDevice *dev, FpiSsm *ssm) {
  if (!FPI_DEVICE_GOODIXTLS55X4(dev)->deactivating)
    return FALSE;
  fpi_ssm_mark_completed(ssm);
  return TRUE;
}

static void report_retry(FpDevice *dev, FpiSsm *ssm, FpDeviceRetry retry,
                         int enroll_state) {
  FpImageDevice *img_dev = FP_IMAGE_DEVICE(dev);
  fpi_image_device_report_finger_status(img_dev, TRUE);
  if (fpi_device_get_current_action(dev) == FPI_DEVICE_ACTION_ENROLL) {
    fpi_image_device_retry_scan(img_dev, retry);
    fpi_ssm_jump_to_state(ssm, enroll_state);
  } else {
    fpi_ssm_mark_completed(ssm);
    fpi_image_device_retry_scan(img_dev, retry);
  }
}

static guint32 fdt_sum(FpiDeviceGoodixTls55X4 *self) {
  guint32 sum = 0;
  for (int i = 0; i < GOODIX55X4_FDT_AREAS; i++)
    sum += self->fdt_vals[i];
  return sum;
}

static gboolean fdt_read_ok(FpDevice *dev, FpiSsm *ssm, guint8 *data,
                            guint16 len, GError *err) {
  FpiDeviceGoodixTls55X4 *self = FPI_DEVICE_GOODIXTLS55X4(dev);
  if (err) {
    fpi_ssm_mark_failed(ssm, err);
    return FALSE;
  }
  if (scan_stopped(dev, ssm))
    return FALSE;
  if (len < GOODIX55X4_FDT_LEN) {
    fpi_ssm_mark_failed(ssm, fpi_device_error_new_msg(FP_DEVICE_ERROR_PROTO,
                                                      "short FDT reply (%u)",
                                                      len));
    return FALSE;
  }
  parse_fdt_words(self->fdt_vals, data, len);
  return TRUE;
}

static gboolean base_is_finger(FpiDeviceGoodixTls55X4 *self, guint32 sum) {
  guint32 ref = self->base_max ? self->base_max : GOODIX55X4_BASE_TYPICAL;
  return sum * 100 < ref * GOODIX55X4_BASE_FINGER_PERCENT;
}

static gboolean base_is_drift(guint32 sum) {
  return sum * 100 >= GOODIX55X4_BASE_TYPICAL * GOODIX55X4_BASE_DRIFT_PERCENT;
}

static void on_fdt_manual(FpDevice *dev, guint8 *data, guint16 len,
                          gpointer ssm, GError *err) {
  FpiDeviceGoodixTls55X4 *self = FPI_DEVICE_GOODIXTLS55X4(dev);
  if (!fdt_read_ok(dev, ssm, data, len, err))
    return;

  guint32 sum = fdt_sum(self);
  guint32 ref = self->base_max ? self->base_max : GOODIX55X4_BASE_TYPICAL;
  gboolean finger = base_is_finger(self, sum);
  gboolean low = sum * 100 < ref * GOODIX55X4_BASE_MIN_PERCENT;
  gboolean rising = self->base_prev &&
                    sum * 100 > self->base_prev * GOODIX55X4_BASE_RISE_PERCENT;
  self->base_prev = sum;
  g_print("FDT base %u (reference %u)%s: %x %x %x %x %x %x %x %x %x %x %x %x\n",
          sum, self->base_max,
          finger ? " finger on sensor" : low ? " low" : rising ? " rising" : "",
          self->fdt_vals[0], self->fdt_vals[1], self->fdt_vals[2],
          self->fdt_vals[3], self->fdt_vals[4], self->fdt_vals[5],
          self->fdt_vals[6], self->fdt_vals[7], self->fdt_vals[8],
          self->fdt_vals[9], self->fdt_vals[10], self->fdt_vals[11]);

  FpiDeviceAction action = fpi_device_get_current_action(dev);
  if (finger) {
    self->finger_reads++;
    self->base_reads = 0;
    guint limit = action == FPI_DEVICE_ACTION_ENROLL
                      ? GOODIX55X4_ENROLL_LIFT_READS
                      : GOODIX55X4_VERIFY_LIFT_READS;
    if (self->finger_reads < limit || action == FPI_DEVICE_ACTION_IDENTIFY) {
      jump_after_settle(dev, ssm, SCAN_STAGE_FDT_MANUAL);
      return;
    }
    self->finger_reads = 0;
    g_print("Finger still on the sensor, asking to remove it\n");
    report_retry(dev, ssm, FP_DEVICE_RETRY_REMOVE_FINGER, SCAN_STAGE_WAIT_LIFT);
    return;
  }
  self->finger_reads = 0;

  if ((low || rising) && self->base_reads < GOODIX55X4_BASE_WAIT_READS) {
    self->base_reads++;
    jump_after_settle(dev, ssm, SCAN_STAGE_FDT_MANUAL);
    return;
  }
  self->base_reads = 0;
  if (low && base_is_drift(sum))
    self->base_max = sum;
  self->base_max = MAX(self->base_max, sum);
  self->base_sum = sum;
  fpi_ssm_next_state(ssm);
}

static void on_lift_check(FpDevice *dev, guint8 *data, guint16 len,
                          gpointer ssm, GError *err) {
  FpiDeviceGoodixTls55X4 *self = FPI_DEVICE_GOODIXTLS55X4(dev);
  if (!fdt_read_ok(dev, ssm, data, len, err))
    return;
  guint32 sum = fdt_sum(self);
  if (base_is_finger(self, sum) &&
      self->base_reads < GOODIX55X4_LIFT_WAIT_READS) {
    self->base_reads++;
    jump_after_settle(dev, ssm, SCAN_STAGE_WAIT_LIFT);
    return;
  }
  self->base_reads = 0;
  g_print("Finger lifted (FDT base %u)\n", sum);
  jump_after_settle(dev, ssm, SCAN_STAGE_DONE);
}

static void on_background_img(FpDevice *dev, guint8 *data, guint16 length,
                              gpointer ssm, GError *error) {
  if (error) {
    fpi_ssm_mark_failed(ssm, error);
    return;
  }
  if (scan_stopped(dev, ssm))
    return;
  if (length < GOODIX55X4_RAW_FRAME_SIZE) {
    fpi_ssm_mark_failed(ssm, fpi_device_error_new_msg(
        FP_DEVICE_ERROR_PROTO, "Truncated background frame: %u bytes", length));
    return;
  }
  decode_frame(FPI_DEVICE_GOODIXTLS55X4(dev)->empty_img, data);
  fpi_ssm_next_state(ssm);
}

// Finger-down event: [type LE16][touch flag LE16][12 x FDT value LE16].
static void on_fdt_down(FpDevice *dev, guint8 *data, guint16 len,
                        gpointer ssm, GError *err) {
  FpiDeviceGoodixTls55X4 *self = FPI_DEVICE_GOODIXTLS55X4(dev);
  if (err) {
    fpi_ssm_mark_failed(ssm, err);
    return;
  }
  if (scan_stopped(dev, ssm))
    return;
  if (len >= GOODIX55X4_FDT_LEN + 2) {
    parse_fdt_words(self->event_vals, data, len);
    self->event_touch_flag = data[len - GOODIX55X4_FDT_LEN - 2] |
                             (data[len - GOODIX55X4_FDT_LEN - 1] << 8);
  } else {
    memcpy(self->event_vals, self->fdt_vals, sizeof(self->event_vals));
    self->event_touch_flag = 0xFFF;
  }
  g_print("Finger down (touch flag 0x%x, %" G_GINT64_FORMAT " ms after arming)\n",
          self->event_touch_flag,
          (g_get_monotonic_time() - self->armed_at) / 1000);
  if ((self->event_touch_flag & 0xFFF) == 0) {
    g_print("Spurious finger-down event, re-reading FDT base\n");
    jump_after_settle(dev, ssm, SCAN_STAGE_FDT_MANUAL);
    return;
  }
  fpi_ssm_next_state(ssm);
}

static void on_touch_img(FpDevice *dev, guint8 *data, guint16 len,
                         gpointer ssm, GError *err) {
  FpiDeviceGoodixTls55X4 *self = FPI_DEVICE_GOODIXTLS55X4(dev);
  FpImageDevice *img_dev = FP_IMAGE_DEVICE(dev);
  if (err) {
    fpi_ssm_mark_failed(ssm, err);
    return;
  }
  if (scan_stopped(dev, ssm))
    return;
  if (len < GOODIX55X4_RAW_FRAME_SIZE) {
    fpi_ssm_mark_failed(ssm, fpi_device_error_new_msg(
        FP_DEVICE_ERROR_PROTO, "Truncated fingerprint frame: %u bytes", len));
    return;
  }

  Goodix55X4Pix raw[GOODIX55X4_FRAME_SIZE];
  decode_frame(raw, data);
  FpiDeviceAction action = fpi_device_get_current_action(dev);
  gboolean authenticate = action == FPI_DEVICE_ACTION_VERIFY ||
                          action == FPI_DEVICE_ACTION_IDENTIFY;
  double tcode_scale =
      self->image_tcode ? (double)self->image_tcode / GOODIX55X4_GATE_TCODE : 1.0;
  double gate =
      action == FPI_DEVICE_ACTION_ENROLL
          ? env_double("GOODIX55X4_ENROLL_GATE",
                       GOODIX55X4_MIN_RIDGE_ENROLL * tcode_scale)
      : authenticate
          ? env_double("GOODIX55X4_VERIFY_GATE",
                       GOODIX55X4_MIN_RIDGE_VERIFY * tcode_scale)
          : 0;
  double coh_gate =
      action == FPI_DEVICE_ACTION_ENROLL
          ? env_double("GOODIX55X4_ENROLL_COHERENCE",
                       GOODIX55X4_MIN_COHERENCE_ENROLL)
      : authenticate
          ? env_double("GOODIX55X4_VERIFY_COHERENCE",
                       GOODIX55X4_MIN_COHERENCE_VERIFY)
          : 0;
  double contact = 0, contact_ridge = 0;
  double ridge =
      frame_ridge_score_ex(raw, self->empty_img, &contact, &contact_ridge);
  FpImage *img = fp_image_new(GOODIX55X4_WIDTH, GOODIX55X4_HEIGHT);
  normalize_frame(raw, self->empty_img, img->data);
  double coherence = frame_coherence(img->data);
  double valley = frame_valley_depth(raw, self->empty_img);
  double valley_gate =
      action == FPI_DEVICE_ACTION_ENROLL
          ? env_double("GOODIX55X4_ENROLL_VALLEY", GOODIX55X4_MIN_VALLEY_ENROLL)
      : authenticate
          ? env_double("GOODIX55X4_VERIFY_VALLEY", GOODIX55X4_MIN_VALLEY_VERIFY)
          : 0;
  gboolean usable =
      ridge >= gate && coherence >= coh_gate && valley >= valley_gate;
  g_print("Touch image ridge score %.1f (gate %.0f), valley depth %.3f "
          "(gate %.2f), coherence %.2f, FDT base %u, contact %.0f%%, "
          "ridge in contact %.1f, touch flag 0x%x -> %s\n",
          ridge, gate, valley, valley_gate, coherence, self->base_sum,
          contact * 100, contact_ridge, self->event_touch_flag,
          usable ? "used" : "retry");
  debug_dump_raw(raw, self->empty_img, ridge, self->base_sum, usable,
                 action == FPI_DEVICE_ACTION_ENROLL     ? "enroll"
                 : action == FPI_DEVICE_ACTION_VERIFY   ? "verify"
                 : action == FPI_DEVICE_ACTION_IDENTIFY ? "identify"
                                                        : "capture");

  if (!usable) {
    g_object_unref(img);
    if (action == FPI_DEVICE_ACTION_IDENTIFY) {
      self->rearm_after_lift = TRUE;
      fpi_ssm_jump_to_state(ssm, SCAN_STAGE_FDT_UP);
      return;
    }
    report_retry(dev, ssm, FP_DEVICE_RETRY_GENERAL, SCAN_STAGE_FDT_UP);
    return;
  }

  debug_dump(img);
  fpi_image_device_image_captured(img_dev, img);
  fpi_ssm_next_state(ssm);
}

static void on_fdt_up(FpDevice *dev, guint8 *data, guint16 len,
                      gpointer ssm, GError *err) {
  if (err) {
    fpi_ssm_mark_failed(ssm, err);
    return;
  }
  if (scan_stopped(dev, ssm))
    return;
  g_print("Finger up\n");
  FpiDeviceGoodixTls55X4 *self = FPI_DEVICE_GOODIXTLS55X4(dev);
  if (self->rearm_after_lift) {
    self->rearm_after_lift = FALSE;
    self->base_reads = 0;
    self->finger_reads = 0;
    self->base_prev = 0;
    jump_after_settle(dev, ssm, SCAN_STAGE_FDT_MANUAL);
    return;
  }
  jump_after_settle(dev, ssm, SCAN_STAGE_DONE);
}

static void scan_run_state(FpiSsm *ssm, FpDevice *dev) {
  FpImageDevice *img_dev = FP_IMAGE_DEVICE(dev);
  FpiDeviceGoodixTls55X4 *self = FPI_DEVICE_GOODIXTLS55X4(dev);
  guint16 words[GOODIX55X4_FDT_AREAS];

  switch (fpi_ssm_get_cur_state(ssm)) {
  case SCAN_STAGE_FDT_MANUAL:
    for (int i = 0; i < GOODIX55X4_FDT_AREAS; i++)
      words[i] = (self->fdt_vals[i] & 0xFF00) | 0x80;
    goodix_send_mcu_switch_to_fdt_mode(dev, fdt_payload(0x0d, words),
                                       2 + GOODIX55X4_FDT_LEN, g_free,
                                       on_fdt_manual, ssm);
    break;

  case SCAN_STAGE_BACKGROUND:
    goodix_tls_read_image(dev, on_background_img, ssm);
    break;

  case SCAN_STAGE_LED_ON:
    if (self->led_state == GOODIX55X4_LED_ON) {
      fpi_ssm_next_state(ssm);
      break;
    }
    goodix55x4_send_led_cmd(dev, TRUE, GOODIX_TIMEOUT, goodix55x4_led_done,
                            ssm);
    break;

  case SCAN_STAGE_FDT_DOWN:
    for (int i = 0; i < GOODIX55X4_FDT_AREAS; i++)
      words[i] = ((self->fdt_vals[i] >> 1) << 8) | 0x80;
    g_print("Waiting for finger down\n");
    self->armed_at = g_get_monotonic_time();
    goodix_send_mcu_switch_to_fdt_down(dev, fdt_payload(0x0c, words),
                                       2 + GOODIX55X4_FDT_LEN, g_free,
                                       on_fdt_down, ssm);
    break;

  case SCAN_STAGE_GET_IMG:
    fpi_image_device_report_finger_status(img_dev, TRUE);
    goodix_tls_read_image(dev, on_touch_img, ssm);
    break;

  case SCAN_STAGE_FDT_UP:
    if (fpi_device_get_current_action(dev) != FPI_DEVICE_ACTION_ENROLL &&
        !self->rearm_after_lift) {
      fpi_ssm_jump_to_state(ssm, SCAN_STAGE_DONE);
      break;
    }
    for (int i = 0; i < GOODIX55X4_FDT_AREAS; i++) {
      if ((self->event_touch_flag >> i) & 1)
        words[i] =
            (((self->event_vals[i] >> 1) + self->fdt_delta) << 8) | 0x80;
      else
        words[i] = ((self->fdt_delta - 2) << 8) | 0x80;
    }
    g_print("Waiting for finger up\n");
    goodix_send_mcu_switch_to_fdt_up(dev, fdt_payload(0x0e, words),
                                     2 + GOODIX55X4_FDT_LEN, g_free, on_fdt_up,
                                     ssm);
    break;

  case SCAN_STAGE_WAIT_LIFT:
    for (int i = 0; i < GOODIX55X4_FDT_AREAS; i++)
      words[i] = (self->fdt_vals[i] & 0xFF00) | 0x80;
    goodix_send_mcu_switch_to_fdt_mode(dev, fdt_payload(0x0d, words),
                                       2 + GOODIX55X4_FDT_LEN, g_free,
                                       on_lift_check, ssm);
    break;

  case SCAN_STAGE_DONE:
    fpi_ssm_mark_completed(ssm);
    fpi_image_device_report_finger_status(img_dev, FALSE);
    break;
  }
}

static void sleep_run_state(FpiSsm *ssm, FpDevice *dev) {
  FpImageDevice *img_dev = FP_IMAGE_DEVICE(dev);
  FpiDeviceGoodixTls55X4 *self = FPI_DEVICE_GOODIXTLS55X4(dev);

  switch (fpi_ssm_get_cur_state(ssm)) {
  case SLEEP_STAGE_LED_OFF:
    goodix_reset_state(dev);
    if (self->scan_ssm)
      fpi_ssm_mark_completed(self->scan_ssm);
    if (self->led_active)
      goodix55x4_send_led_cmd(dev, FALSE, 500, on_sleep_led_done, ssm);
    else
      fpi_ssm_next_state(ssm);
    break;

  case SLEEP_STAGE_SWITCH_TO_SLEEP_MODE:
    goodix_reset_state(dev);
    g_print("SWITCH TO SLEEP MODE\n");
    goodix_send_mcu_switch_to_sleep_mode(dev, 20, check_idle, ssm);
    break;

  case SLEEP_STAGE_SWITCH_TO_SLEEP_MODE_REALTEK:
    g_print("SWITCH TO SLEEP MODE REALTEK\n");
    goodix_send_mcu_switch_to_sleep_mode_realtek(dev, 0x6c, check_sleep_realtek,
                                                 ssm);
    break;

  case SLEEP_STAGE_DEACTIVATE: {
    g_print("Deactivated\n");
    goodix_reset_state(dev);
    GError *error = NULL;
    goodix_shutdown_tls(dev, &error);
    goodix55X4_reset_state(self);
    self->deactivating = FALSE;
    fpi_image_device_deactivate_complete(img_dev, error);
    break;
  }
  }
}

static void scan_complete(FpiSsm *ssm, FpDevice *dev, GError *error) {
  FpiDeviceGoodixTls55X4 *self = FPI_DEVICE_GOODIXTLS55X4(dev);
  if (self->scan_ssm == ssm)
    self->scan_ssm = NULL;
  if (error) {
    fp_err("failed to scan: %s (code: %d)", error->message, error->code);
    if (self->deactivating)
      g_error_free(error);
    else
      fpi_image_device_session_error(FP_IMAGE_DEVICE(dev), error);
    return;
  }
  g_print("finished scan!");
  fp_dbg("finished scan");
}

static void sleep_complete(FpiSsm *ssm, FpDevice *dev, GError *error) {
  if (error) {
    fp_err("failed to sleep: %s (code: %d)", error->message, error->code);
    return;
  }
  g_print("finished sleep!");
  fp_dbg("finished sleep");
}

static void scan_start(FpiDeviceGoodixTls55X4 *dev) {
  dev->rearm_after_lift = FALSE;
  dev->base_reads = 0;
  dev->finger_reads = 0;
  dev->base_prev = 0;
  dev->scan_ssm = fpi_ssm_new(FP_DEVICE(dev), scan_run_state, SCAN_STAGE_NUM);
  fpi_ssm_start(dev->scan_ssm, scan_complete);
}

static void sleep_start(FpDevice *dev, gpointer user_data) {
  fpi_ssm_start(fpi_ssm_new(dev, sleep_run_state, SLEEP_STAGE_NUM),
                sleep_complete);
}

// ---- SCAN SECTION END ----

// ---- DEV SECTION START ----

static void dev_init(FpImageDevice *img_dev) {
  FpDevice *dev = FP_DEVICE(img_dev);
  FpiDeviceGoodixTls55X4 *self = FPI_DEVICE_GOODIXTLS55X4(dev);
  GError *error = NULL;

  self->led_state = GOODIX55X4_LED_UNKNOWN;
  self->led_active = FALSE;
  goodix_dev_init(dev, &error);
  fpi_image_device_open_complete(img_dev, error);
}

static void dev_deinit(FpImageDevice *img_dev) {
  FpDevice *dev = FP_DEVICE(img_dev);
  FpiDeviceGoodixTls55X4 *self = FPI_DEVICE_GOODIXTLS55X4(dev);
  GError *error = NULL;

  if (self->led_active) {
    goodix_reset_state(dev);
    goodix55x4_send_led_cmd(dev, FALSE, 500, on_deinit_led_done, img_dev);
    return;
  }

  goodix_dev_deinit(dev, &error);
  fpi_image_device_close_complete(img_dev, error);
}

static void dev_activate(FpImageDevice *img_dev) {
  FpDevice *dev = FP_DEVICE(img_dev);
  FPI_DEVICE_GOODIXTLS55X4(img_dev)->deactivating = FALSE;

  fpi_ssm_start(fpi_ssm_new(dev, activate_run_state, ACTIVATE_NUM_STATES),
                activate_complete);
}

static void dev_change_state(FpImageDevice *img_dev,
                             FpiImageDeviceState state) {
  FpiDeviceGoodixTls55X4 *self = FPI_DEVICE_GOODIXTLS55X4(img_dev);
  G_DEBUG_HERE();

  switch (state) {
  case FPI_IMAGE_DEVICE_STATE_AWAIT_FINGER_ON:
    scan_start(self);
    break;
  default:
    break;
  }
}

static void dev_deactivate(FpImageDevice *img_dev) {
  FpDevice *dev = FP_DEVICE(img_dev);
  FpiDeviceGoodixTls55X4 *self = FPI_DEVICE_GOODIXTLS55X4(img_dev);
  self->deactivating = TRUE;
  if (self->settle_source) {
    // The scan was only waiting on this timer: end it here.
    g_clear_pointer(&self->settle_source, g_source_destroy);
    if (self->scan_ssm)
      fpi_ssm_mark_completed(self->scan_ssm);
  }
  fpi_device_add_timeout(dev, 250, sleep_start, NULL, NULL);
}

// ---- DEV SECTION END ----

static void fpi_device_goodixtls55x4_init(FpiDeviceGoodixTls55X4 *self) {
  self->frames = g_slist_alloc();
  // Default FDT base before the first manual reading (upstream 55x4 values).
  const guint16 defaults[GOODIX55X4_FDT_AREAS] = {
      0x1280, 0xaf80, 0x9a80, 0x8780, 0x1280, 0xa880,
      0x9580, 0x8180, 0x1280, 0xa780, 0x9880, 0x8480};
  memcpy(self->fdt_vals, defaults, sizeof(defaults));
  self->fdt_delta = GOODIX55X4_DEFAULT_DELTA;
}

static void
fpi_device_goodixtls55x4_class_init(FpiDeviceGoodixTls55X4Class *class) {
  FpiDeviceGoodixTlsClass *gx_class = FPI_DEVICE_GOODIXTLS_CLASS(class);
  FpDeviceClass *dev_class = FP_DEVICE_CLASS(class);
  FpImageDeviceClass *img_dev_class = FP_IMAGE_DEVICE_CLASS(class);

  gx_class->interface = GOODIX_55X4_INTERFACE;
  gx_class->ep_in = GOODIX_55X4_EP_IN;
  gx_class->ep_out = GOODIX_55X4_EP_OUT;

  dev_class->id = "goodixtls55x4";
  dev_class->full_name = "Goodix TLS Fingerprint Sensor 55X4";
  dev_class->type = FP_DEVICE_TYPE_USB;
  dev_class->id_table = id_table;
  dev_class->nr_enroll_stages = 40;
  dev_class->scan_type = FP_SCAN_TYPE_PRESS;
  dev_class->temp_hot_seconds = -1;

  img_dev_class->bz3_threshold =
      (gint)env_double("GOODIX55X4_MATCH_THRESHOLD", 200);
  img_dev_class->algorithm = FPI_DEVICE_ALGO_SIGFM;
  img_dev_class->img_width = GOODIX55X4_WIDTH;
  img_dev_class->img_height = GOODIX55X4_HEIGHT;

  img_dev_class->img_open = dev_init;
  img_dev_class->img_close = dev_deinit;
  img_dev_class->activate = dev_activate;
  img_dev_class->change_state = dev_change_state;
  img_dev_class->deactivate = dev_deactivate;

  fpi_device_class_auto_initialize_features(dev_class);
}
