// Exercise the Goodix 55x4 driver callbacks without USB; only completion and I/O are mocked.
#define fpi_image_device_deactivate_complete test_deactivate_complete
#define goodix_send_mcu_switch_to_sleep_mode test_send_sleep_mode
#define goodix_send_mcu_switch_to_sleep_mode_realtek test_send_sleep_realtek
#define goodix_shutdown_tls test_shutdown_tls
#define goodix_send_protocol test_send_protocol
#define goodix_set_skip_tls_established test_set_skip_tls_established
#include "../libfprint/drivers/goodixtls/goodix55x4.c"

static unsigned int completed, sleep_mode_cmds, sleep_realtek_cmds,
    tls_shutdowns, led_cmds;
static gboolean fail_led_cmd;
static gboolean last_skip_tls;
static guint8 last_led_cmd;
static guint8 last_led_payload[3];
static guint16 last_led_len;

void test_deactivate_complete(FpImageDevice *dev, GError *error)
{
  g_assert_no_error(error);
  completed++;
}

void test_send_sleep_mode(FpDevice *dev, guint8 sleep_time,
                          GoodixNoneCallback callback, gpointer user_data)
{
  sleep_mode_cmds++;
  callback(dev, user_data, NULL);
}

void test_send_sleep_realtek(FpDevice *dev, guint8 value,
                             GoodixSuccessCallback callback, gpointer user_data)
{
  sleep_realtek_cmds++;
  callback(dev, TRUE, user_data, NULL);
}

gboolean test_shutdown_tls(FpDevice *dev, GError **error)
{
  tls_shutdowns++;
  return TRUE;
}

void test_send_protocol(FpDevice *dev, guint8 cmd, guint8 *payload,
                        guint16 length, GDestroyNotify free_func,
                        gboolean calc_checksum, guint timeout_ms,
                        gboolean reply, GoodixCmdCallback callback,
                        gpointer user_data)
{
  led_cmds++;
  last_led_cmd = cmd;
  last_led_len = length;
  if (payload && length <= sizeof(last_led_payload))
    memcpy(last_led_payload, payload, length);
  if (free_func)
    free_func(payload);

  GError *err = NULL;
  if (fail_led_cmd)
    err = g_error_new_literal(G_IO_ERROR, G_IO_ERROR_TIMED_OUT,
                              "Mock LED command timeout");
  callback(dev, NULL, 0, user_data, err);
}

void test_set_skip_tls_established(FpDevice *dev, gboolean skip)
{
  last_skip_tls = skip;
}

static void noop_run(FpiSsm *ssm, FpDevice *dev) {}

static void reset_counters(void)
{
  completed = sleep_mode_cmds = sleep_realtek_cmds = tls_shutdowns =
      led_cmds = 0;
  fail_led_cmd = FALSE;
  last_skip_tls = FALSE;
  last_led_cmd = 0;
  memset(last_led_payload, 0, sizeof(last_led_payload));
  last_led_len = 0;
}

static void deactivate_cancels_settle_timer(void)
{
  reset_counters();
  FpiDeviceGoodixTls55X4 *self =
      g_object_new(fpi_device_goodixtls55x4_get_type(), NULL);
  self->led_active = TRUE;
  self->led_state = GOODIX55X4_LED_ON;
  self->scan_ssm = fpi_ssm_new(FP_DEVICE(self), noop_run, 1);
  fpi_ssm_start(self->scan_ssm, scan_complete);

  jump_after_settle(FP_DEVICE(self), self->scan_ssm, SCAN_STAGE_FDT_MANUAL);
  g_assert_nonnull(self->settle_source);

  dev_deactivate(FP_IMAGE_DEVICE(self));
  g_assert_true(self->deactivating);
  g_assert_null(self->settle_source);
  g_assert_null(self->scan_ssm);

  while (!completed)
    g_main_context_iteration(NULL, TRUE);

  g_assert_cmpuint(led_cmds, ==, 1);
  g_assert_cmpuint(sleep_mode_cmds, ==, 1);
  g_assert_cmpuint(sleep_realtek_cmds, ==, 1);
  g_assert_cmpuint(completed, ==, 1);
  g_assert_false(self->led_active);
  g_assert_cmpint(self->led_state, ==, GOODIX55X4_LED_OFF);
  g_assert_false(self->deactivating);

  g_slist_free_full(self->frames, g_free);
  self->frames = NULL;
  g_object_unref(self);
}

static void sleep_turns_off_led_and_sleeps(void)
{
  reset_counters();
  FpiDeviceGoodixTls55X4 *self =
      g_object_new(fpi_device_goodixtls55x4_get_type(), NULL);
  self->deactivating = TRUE;
  self->led_active = TRUE;
  self->led_state = GOODIX55X4_LED_ON;

  sleep_start(FP_DEVICE(self), NULL);

  g_assert_cmpuint(led_cmds, ==, 1);
  g_assert_cmpuint(last_led_cmd, ==, GOODIX_CMD_QUERY_MCU_STATE);
  g_assert_cmpuint(last_led_len, ==, 3);
  g_assert_cmpuint(last_led_payload[0], ==, 0x01);
  g_assert_cmpuint(last_led_payload[1], ==, 0x00);
  g_assert_cmpuint(last_led_payload[2], ==, 0x32);
  g_assert_cmpuint(sleep_mode_cmds, ==, 1);
  g_assert_cmpuint(sleep_realtek_cmds, ==, 1);
  g_assert_cmpuint(tls_shutdowns, ==, 1);
  g_assert_cmpuint(completed, ==, 1);
  g_assert_false(self->led_active);
  g_assert_cmpint(self->led_state, ==, GOODIX55X4_LED_OFF);
  g_assert_false(self->deactivating);

  g_slist_free_full(self->frames, g_free);
  self->frames = NULL;
  g_object_unref(self);
}

static void sleep_led_failure_nonfatal(void)
{
  reset_counters();
  fail_led_cmd = TRUE;
  FpiDeviceGoodixTls55X4 *self =
      g_object_new(fpi_device_goodixtls55x4_get_type(), NULL);
  self->deactivating = TRUE;
  self->led_active = TRUE;
  self->led_state = GOODIX55X4_LED_ON;

  g_test_expect_message(G_LOG_DOMAIN, G_LOG_LEVEL_WARNING,
                        "*LED command failed*");
  sleep_start(FP_DEVICE(self), NULL);
  g_test_assert_expected_messages();

  g_assert_cmpuint(led_cmds, ==, 1);
  g_assert_cmpuint(sleep_mode_cmds, ==, 1);
  g_assert_cmpuint(sleep_realtek_cmds, ==, 1);
  g_assert_cmpuint(completed, ==, 1);
  g_assert_false(self->led_active);
  g_assert_cmpint(self->led_state, ==, GOODIX55X4_LED_UNKNOWN);
  g_assert_false(self->deactivating);

  g_slist_free_full(self->frames, g_free);
  self->frames = NULL;
  g_object_unref(self);
}

static gboolean ssm_ok;
static unsigned int ssm_done;

static void on_ssm_done(FpiSsm *ssm, FpDevice *dev, GError *error)
{
  ssm_ok = (error == NULL);
  g_clear_error(&error);
  ssm_done++;
}

static void firmware_variants_and_0xd4_flag(void)
{
  const struct {
    const char *fw;
    gboolean valid;
    gboolean skip_0xd4;
  } cases[] = {
      {"GF3268_RTSEC_APP_10041", TRUE, FALSE},
      {"GF3268_RTSEC_APP_10056", TRUE, FALSE},
      {"GF3268_RTSEC_APP_10062", TRUE, TRUE},
      {"GF3208_RTSEC_APP_10063", TRUE, TRUE},
      {"UNKNOWN_FW_10041", FALSE, FALSE},
  };
  FpiDeviceGoodixTls55X4 *self =
      g_object_new(fpi_device_goodixtls55x4_get_type(), NULL);

  for (gsize i = 0; i < G_N_ELEMENTS(cases); i++) {
    ssm_ok = FALSE;
    ssm_done = 0;
    last_skip_tls = !cases[i].skip_0xd4;
    FpiSsm *ssm = fpi_ssm_new(FP_DEVICE(self), noop_run, 1);
    fpi_ssm_start(ssm, on_ssm_done);
    check_firmware_version(FP_DEVICE(self), (gchar *)cases[i].fw, ssm, NULL);
    g_assert_cmpuint(ssm_done, ==, 1);
    g_assert_cmpint(ssm_ok, ==, cases[i].valid);
    if (cases[i].valid)
      g_assert_cmpint(last_skip_tls, ==, cases[i].skip_0xd4);
  }

  g_slist_free_full(self->frames, g_free);
  self->frames = NULL;
  g_object_unref(self);
}

static void otp_calibration_and_fallback(void)
{
  const guint8 otp[32] = {
      0x48, 0xc6, 0xc6, 0x2a, 0xcc, 0x4c, 0xdc, 0x13,
      0x2a, 0x93, 0x34, 0x0e, 0x02, 0x04, 0x54, 0x92,
      0xc2, 0x0c, 0x95, 0x5d, 0x01, 0xce, 0xc7, 0x38,
      0x06, 0x00, 0x00, 0x00, 0xc0, 0x09, 0xbf, 0x28,
  };
  FpiDeviceGoodixTls55X4 *self =
      g_object_new(fpi_device_goodixtls55x4_get_type(), NULL);

  ssm_ok = FALSE;
  ssm_done = 0;
  FpiSsm *ssm = fpi_ssm_new(FP_DEVICE(self), noop_run, 1);
  fpi_ssm_start(ssm, on_ssm_done);
  on_read_otp(FP_DEVICE(self), (guint8 *)otp, sizeof(otp), ssm, NULL);
  g_assert_cmpuint(ssm_done, ==, 1);
  g_assert_true(ssm_ok);
  g_assert_cmpuint(self->image_tcode, ==, 0x70);
  g_assert_cmpuint(self->fdt_delta, ==, 0x17);

  guint16 csum = 0xA5A5;
  for (int i = 0; i < 256; i += 2)
    csum += self->config[i] | (self->config[i + 1] << 8);
  g_assert_cmpuint(csum & 0xFFFF, ==, 0);

  ssm_ok = FALSE;
  ssm_done = 0;
  ssm = fpi_ssm_new(FP_DEVICE(self), noop_run, 1);
  fpi_ssm_start(ssm, on_ssm_done);
  g_test_expect_message(G_LOG_DOMAIN, G_LOG_LEVEL_WARNING,
                        "*OTP calibration missing*");
  on_read_otp(FP_DEVICE(self), NULL, 0, ssm, NULL);
  g_test_assert_expected_messages();
  g_assert_cmpuint(ssm_done, ==, 1);
  g_assert_true(ssm_ok);
  g_assert_cmpuint(self->fdt_delta, ==, GOODIX55X4_DEFAULT_DELTA);

  g_slist_free_full(self->frames, g_free);
  self->frames = NULL;
  g_object_unref(self);
}

int main(int argc, char **argv)
{
  g_test_init(&argc, &argv, NULL);
  g_test_add_func("/goodix-deactivate/settle-timer",
                  deactivate_cancels_settle_timer);
  g_test_add_func("/goodix-deactivate/sleep-led-off",
                  sleep_turns_off_led_and_sleeps);
  g_test_add_func("/goodix-deactivate/led-failure-nonfatal",
                  sleep_led_failure_nonfatal);
  g_test_add_func("/goodix-deactivate/firmware-variants",
                  firmware_variants_and_0xd4_flag);
  g_test_add_func("/goodix-deactivate/otp-calibration",
                  otp_calibration_and_fallback);
  return g_test_run();
}
