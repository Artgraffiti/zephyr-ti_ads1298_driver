#include "ads1298_port.h"

#include <errno.h>
#include <string.h>
#include <zephyr/drivers/adc.h>
#include <zephyr/drivers/gpio/gpio_emul.h>
#include <zephyr/drivers/spi_emul.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/ztest.h>

static const struct adc_dt_spec first = ADC_DT_SPEC_GET(DT_PATH(zephyr_user));
static const struct device *const gpio = DEVICE_DT_GET(DT_NODELABEL(gpio0));
static uint8_t regs[32];
static unsigned int scans;
static bool continuous;
static bool bad_status;
static bool fail_gain;

static void edge(struct k_timer *timer)
{
	if (gpio_emul_output_get(gpio, 7) == 1) {
		gpio_emul_input_set(gpio, 4, 1);
		gpio_emul_input_set(gpio, 4, 0);
	}
}

K_TIMER_DEFINE(drdy, edge, NULL);

static int emulate_spi(const struct emul *em, const struct spi_config *cfg,
		       const struct spi_buf_set *tx, const struct spi_buf_set *rx)
{
	const uint8_t *cmd = tx->buffers[0].buf;
	size_t n = tx->buffers[0].len;
	uint8_t *reply = rx ? rx->buffers[0].buf : NULL;

	if (n == ADS1298_FRAME_BYTES && continuous && reply) {
		memset(reply, 0, n);
		reply[0] = bad_status ? 0x00 : 0xc3;
		sys_put_be24(0x800000, &reply[3]);       /* CH1 = -8388608 */
		sys_put_be24(0x7fffff, &reply[6]);       /* CH2 = +8388607 */
		sys_put_be24(++scans, &reply[9]);        /* CH3 = frame number */
		sys_put_be24(0xffffff, &reply[24]);      /* CH8 = -1 */
		return 0;
	}
	if (cfg->frequency > 1000000) {
		return -EIO;
	}
	if (n == 1 && (cmd[0] == 0x10 || cmd[0] == 0x11)) {
		continuous = (cmd[0] == 0x10);
		return 0;
	}
	if (n != 3 || continuous || cmd[1] != 0) {
		return -EINVAL;
	}
	uint8_t addr = cmd[0] & 0x1f;

	if ((cmd[0] & 0xe0) == 0x40) {
		regs[addr] = cmd[2];
		return 0;
	}
	if ((cmd[0] & 0xe0) == 0x20 && reply) {
		reply[2] = addr ? regs[addr] : 0x92;
		if (addr == 5 && fail_gain) {
			reply[2] ^= 0x10;
		}
		return 0;
	}
	return -EINVAL;
}

static int em_init(const struct emul *em, const struct device *bus)
{
	return 0;
}

static const struct spi_emul_api em_api = {.io = emulate_spi};
EMUL_DT_DEFINE(DT_NODELABEL(ads), em_init, NULL, NULL, &em_api, NULL);

static enum adc_action repeat_first(const struct device *dev, const struct adc_sequence *seq,
				    uint16_t index)
{
	unsigned int *calls = seq->options->user_data;

	if (++*calls == 1) {
		return ADC_ACTION_REPEAT;
	}
	return index == 1 ? ADC_ACTION_FINISH : ADC_ACTION_CONTINUE;
}

ZTEST(ads1298_port, test_standard_and_raw_reads)
{
	const struct device *dev = first.dev;
	struct adc_channel_cfg ch = first.channel_cfg;
	int32_t samples[12] = {0};
	struct adc_sequence seq = {.buffer = samples, .buffer_size = sizeof(samples)};
	struct ads1298_frame frame;

	zassert_true(adc_is_ready_dt(&first));
	zassert_equal(adc_ref_internal(dev), 2400);
	zassert_ok(adc_sequence_init_dt(&first, &seq));
	seq.calibrate = true;
	zassert_equal(adc_read(dev, &seq), -EINVAL);
	zassert_ok(adc_channel_setup_dt(&first));
	ch.channel_id = 8;
	zassert_equal(adc_channel_setup(dev, &ch), -EINVAL);
	ch.channel_id = 1;
	ch.gain = ADC_GAIN_2;
	zassert_ok(adc_channel_setup(dev, &ch));
	ch.channel_id = 2;
	ch.gain = ADC_GAIN_6;
	zassert_ok(adc_channel_setup(dev, &ch));
	ch.channel_id = 7;
	ch.gain = ADC_GAIN_12;
	zassert_ok(adc_channel_setup(dev, &ch));

	seq.channels = BIT(0) | BIT(1) | BIT(2) | BIT(7);
	unsigned int calls = 0;
	struct adc_sequence_options opt = {
		.extra_samplings = 2, .callback = repeat_first, .user_data = &calls,
	};
	seq.options = &opt;
	seq.buffer_size--;
	zassert_equal(adc_read(dev, &seq), -ENOMEM);
	seq.buffer_size++;
	k_timer_start(&drdy, K_MSEC(2), K_MSEC(2));
	zassert_ok(adc_read(dev, &seq));
	zassert_equal(calls, 3);
	zassert_equal(samples[0], -8388608);
	zassert_equal(samples[1], 8388607);
	zassert_equal(samples[2], 2);
	zassert_equal(samples[3], -1);
	zassert_equal(samples[6], 3);
	zassert_equal(samples[10], 0);
	zassert_equal(regs[5], 0x10);
	zassert_equal(regs[6], 0x20);
	zassert_equal(regs[7], 0x00);
	zassert_equal(regs[12], 0x60);

	k_timer_stop(&drdy);
	struct k_poll_signal done;
	struct k_poll_event event = K_POLL_EVENT_INITIALIZER(K_POLL_TYPE_SIGNAL,
							     K_POLL_MODE_NOTIFY_ONLY, &done);
	k_poll_signal_init(&done);
	opt = (struct adc_sequence_options){.extra_samplings = 2, .interval_us = 10000};
	seq.channels = BIT(2);
	zassert_ok(adc_read_async(dev, &seq, &done));
	opt.extra_samplings = 0; /* The queued request owns its own copy. */
	zassert_equal(ads1298_start(dev), -EBUSY);
	zassert_equal(ads1298_stop(dev), -EBUSY);
	zassert_equal(adc_channel_setup(dev, &ch), -EBUSY);
	k_timer_start(&drdy, K_MSEC(2), K_MSEC(2));
	zassert_ok(k_poll(&event, 1, K_SECONDS(1)));
	zassert_ok(done.result);
	zassert_equal(samples[2], 6);

	zassert_ok(ads1298_start(dev));
	zassert_equal(adc_read(dev, &seq), -EBUSY);
	zassert_ok(ads1298_read_frame(dev, &frame, K_MSEC(10)));
	zassert_equal(frame.raw[0], 0xc3);
	zassert_ok(ads1298_stop(dev));

	seq.options = NULL;
	ch.channel_id = 0;
	zassert_ok(adc_channel_setup(dev, &ch));
	fail_gain = true;
	zassert_equal(adc_read(dev, &seq), -EBADMSG);
	fail_gain = false;
	bad_status = true;
	zassert_equal(adc_read(dev, &seq), -ETIMEDOUT);
	bad_status = false;
	zassert_ok(adc_read(dev, &seq));
	zassert_equal(gpio_emul_output_get(gpio, 7), 0);
	k_timer_stop(&drdy);
}

ZTEST_SUITE(ads1298_port, NULL, NULL, NULL, NULL, NULL);
