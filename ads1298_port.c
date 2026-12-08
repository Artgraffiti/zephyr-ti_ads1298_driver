#define DT_DRV_COMPAT ti_ads1298

#include "ads1298_port.h"

#include <errno.h>
#include <string.h>
#include <zephyr/drivers/adc.h>
#include <zephyr/drivers/counter.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/sys/byteorder.h>

#define CMD_RDATAC 0x10
#define CMD_SDATAC 0x11
#define CMD_RREG   0x20
#define CMD_WREG   0x40
#define CH1SET     0x05
#define CHANNELS   8U
#define FRAME_TIMEOUT K_MSEC(1500)

#if CONFIG_ADS1298_SAMPLE_RATE == 500
#define CONFIG1_VALUE 0xc6
#elif CONFIG_ADS1298_SAMPLE_RATE == 1000
#define CONFIG1_VALUE 0xc5
#elif CONFIG_ADS1298_SAMPLE_RATE == 2000
#define CONFIG1_VALUE 0xc4
#else
#error "ADS1298 sample rate must be 500, 1000 or 2000 SPS"
#endif

#if CONFIG_ADS1298_ACQ_MODE == 0
#define CONFIG2_VALUE 0x00
#define CHANNEL_MUX   0x01 /* Internally shorted */
#elif CONFIG_ADS1298_ACQ_MODE == 1
#define CONFIG2_VALUE 0x14
#define CHANNEL_MUX   0x05 /* Internal test signal */
#else
#define CONFIG2_VALUE 0x00
#define CHANNEL_MUX   0x00 /* External differential input */
#endif

/* CHnSET[6:4] codes 0..6 select gains 6, 1, 2, 3, 4, 8, 12. */
#if CONFIG_ADS1298_GAIN >= 1 && CONFIG_ADS1298_GAIN <= 4
#define CHANNEL_GAIN (CONFIG_ADS1298_GAIN << 4)
#elif CONFIG_ADS1298_GAIN == 6
#define CHANNEL_GAIN 0x00
#elif CONFIG_ADS1298_GAIN == 8
#define CHANNEL_GAIN 0x50
#elif CONFIG_ADS1298_GAIN == 12
#define CHANNEL_GAIN 0x60
#else
#error "ADS1298 PGA gain must be 1, 2, 3, 4, 6, 8 or 12"
#endif

struct ads1298_config {
	struct spi_dt_spec spi;
	struct gpio_dt_spec drdy;
	struct gpio_dt_spec pwdn;
	struct gpio_dt_spec reset;
	struct gpio_dt_spec start;
	const struct device *clock;
};

struct ads1298_data {
	const struct device *dev;
	struct spi_dt_spec control_spi;
	struct gpio_callback drdy_cb;
	struct k_spinlock drdy_lock;
	struct k_sem frame_ready;
	uint32_t drdy_count;
	uint32_t timestamp_us;
	struct k_mutex io_lock;
	enum { IDLE, RAW_STREAM, ADC_SEQUENCE } owner;
	bool needs_restore;
	uint8_t gain[CHANNELS];
	uint8_t configured_channels;
	uint8_t dirty_channels;
	struct k_sem sequence_lock;
	struct k_timer interval_timer;
	struct adc_sequence sequence;
	struct adc_sequence_options options;
#ifdef CONFIG_ADC_ASYNC
	struct k_sem request;
	struct k_poll_signal *signal;
	struct k_thread thread;
	K_KERNEL_STACK_MEMBER(stack, CONFIG_ADS1298_ASYNC_STACK_SIZE);
#endif
	uint32_t consumed;
	/* Per-device debugger counters for the current acquisition. */
	uint32_t missed_samples;
	uint32_t invalid_frames;
	uint32_t overlapped_frames;
};

static const struct register_setting {
	uint8_t first;
	uint8_t last;
	uint8_t value;
	uint8_t mask; /* Bits required to match on readback. */
} settings[] = {
	{0x01, 0x01, CONFIG1_VALUE,              0xe7}, /* CONFIG1, high resolution */
	{0x02, 0x02, CONFIG2_VALUE,              0x37}, /* CONFIG2, test source */
	{0x03, 0x03, 0xc0,                       0xbe}, /* CONFIG3, 2.4 V reference, RLD off */
	{0x04, 0x04, 0x00,                       0xff}, /* LOFF */
	{0x05, 0x0c, CHANNEL_MUX,                0xf7}, /* CH1SET through CH8SET */
	{0x0d, 0x11, 0x00,                       0xff}, /* RLD and lead-off selection */
	{0x14, 0x14, 0x0f,                       0x0f}, /* GPIO, upper bits report pin levels */
	{0x15, 0x15, 0x00,                       0x1f}, /* PACE */
	{0x16, 0x16, 0x20,                       0xdf}, /* RESP */
	{0x17, 0x17, 0x00,                       0xee}, /* CONFIG4, continuous conversion */
	{0x18, 0x19, 0x00,                       0xff}, /* WCT1 and WCT2 */
};

static int transfer(const struct spi_dt_spec *spi, const uint8_t *tx, uint8_t *rx, size_t len)
{
	const struct spi_buf out = {.buf = (void *)tx, .len = len};
	const struct spi_buf in = {.buf = rx, .len = len};
	const struct spi_buf_set tx_bufs = {.buffers = &out, .count = 1};
	const struct spi_buf_set rx_bufs = {.buffers = &in, .count = 1};

	return spi_transceive_dt(spi, &tx_bufs, rx ? &rx_bufs : NULL);
}

static int command(const struct spi_dt_spec *spi, uint8_t opcode)
{
	int ret = transfer(spi, &opcode, NULL, 1);

	k_busy_wait(20);
	return ret;
}

static int read_register(const struct spi_dt_spec *spi, uint8_t addr, uint8_t *value)
{
	const uint8_t tx[] = {CMD_RREG | addr, 0, 0};
	uint8_t rx[sizeof(tx)];
	int ret = transfer(spi, tx, rx, sizeof(tx));

	if (ret == 0) {
		*value = rx[2];
	}
	return ret;
}

static int probe(const struct spi_dt_spec *spi)
{
	uint8_t first_id = 0;

	if (command(spi, CMD_SDATAC)) {
		return -ENXIO;
	}
	k_msleep(5);
	for (int i = 0; i < 8; i++) {
		uint8_t id;

		if (read_register(spi, 0, &id) || (id != 0x92 && id != 0xd2) ||
		    (i != 0 && id != first_id)) {
			return -ENXIO;
		}
		first_id = id;
		k_msleep(2);
	}
	return 0;
}

static int write_checked(const struct spi_dt_spec *spi, uint8_t addr, uint8_t value, uint8_t mask)
{
	const uint8_t tx[] = {CMD_WREG | addr, 0, value};
	uint8_t readback;

	if (transfer(spi, tx, NULL, sizeof(tx))) {
		return -EBADMSG;
	}
	k_busy_wait(20);
	if (read_register(spi, addr, &readback) || ((readback ^ value) & mask)) {
		return -EBADMSG;
	}
	return 0;
}

static int configure_registers(struct ads1298_data *data)
{
	for (size_t i = 0; i < ARRAY_SIZE(settings); i++) {
		const struct register_setting *s = &settings[i];

		for (uint8_t addr = s->first; addr <= s->last; addr++) {
			uint8_t value = s->value;

			if (s->first == CH1SET) {
				value |= data->gain[addr - CH1SET];
			}
			int ret = write_checked(&data->control_spi, addr, value, s->mask);

			if (ret) {
				return ret;
			}
		}
	}
	k_msleep(200);
	return 0;
}

static void on_drdy(const struct device *port, struct gpio_callback *cb, gpio_port_pins_t pins)
{
	struct ads1298_data *data = CONTAINER_OF(cb, struct ads1298_data, drdy_cb);
	const struct ads1298_config *cfg = data->dev->config;
	uint32_t timestamp;

	ARG_UNUSED(port);
	ARG_UNUSED(pins);
	if (!IS_ENABLED(CONFIG_COUNTER) || !cfg->clock) {
		timestamp = (uint32_t)k_ticks_to_us_floor64(k_uptime_ticks());
	} else if (counter_get_value(cfg->clock, &timestamp)) {
		return;
	}
	k_spinlock_key_t key = k_spin_lock(&data->drdy_lock);

	data->timestamp_us = timestamp;
	data->drdy_count++;
	k_spin_unlock(&data->drdy_lock, key);
	k_sem_give(&data->frame_ready);
}

static int halt_conversions(const struct ads1298_config *cfg)
{
	int ret = gpio_pin_set_dt(&cfg->start, 0);
	int irq_ret = gpio_pin_interrupt_configure_dt(&cfg->drdy, GPIO_INT_DISABLE);

	return ret ? ret : irq_ret;
}

static int reset_chip(const struct ads1298_config *cfg)
{
	if (gpio_pin_set_dt(&cfg->pwdn, 1)) {
		return -ENODEV;
	}
	k_msleep(20);
	if (gpio_pin_set_dt(&cfg->pwdn, 0)) {
		return -ENODEV;
	}
	k_msleep(500);
	if (gpio_pin_set_dt(&cfg->reset, 1)) {
		return -ENODEV;
	}
	k_msleep(2);
	if (gpio_pin_set_dt(&cfg->reset, 0)) {
		return -ENODEV;
	}
	k_msleep(50);
	return 0;
}

static int prepare_chip(const struct device *dev)
{
	const struct ads1298_config *cfg = dev->config;
	struct ads1298_data *data = dev->data;

	if (halt_conversions(cfg)) {
		return -EIO;
	}
	int ret = reset_chip(cfg);

	if (ret) {
		return ret;
	}
	ret = probe(&data->control_spi);
	if (ret) {
		return ret;
	}
	return configure_registers(data);
}

static int end_conversions(const struct device *dev)
{
	struct ads1298_data *data = dev->data;
	int ret = halt_conversions(dev->config);

	if (!ret) {
		ret = command(&data->control_spi, CMD_SDATAC);
	}
	if (ret) {
		data->needs_restore = true;
	}
	return ret;
}

static int start_stream(const struct device *dev)
{
	const struct ads1298_config *cfg = dev->config;
	struct ads1298_data *data = dev->data;

	if (data->needs_restore) {
		int ret = prepare_chip(dev);

		if (ret) {
			return ret;
		}
		data->needs_restore = false;
	} else {
		for (uint32_t ch = 0; ch < CHANNELS; ++ch) {
			if (!(data->dirty_channels & BIT(ch))) {
				continue;
			}
			int ret = write_checked(&data->control_spi, CH1SET + ch,
						data->gain[ch] | CHANNEL_MUX, 0xf7);

			if (ret) {
				data->needs_restore = true;
				return ret;
			}
		}
	}
	data->dirty_channels = 0;
	k_sem_reset(&data->frame_ready);
	k_spinlock_key_t key = k_spin_lock(&data->drdy_lock);

	data->drdy_count = 0;
	data->timestamp_us = 0;
	k_spin_unlock(&data->drdy_lock, key);
	data->consumed = 0;
	data->missed_samples = 0;
	data->invalid_frames = 0;
	data->overlapped_frames = 0;
	if (gpio_pin_interrupt_configure_dt(&cfg->drdy, GPIO_INT_EDGE_TO_ACTIVE) ||
	    command(&data->control_spi, CMD_RDATAC) || gpio_pin_set_dt(&cfg->start, 1)) {
		(void)end_conversions(dev);
		data->needs_restore = true;
		return -EIO;
	}
	return 0;
}

int ads1298_start(const struct device *dev)
{
	struct ads1298_data *data = dev->data;

	if (k_mutex_lock(&data->io_lock, K_NO_WAIT)) {
		return -EBUSY;
	}
	int ret = -EBUSY;

	if (data->owner == RAW_STREAM) {
		ret = -EALREADY;
	} else if (data->owner == IDLE) {
		ret = start_stream(dev);
		if (!ret) {
			data->owner = RAW_STREAM;
		}
	}
	k_mutex_unlock(&data->io_lock);
	return ret;
}

int ads1298_stop(const struct device *dev)
{
	struct ads1298_data *data = dev->data;

	if (k_mutex_lock(&data->io_lock, K_NO_WAIT)) {
		return -EBUSY;
	}
	int ret = 0;

	if (data->owner == ADC_SEQUENCE) {
		ret = -EBUSY;
	} else if (data->owner == RAW_STREAM || data->needs_restore) {
		ret = end_conversions(dev);
		data->owner = IDLE;
	}
	k_mutex_unlock(&data->io_lock);
	return ret;
}

static int read_valid_frame(const struct device *dev, struct ads1298_frame *frame,
			    k_timeout_t timeout)
{
	static const uint8_t zeros[ADS1298_FRAME_BYTES];
	struct ads1298_data *data = dev->data;
	const struct ads1298_config *cfg = dev->config;
	k_timepoint_t end = sys_timepoint_calc(timeout);

	do {
		if (k_sem_take(&data->frame_ready, sys_timepoint_timeout(end))) {
			break;
		}
		k_spinlock_key_t key = k_spin_lock(&data->drdy_lock);
		uint32_t count = data->drdy_count;
		uint32_t timestamp = data->timestamp_us;

		k_spin_unlock(&data->drdy_lock, key);
		if (count == data->consumed) {
			continue;
		}
		data->missed_samples += count - data->consumed - 1U;
		data->consumed = count;
		int ret = transfer(&cfg->spi, zeros, frame->raw, sizeof(frame->raw));

		key = k_spin_lock(&data->drdy_lock);
		bool overlap = data->drdy_count != count;

		k_spin_unlock(&data->drdy_lock, key);
		if (overlap) {
			data->overlapped_frames++;
		} else if (ret || (frame->raw[0] & 0xf0) != 0xc0) {
			data->invalid_frames++;
		} else {
			frame->sequence = count - 1U;
			frame->timestamp_us = timestamp;
			return 0;
		}
	} while (!sys_timepoint_expired(end));

	return -ETIMEDOUT;
}

int ads1298_read_frame(const struct device *dev, struct ads1298_frame *frame, k_timeout_t timeout)
{
	struct ads1298_data *data = dev->data;

	if (frame == NULL) {
		return -EINVAL;
	}
	if (k_mutex_lock(&data->io_lock, K_NO_WAIT)) {
		return -EBUSY;
	}
	int ret = data->owner == ADC_SEQUENCE ? -EBUSY : -EPIPE;

	if (data->owner == RAW_STREAM) {
		ret = read_valid_frame(dev, frame, timeout);
	}

	k_mutex_unlock(&data->io_lock);
	return ret;
}

static int channel_setup(const struct device *dev, const struct adc_channel_cfg *ch)
{
	/* Array index is the GAINn register encoding. The physical inputs are fixed pairs. */
	static const enum adc_gain gains[] = {
		ADC_GAIN_6, ADC_GAIN_1, ADC_GAIN_2, ADC_GAIN_3, ADC_GAIN_4, ADC_GAIN_8, ADC_GAIN_12,
	};
	struct ads1298_data *data = dev->data;

	if (ch->channel_id >= CHANNELS) {
		return -EINVAL;
	}
	if (!ch->differential || ch->reference != ADC_REF_INTERNAL ||
	    ch->acquisition_time != ADC_ACQ_TIME_DEFAULT) {
		return -ENOTSUP;
	}
	size_t code = 0;

	while (code < ARRAY_SIZE(gains) && gains[code] != ch->gain) {
		++code;
	}
	if (code == ARRAY_SIZE(gains)) {
		return -ENOTSUP;
	}
	if (k_mutex_lock(&data->io_lock, K_NO_WAIT)) {
		return -EBUSY;
	}
	int ret = -EBUSY;

	if (data->owner == IDLE) {
		uint8_t bit = BIT(ch->channel_id);
		uint8_t gain = code << 4;

		if (data->gain[ch->channel_id] != gain) {
			data->gain[ch->channel_id] = gain;
			data->dirty_channels |= bit;
		}
		data->configured_channels |= bit;
		ret = 0;
	}
	k_mutex_unlock(&data->io_lock);
	return ret;
}

static int validate_sequence(const struct ads1298_data *data, const struct adc_sequence *seq)
{
	if (!seq->buffer || !seq->channels || (seq->channels & ~data->configured_channels)) {
		return -EINVAL;
	}
	/* ADS1298 has no self-calibration command; the ADC API ignores that flag here. */
	if (seq->resolution != 24 || seq->oversampling) {
		return -ENOTSUP;
	}
	size_t rows = seq->options ? 1U + seq->options->extra_samplings : 1U;
	size_t bytes = rows * POPCOUNT(seq->channels) * sizeof(int32_t);

	return seq->buffer_size < bytes ? -ENOMEM : 0;
}

static void store_samples(uint8_t *dest, uint32_t mask, const struct ads1298_frame *frame)
{
	for (int ch = 0; ch < CHANNELS; ++ch) {
		if (mask & BIT(ch)) {
			int32_t sample = sign_extend(sys_get_be24(&frame->raw[3 + 3 * ch]), 23);

			memcpy(dest, &sample, sizeof(sample));
			dest += sizeof(sample);
		}
	}
}

static int read_sequence(const struct device *dev)
{
	struct ads1298_data *data = dev->data;
	const struct adc_sequence *seq = &data->sequence;
	const struct adc_sequence_options *opts = seq->options;
	const uint32_t interval = opts ? opts->interval_us : 0;
	const size_t stride = POPCOUNT(seq->channels) * sizeof(int32_t);
	struct ads1298_frame frame;
	uint8_t *dest = seq->buffer;
	uint16_t row = 0;
	int status = 0;
	int ret = start_stream(dev);

	if (ret) {
		return ret;
	}
	if (interval) {
		k_timer_start(&data->interval_timer, K_USEC(interval), K_USEC(interval));
	}
	for (;;) {
		ret = read_valid_frame(dev, &frame, FRAME_TIMEOUT);
		if (ret) {
			data->needs_restore = true;
			break;
		}
		store_samples(dest, seq->channels, &frame);
		enum adc_action action = ADC_ACTION_CONTINUE;

		if (opts && opts->callback) {
			action = opts->callback(dev, seq, row);
		}
		if (action == ADC_ACTION_FINISH ||
		    (action != ADC_ACTION_REPEAT && (!opts || row == opts->extra_samplings))) {
			break;
		}
		if (action != ADC_ACTION_REPEAT) {
			++row;
			dest += stride;
		}
		if (interval) {
			if (k_timer_status_get(&data->interval_timer)) {
				status = -EBUSY; /* Finish filling the buffer even after an overrun. */
			} else {
				k_timer_status_sync(&data->interval_timer);
			}
			/* Take a new conversion after the scheduled sampling instant. */
			k_spinlock_key_t key = k_spin_lock(&data->drdy_lock);

			data->consumed = data->drdy_count;
			k_spin_unlock(&data->drdy_lock, key);
		}
	}
	if (interval) {
		k_timer_stop(&data->interval_timer);
	}
	int stop_ret = end_conversions(dev);

	if (ret || stop_ret) {
		return ret ? ret : stop_ret;
	}
	return status;
}

static void release_sequence(struct ads1298_data *data)
{
	k_mutex_lock(&data->io_lock, K_FOREVER);
	data->owner = IDLE;
	k_mutex_unlock(&data->io_lock);
	k_sem_give(&data->sequence_lock);
}

static int reserve_sequence(const struct device *dev, const struct adc_sequence *seq)
{
	struct ads1298_data *data = dev->data;

	k_sem_take(&data->sequence_lock, K_FOREVER);
	if (k_mutex_lock(&data->io_lock, K_NO_WAIT)) {
		k_sem_give(&data->sequence_lock);
		return -EBUSY;
	}
	int ret = data->owner == IDLE ? validate_sequence(data, seq) : -EBUSY;

	if (!ret) {
		data->owner = ADC_SEQUENCE;
		data->sequence = *seq;
		if (seq->options) {
			data->options = *seq->options;
			data->sequence.options = &data->options;
		}
	}
	k_mutex_unlock(&data->io_lock);
	if (ret) {
		k_sem_give(&data->sequence_lock);
	}
	return ret;
}

static int ads1298_adc_read(const struct device *dev, const struct adc_sequence *seq)
{
	int ret = reserve_sequence(dev, seq);

	if (!ret) {
		ret = read_sequence(dev);
		release_sequence(dev->data);
	}
	return ret;
}

#ifdef CONFIG_ADC_ASYNC
static void async_thread(void *arg, void *unused1, void *unused2)
{
	const struct device *dev = arg;
	struct ads1298_data *data = dev->data;

	ARG_UNUSED(unused1);
	ARG_UNUSED(unused2);
	for (;;) {
		k_sem_take(&data->request, K_FOREVER);
		struct k_poll_signal *signal = data->signal;
		int ret = read_sequence(dev);

		release_sequence(data);
		if (signal) {
			k_poll_signal_raise(signal, ret);
		}
	}
}

static int ads1298_adc_read_async(const struct device *dev, const struct adc_sequence *seq,
				  struct k_poll_signal *signal)
{
	struct ads1298_data *data = dev->data;
	int ret = reserve_sequence(dev, seq);

	if (!ret) {
		data->signal = signal;
		k_sem_give(&data->request);
	}
	return ret;
}
#endif

static DEVICE_API(adc, ads1298_api) = {
	.channel_setup = channel_setup,
	.read = ads1298_adc_read,
#ifdef CONFIG_ADC_ASYNC
	.read_async = ads1298_adc_read_async,
#endif
	.ref_internal = 2400,
};

static int ads1298_init(const struct device *dev)
{
	const struct ads1298_config *cfg = dev->config;
	struct ads1298_data *data = dev->data;

	if (!gpio_is_ready_dt(&cfg->start) || !gpio_is_ready_dt(&cfg->pwdn) ||
	    !gpio_is_ready_dt(&cfg->reset) || !gpio_is_ready_dt(&cfg->drdy)) {
		return -ENODEV;
	}
	if (gpio_pin_configure_dt(&cfg->start, GPIO_OUTPUT_INACTIVE) ||
	    gpio_pin_configure_dt(&cfg->pwdn, GPIO_OUTPUT_ACTIVE) ||
	    gpio_pin_configure_dt(&cfg->reset, GPIO_OUTPUT_INACTIVE) ||
	    gpio_pin_configure_dt(&cfg->drdy, GPIO_INPUT)) {
		return -EIO;
	}
	if (!spi_is_ready_dt(&cfg->spi) || (cfg->clock && !device_is_ready(cfg->clock))) {
		return -ENODEV;
	}
	if (IS_ENABLED(CONFIG_COUNTER) && cfg->clock &&
	    (counter_get_frequency(cfg->clock) != 1000000U ||
	     !counter_is_counting_up(cfg->clock) || counter_get_top_value(cfg->clock) != UINT32_MAX)) {
		return -EINVAL;
	}
	data->dev = dev;
	data->control_spi = cfg->spi;
	/* Allow 4 tCLK between command bytes with the internal 2.048 MHz oscillator. */
	data->control_spi.config.frequency = MIN(data->control_spi.config.frequency, 1000000U);
	memset(data->gain, CHANNEL_GAIN, sizeof(data->gain));
	int ret = prepare_chip(dev);

	if (ret) {
		gpio_pin_set_dt(&cfg->pwdn, 1);
		return ret;
	}
	k_mutex_init(&data->io_lock);
	k_sem_init(&data->frame_ready, 0, 1);
	k_sem_init(&data->sequence_lock, 1, 1);
	k_timer_init(&data->interval_timer, NULL, NULL);
	gpio_init_callback(&data->drdy_cb, on_drdy, BIT(cfg->drdy.pin));
	ret = gpio_add_callback(cfg->drdy.port, &data->drdy_cb);

	if (ret) {
		return ret;
	}
	ret = IS_ENABLED(CONFIG_COUNTER) && cfg->clock ? counter_start(cfg->clock) : 0;
	if (ret && ret != -EALREADY) {
		gpio_remove_callback(cfg->drdy.port, &data->drdy_cb);
		return ret;
	}
#ifdef CONFIG_ADC_ASYNC
	k_sem_init(&data->request, 0, 1);
	k_thread_create(&data->thread, data->stack, K_KERNEL_STACK_SIZEOF(data->stack),
			async_thread, (void *)dev, NULL, NULL, CONFIG_MAIN_THREAD_PRIORITY,
			0, K_NO_WAIT);
#endif
	return 0;
}

#define ADS1298_DEFINE(inst)									\
	BUILD_ASSERT(!DT_INST_NODE_HAS_PROP(inst, timestamp_counter) || IS_ENABLED(CONFIG_COUNTER), \
		     "Enable CONFIG_COUNTER to use timestamp-counter");					\
	static const struct ads1298_config ads1298_config_##inst = {				\
		.spi = SPI_DT_SPEC_INST_GET(inst, SPI_WORD_SET(8) | SPI_MODE_CPHA),		\
		.drdy = GPIO_DT_SPEC_INST_GET(inst, drdy_gpios),				\
		.pwdn = GPIO_DT_SPEC_INST_GET(inst, pwdn_gpios),				\
		.reset = GPIO_DT_SPEC_INST_GET(inst, reset_gpios),				\
		.start = GPIO_DT_SPEC_INST_GET(inst, start_gpios),				\
		.clock = DEVICE_DT_GET_OR_NULL(DT_INST_PHANDLE(inst, timestamp_counter)),	\
	};											\
	static struct ads1298_data ads1298_data_##inst;						\
	DEVICE_DT_INST_DEFINE(inst, ads1298_init, NULL, &ads1298_data_##inst,			\
			      &ads1298_config_##inst, POST_KERNEL, CONFIG_ADS1298_INIT_PRIORITY,	\
			      &ads1298_api);

DT_INST_FOREACH_STATUS_OKAY(ADS1298_DEFINE)
