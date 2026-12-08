#ifndef ADS1298_PORT_H_
#define ADS1298_PORT_H_

#include <stdint.h>
#include <zephyr/device.h>
#include <zephyr/kernel.h>

/* Three status bytes followed by eight signed 24-bit samples, MSB first. */
#define ADS1298_FRAME_BYTES 27U

struct ads1298_frame {
	uint32_t sequence;     /* First DRDY after start is 0. Gaps are lost conversions. */
	uint32_t timestamp_us; /* Captured at DRDY. Both fields wrap modulo 2^32. */
	uint8_t raw[ADS1298_FRAME_BYTES];
};

/*
 * Use a ready ti,ads1298 device from thread context. One caller owns acquisition.
 * Overlapping API calls return -EBUSY.
 *
 * The device probes and verifies Kconfig defaults during initialization. Changes
 * made by adc_channel_setup() apply to the next start or ADC sequence. Both
 * interfaces share the converter. Stop the raw stream before calling adc_read().
 * Returns -EBUSY during an ADC sequence, -EALREADY for a running raw stream,
 * or a negative error from hardware configuration or stream startup.
 */
int ads1298_start(const struct device *dev);

/* Wait for a complete, valid frame. Returns -ETIMEDOUT when the deadline
 * expires, or -EPIPE if stopped. Output is valid only on success.
 */
int ads1298_read_frame(const struct device *dev, struct ads1298_frame *frame,
		       k_timeout_t timeout);

/* Lower START and disable the DRDY interrupt. Safe to repeat. */
int ads1298_stop(const struct device *dev);

#endif /* ADS1298_PORT_H_ */
