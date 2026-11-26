/*
 * The speakers of the Redmi K40 (alioth): two Cirrus Logic CS35L41 amplifiers.
 *
 * Not the Awinic AW88261 devices that board/speaker.c drives (feature "speaker-aw88261"):
 * the CS35L41 is a "smart PA" whose protection runs on a DSP inside the chip, and its
 * firmware and per-unit calibration are loaded over I2C before it can play. The two
 * amplifiers share a reset pin and sit on the SoC's QUPv3 SE3 bus (GPIO 119 data, 120 clock),
 * which this driver bit-bangs by hand -- the bus is on the TLMM NORTH block (0x0f900000),
 * not the pins { } TLMM the other part drivers use.
 *
 * The wiring, the firmware's layout and the register sequence are those of the phone's own
 * Android driver (Xiaomi's kernel, techpack/audio/asoc/codecs/cs35l41) and of Cirrus's
 * HALO v3 / WMDR v1 firmware format (wmfw.h, wm_adsp.c). The firmware and calibration live
 * in fw/cs35l41/ of the small image (userland/build.sh, from the phone's /vendor/firmware):
 *
 *   cs35l41-dsp1-spk-prot-revb2.wmfw        the protection DSP's program (HALO v3)
 *   cs35l41-dsp1-spk-prot-RCV-revb2.bin     the receiver's (0x40) coefficients (WMDR v1)
 *   cs35l41-dsp1-spk-prot-revb2.bin         the speaker's (0x41) coefficients (WMDR v1)
 *   cs35l41_cal_right.bin / cs35l41_cal.bin per-unit speaker resistance (4 bytes, little endian)
 *
 * Two uses:
 *
 *   umi_amp_probe=N   a read-only, staged look at the bus and the chips (N=1..5; see
 *                     umi_amp_probe_thread below). Pins are restored.
 *
 *   umi_speaker_prepare() and the rest, for the sound's path (board/sound.c): the
 *   amplifiers set up and run as Android's driver does, with the DSP's speaker protection
 *   doing what the AW88261 driver has to do with the guard (board/guard.c).
 *
 * Every write is read back; a value that does not read back, a byte nobody acknowledges,
 * or a fault in the chip's status (under-voltage, over-current of the boost or the output,
 * over-temperature, no clock, over-voltage) has both amplifiers held in reset at once.
 *
 * I2C is bit-banged on the two GPIOs: a pin is either driven low or let go (the board's
 * pull-ups raise it), at 100 kHz at most. The bus's timing is the "careful" one: a change
 * of a line is read back before its delay counts, the clock stays low a whole low time
 * before a START, the data line must be seen high before the clock goes up, and a clock
 * held low for 500 us or a data line the other side holds fails the transfer. The old
 * timing (sound_i2c_fix=0) let a repeated START land inside the ACK before it, and the
 * amplifier took a read for a write.
 *
 * Register layouts: Cirrus's cs35l41-reg.h and cs35l41-tables.c; the pins are the phone's
 * own device tree (cirrus,cs35l41@40 "RCV", @41 the right/speaker channel).
 */
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <machine/machine_routines.h>
#include <pexpert/pexpert.h>
#include <sys/systm.h>

#include "kernel.h"
#include "board.h"
#include "log.h"

static vm_offset_t tlmm;                /* the TLMM NORTH block, mapped on first use */
static bool leaving;                    /* on a panic's way out: nothing sleeps */

/* Every line to the loader's log as well: what is written to the amplifiers should be known even if the kernel dies. */
HAKIOS_DEFINE_SAY(!leaving)

#include "mmio.h"
#include "time.h"

#define wait_ms(ms)             hakios_wait_ms((ms), leaving)   /* (spun on the way out) */

/* ---- pins ------------------------------------------------------------------------------------------ */
/* GPIO 119/120 are on the SoC's second, NORTH TLMM block, not the pins { } one (0x0f100000). */
#define TLMM_NORTH_PHYS         0x0f900000UL
#define TLMM_SIZE               0x100000UL
#define GPIO_CFG(n)             (tlmm + 0x1000UL * (n))         /* [1:0] pull, [5:2] function, [8:6] drive, [9] output */
#define GPIO_IO(n)              (tlmm + 0x1000UL * (n) + 4)     /* bit 0 in, bit 1 out */
#define CFG_OUTPUT              (1u << 9)

#define CS35L41_I2C_SDA         119
#define CS35L41_I2C_SCL         120
/* Redmi K40 (live DT cirrus,cs35l41@40 "RCV", @41 the right/speaker channel). */
#define CS35L41_SPK_ADDR        0x41
#define CS35L41_RCV_ADDR        0x40
#define CS35L41_IRQ_RCV         113     /* @40 interrupt gpio 113, @41 gpio 112 */
#define CS35L41_IRQ_SPK         112
#define CS35L41_RESET           114
#define CS35L41_DEVID           0x00000000u
#define CS35L41_REVID           0x00000004u
#define CS35L41_CHIP_ID         0x00035a40u

static uint32_t saved_cfg[2], saved_io[2];
static uint32_t amp_probe_level;

/*
 * The bus's timing (sound_i2c_fix=0: as it was before the careful one). See the file comment.
 */
static bool i2c_careful = true, i2c_fault;

static void
i2c_line(unsigned pin, bool release)
{
	/* GPIO function, 2 mA, no internal pull; the SE3 bus has board pull-ups. */
	wr(GPIO_IO(pin), 0);
	wr(GPIO_CFG(pin), release ? 0 : CFG_OUTPUT);
	if (i2c_careful) {
		(void) rd(GPIO_CFG(pin));       /* (the write has reached the pin once this read is back) */
	}
}

static bool
i2c_level(unsigned pin)
{
	return (rd(GPIO_IO(pin)) & 1) != 0;
}

static bool
i2c_bus_take(void)
{
	unsigned pins[2] = { CS35L41_I2C_SDA, CS35L41_I2C_SCL };
	for (unsigned i = 0; i < 2; i++) {
		saved_cfg[i] = rd(GPIO_CFG(pins[i]));
		saved_io[i] = rd(GPIO_IO(pins[i]));
	}
	i2c_line(CS35L41_I2C_SDA, true);
	i2c_line(CS35L41_I2C_SCL, true);
	spin_us(10);
	if (!i2c_level(CS35L41_I2C_SDA) || !i2c_level(CS35L41_I2C_SCL)) {
		for (unsigned i = 0; i < 2; i++) {
			wr(GPIO_IO(pins[i]), saved_io[i] & 2);
			wr(GPIO_CFG(pins[i]), saved_cfg[i]);
		}
		return false;
	}
	return true;
}

static void
i2c_bus_give(void)
{
	unsigned pins[2] = { CS35L41_I2C_SDA, CS35L41_I2C_SCL };
	for (unsigned i = 0; i < 2; i++) {
		wr(GPIO_IO(pins[i]), saved_io[i] & 2);
		wr(GPIO_CFG(pins[i]), saved_cfg[i]);
	}
}

/* The clock let go, and up once the line is (a device may hold it low until it is ready): 500 us of that is a fault. */
static void
i2c_clock_up(void)
{
	unsigned waited = 0;

	i2c_line(CS35L41_I2C_SCL, true);
	while (!i2c_level(CS35L41_I2C_SCL) && waited < 100) {
		spin_us(5);
		waited++;
	}
	if (waited == 100 && i2c_careful) {
		i2c_fault = true;
	}
}

static void
i2c_start(void)
{
	if (i2c_careful) {
		spin_us(5);                     /* (the clock low a whole low time: an ACK before is let go of) */
		i2c_line(CS35L41_I2C_SDA, true);
		for (unsigned waited = 0; !i2c_level(CS35L41_I2C_SDA); waited++) {
			if (waited == 20) {
				i2c_fault = true;   /* (the other side holds the data line) */
				break;
			}
			spin_us(5);
		}
		spin_us(1);
		i2c_clock_up();
	} else {
		i2c_line(CS35L41_I2C_SDA, true);
		i2c_line(CS35L41_I2C_SCL, true);
	}
	spin_us(5);
	i2c_line(CS35L41_I2C_SDA, false);
	spin_us(5);
	i2c_line(CS35L41_I2C_SCL, false);
	spin_us(5);
}

static void
i2c_stop(void)
{
	i2c_line(CS35L41_I2C_SDA, false);
	spin_us(5);
	if (i2c_careful) {
		i2c_clock_up();
	} else {
		i2c_line(CS35L41_I2C_SCL, true);
	}
	spin_us(5);
	i2c_line(CS35L41_I2C_SDA, true);
	spin_us(5);
}

static bool
i2c_bit(bool output)
{
	i2c_line(CS35L41_I2C_SDA, output);
	spin_us(5);
	if (i2c_careful) {
		i2c_clock_up();
	} else {
		i2c_line(CS35L41_I2C_SCL, true);
		for (unsigned waited = 0; !i2c_level(CS35L41_I2C_SCL) && waited < 100; waited++) {
			spin_us(5);
		}
	}
	spin_us(5);
	bool input = i2c_level(CS35L41_I2C_SDA);
	i2c_line(CS35L41_I2C_SCL, false);
	if (i2c_careful) {
		spin_us(1);                     /* (the data line held past the clock's fall before it changes) */
	}
	return input;
}

static bool
i2c_write_byte(uint8_t byte)
{
	for (int bit = 7; bit >= 0; bit--) {
		i2c_bit((byte >> bit) & 1);
	}
	return !i2c_bit(true);
}

static uint8_t
i2c_read_byte(bool more)
{
	uint8_t byte = 0;
	for (int bit = 7; bit >= 0; bit--) {
		byte = (uint8_t)(byte << 1 | i2c_bit(true));
	}
	i2c_bit(!more);
	return byte;
}

static bool
cs35l41_read(uint8_t address, uint32_t reg, uint32_t *value)
{
	bool ack = false;
	if (!i2c_bus_take()) {
		say("umi-audio: SE3 bus is not idle (GPIO119=%u, GPIO120=%u); left untouched\n",
		    i2c_level(CS35L41_I2C_SDA), i2c_level(CS35L41_I2C_SCL));
		return false;
	}

	i2c_fault = false;
	i2c_start();
	ack = i2c_write_byte((uint8_t)(address << 1));
	for (int shift = 24; ack && shift >= 0; shift -= 8) {
		ack = i2c_write_byte((uint8_t)(reg >> shift));
	}
	if (ack) {
		i2c_start();
		ack = i2c_write_byte((uint8_t)(address << 1 | 1));
	}
	if (ack) {
		*value = (uint32_t)i2c_read_byte(true) << 24;
		*value |= (uint32_t)i2c_read_byte(true) << 16;
		*value |= (uint32_t)i2c_read_byte(true) << 8;
		*value |= i2c_read_byte(false);
	}
	i2c_stop();
	i2c_bus_give();
	return ack && !i2c_fault;
}

/* Firmware staging follows Cirrus wmfw.h/wm_adsp.c: HALO v3 packed memories and WMDR coefficients. */
extern const uint8_t *hakios_image_file(const char *, const char *, uint64_t *, int *);

static uint32_t le32(const uint8_t *p)
{
	return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

static uint32_t be32(const uint8_t *p)
{
	return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3];
}

static bool
cs35l41_bytes(uint8_t address, uint32_t reg, uint8_t *bytes, uint32_t length, bool write)
{
	if (length == 0 || length > 60 || (length & 3) || (reg & 3) || !i2c_bus_take()) {
		return false;
	}
	i2c_fault = false;
	i2c_start();
	bool ack = i2c_write_byte(address << 1);
	for (int shift = 24; ack && shift >= 0; shift -= 8) {
		ack = i2c_write_byte(reg >> shift);
	}
	if (!write && ack) {
		i2c_start();
		ack = i2c_write_byte(address << 1 | 1);
	}
	for (uint32_t i = 0; ack && i < length; i++) {
		if (write) {
			ack = i2c_write_byte(bytes[i]);
		} else {
			bytes[i] = i2c_read_byte(i + 1 < length);
		}
	}
	i2c_stop();
	i2c_bus_give();
	return ack && !i2c_fault;
}

static bool
cs35l41_write(uint8_t address, uint32_t reg, uint32_t value)
{
	uint8_t data[4] = { value >> 24, value >> 16, value >> 8, value };
	bool ok = cs35l41_bytes(address, reg, data, sizeof(data), true);
	if (!ok) say("umi-audio: amp %#x register write failed at %#x (value %#x)\n", address, reg, value);
	return ok;
}

/* a set-up given up at once (umi_speaker_abort(): the sound is being taken down); chunks written again in this one */
static volatile bool setup_abort;
static unsigned chunks_again;

static bool
cs35l41_memory(uint8_t address, uint32_t reg, const uint8_t *data, uint32_t length)
{
	uint8_t chunk[60], readback[60];
	for (uint32_t done = 0; done < length;) {
		uint32_t n = length - done;
		if (n > sizeof(chunk)) n = sizeof(chunk);
		memcpy(chunk, data + done, n);
		/* (a chunk that does not read back as written is written again, twice at most) */
		for (unsigned attempt = 0;; attempt++) {
			bool wrote, read;
			uint32_t at = 0;

			if (setup_abort) {
				say("umi-audio: amp %#x: the set-up is given up: the sound is being taken down\n", address);
				return false;
			}
			wrote = cs35l41_bytes(address, reg + done, chunk, n, true);
			read = wrote && cs35l41_bytes(address, reg + done, readback, n, false);
			if (read && memcmp(chunk, readback, n) == 0) {
				break;
			}
			if (i2c_careful && attempt < 2) {
				chunks_again++;
				continue;
			}
			while (read && at < n && chunk[at] == readback[at]) {
				at++;
			}
			if (!wrote || !read) {
				say("umi-audio: amp %#x memory verification failed at %#x: the %s was not answered\n", address,
				    reg + done, wrote ? "read back" : "write");
			} else {
				say("umi-audio: amp %#x memory verification failed at %#x: byte %u read back %#x, written %#x\n",
				    address, reg + done, at, readback[at], chunk[at]);
			}
			return false;
		}
		done += n;
		/* Give the scheduler a chance between I2C bursts. */
		wait_ms(1);
	}
	return true;
}

/* Explicit memory windows: no firmware record may address amplifier controls. */
static bool
cs35l41_region(uint32_t type, uint32_t offset, uint32_t length, bool coeff, uint32_t *reg)
{
	uint32_t base, limit, scale;
	switch (type) {
	case 0x10: base = 0x03800000; limit = 0x4fec; scale = 5; break;
	case 0x11: base = 0x02000000; limit = 0x2ff4; scale = 3; break;
	case 0x12: base = 0x02c00000; limit = 0x17f4; scale = 3; break;
	case 5: base = 0x02800000; limit = 0x3ff8; scale = 4; break;
	case 6: base = 0x03400000; limit = 0x1ff8; scale = 4; break;
	default: return false;
	}
	uint64_t at = (uint64_t)offset * scale;
	if (type == 0x11 || type == 0x12) at &= ~3ull;
	if ((type == 0x10 && length % 20) || ((type == 0x11 || type == 0x12) && length % 12)) return false;
	if (coeff) at = offset; /* WMDR's offset is already in bytes. */
	if ((at & 3) || (length & 3) || length == 0 || at > limit || length > limit - at) return false;
	*reg = base + (uint32_t)at;
	return true;
}

struct cs_algorithm { uint32_t id, xm, ym; };
static uint32_t halo_xm[2], cspl_xm[2];
static uint32_t halo_fw_version[2];   /* 0x300 Mi 10, 0xd00 Redmi K40 */
static bool runtime_preparing;

static bool
cs35l41_preload(uint8_t address)
{
	uint64_t size = 0, coeff_size = 0;
	const uint8_t *fw = NULL;
	for (unsigned retry = 0; retry < 100 && fw == NULL; retry++) {
		fw = hakios_image_file("fw/cs35l41", "cs35l41-dsp1-spk-prot-revb2.wmfw", &size, NULL);
		if (fw == NULL) wait_ms(100);
	}
	const char *coeff_name = address == CS35L41_RCV_ADDR ? "cs35l41-dsp1-spk-prot-RCV-revb2.bin" :
	    "cs35l41-dsp1-spk-prot-revb2.bin";
	const uint8_t *coeff = hakios_image_file("fw/cs35l41", coeff_name, &coeff_size, NULL);
	if (!fw || size < 40 || size > 128 * 1024 || memcmp(fw, "WMFW", 4) || le32(fw + 4) != 40 ||
	    fw[10] != 4 || fw[11] != 3 || !coeff || coeff_size < 16 || coeff_size > 64 * 1024 ||
	    memcmp(coeff, "WMDR", 4) || le32(coeff + 4) != 16 || coeff[11] != 1) {
		say("umi-audio: amp %#x: missing or unsupported HALO v3 / WMDR v1 firmware\n", address);
		return false;
	}
	/* Validate the entire WMFW before touching the chip. */
	unsigned regions = 0;
	for (uint64_t p = 40; p < size;) {
		if (size - p < 8) return false;
		uint32_t hdr = le32(fw + p), length = le32(fw + p + 4), reg;
		uint32_t type = hdr >> 24;
		if (length > size - p - 8) return false;
		if (type == 0xf2 || type == 0xfe || type == 0xff) {
			/* Control descriptions and text, never register writes. */
		} else if (!cs35l41_region(type, hdr & 0xffffff, length, false, &reg)) {
			say("umi-audio: invalid firmware memory record type %#x offset %#x length %u\n", type, hdr & 0xffffff, length);
			return false;
		} else {
			regions++;
		}
		p += 8 + length;
	}
	uint32_t value;
	if (!regions || !cs35l41_read(address, 0x0001001c, &value) || !(value & 2) ||
	    !cs35l41_read(address, 0x00010018, &value) || (value & 0x80000000) ||
	    !cs35l41_read(address, 0x00002014, &value) || (value & 1) ||
	    !cs35l41_write(address, 0x02bc1000, 0) ||
	    !cs35l41_read(address, 0x02bc1000, &value) || value != 0) {
		say("umi-audio: amp %#x: OTP/core/power prerequisites failed\n", address);
		return false;
	}
	say("umi-audio: amp %#x: loading %u HALO memory regions, with full readback; output remains disabled\n", address, regions);
	for (uint64_t p = 40; p < size;) {
		uint32_t hdr = le32(fw + p), length = le32(fw + p + 4), reg;
		if (cs35l41_region(hdr >> 24, hdr & 0xffffff, length, false, &reg)) {
			if (!cs35l41_memory(address, reg, fw + p + 8, length)) return false;
			say("umi-audio: amp %#x: verified %u firmware bytes at %#x\n", address, length, reg);
		}
		p += 8 + length;
	}
	uint8_t header[40];
	if (!cs35l41_bytes(address, 0x02800000, header, sizeof(header), false)) return false;
	uint32_t algorithms = be32(header + 36), fw_id = be32(header + 12);
	if ((be32(header + 4) >> 16) != 3 || algorithms > 16) {
		say("umi-audio: amp %#x: unexpected HALO algorithm header (block %#x, count %u)\n", address,
		    be32(header + 4), algorithms);
		return false;
	}
	struct cs_algorithm alg[17];
	alg[0] = (struct cs_algorithm){ fw_id, be32(header + 20), be32(header + 28) };
	for (uint32_t i = 0; i < algorithms; i++) {
		uint8_t entry[24];
		if (!cs35l41_bytes(address, 0x02800028 + i * 24, entry, sizeof(entry), false)) return false;
		alg[i + 1] = (struct cs_algorithm){ be32(entry), be32(entry + 8), be32(entry + 16) };
	}
	if (runtime_preparing && (fw_id != 0x400a4 || (be32(header + 16) != 0x300 && be32(header + 16) != 0xd00) ||
	    algorithms != 1 || alg[1].id != 0xcd)) {
		say("umi-audio: amp %#x protection firmware is not the validated revision\n", address);
		return false;
	}
	for (uint32_t i = 0; i <= algorithms; i++) {
		if (alg[i].xm > 4082 || alg[i].ym > 2046) return false;
	}
	halo_xm[address == CS35L41_RCV_ADDR] = 0x02800000 + 4 * alg[0].xm;
	halo_fw_version[address == CS35L41_RCV_ADDR] = be32(header + 16);
	for (uint32_t i = 1; i <= algorithms; i++) {
		if (alg[i].id == 0xcd) cspl_xm[address == CS35L41_RCV_ADDR] = 0x02800000 + 4 * alg[i].xm;
	}
	say("umi-audio: amp %#x: HALO firmware %#x version %#x, %u algorithms\n", address, fw_id,
	    be32(header + 16), algorithms);
	/* Two passes also validate every coefficient record before any tuning is applied. */
	for (unsigned pass = 0; pass < 2; pass++) {
		for (uint64_t p = 16; p < coeff_size;) {
			if (coeff_size - p < 20) return false;
			uint32_t offset = coeff[p] | (uint32_t)coeff[p + 1] << 8;
			uint32_t type = coeff[p + 2] | (uint32_t)coeff[p + 3] << 8;
			uint32_t id = le32(coeff + p + 4), length = le32(coeff + p + 16), reg = 0;
			if (length > coeff_size - p - 20) return false;
			if (type != 0xfc00 && type != 0xfe00 && type != 0xff00) {
				uint32_t a;
				for (a = 0; a <= algorithms && alg[a].id != id; a++) {}
				if (a > algorithms) {
					say("umi-audio: amp %#x: coefficient algorithm %#x missing\n", address, id);
					return false;
				}
				uint32_t base = type == 5 || type == 0x11 ? alg[a].xm : alg[a].ym;
				uint64_t at = (uint64_t)base * (type == 5 || type == 6 ? 4 : 3);
				if (type == 0x11 || type == 0x12) at &= ~3ull;
				at += offset;
				if (at > UINT32_MAX || !cs35l41_region(type, (uint32_t)at, length, true, &reg)) return false;
				if (pass) {
					if (!cs35l41_memory(address, reg, coeff + p + 20, length)) return false;
					say("umi-audio: amp %#x: verified %u tuning bytes at %#x\n", address, length, reg);
				}
			}
			p = (p + 20 + length + 3) & ~3ull;
			if (p > coeff_size) return false;
		}
	}
	say("umi-audio: amp %#x: protection firmware and %s verified in DSP memory; core stopped, speaker disabled\n",
	    address, coeff_name);
	return true;
}

/*
 * A register's other bits are written back as read -- read twice, and the same both times (sound_i2c_fix=1): with the
 * bus's old timing a read could come back all ones, and every bit outside the mask was then set.
 */
static bool
cs35l41_update(uint8_t a, uint32_t reg, uint32_t mask, uint32_t value)
{
	uint32_t old = 0, again = 0, check = 0;
	bool read = cs35l41_read(a, reg, &old);
	bool same = read && (!i2c_careful || (cs35l41_read(a, reg, &again) && again == old));
	bool ok = same && cs35l41_write(a, reg, (old & ~mask) | (value & mask)) &&
	    cs35l41_read(a, reg, &check) && (check & mask) == (value & mask);
	if (!ok) say("umi-audio: amp %#x register update failed at %#x: old %#x%s, readback %#x, mask %#x, wanted %#x\n",
	    a, reg, old, read && !same ? " (read again: not the same, nothing written)" : "", check, mask, value);
	return ok;
}

#include "cs35l41_otp.h"
#include "cs35l41_audio.h"

static bool unit_calibrated[2];

static bool
cs35l41_trims(uint8_t a)
{
	uint32_t id, words[32];
	if (!cs35l41_read(a, 0x10, &id)) return false;
	const struct cs35l41_otp_entry *map;
	unsigned count;
	if (id == 1 || id == 8) {
		map = cs35l41_otp_map_1;
		count = sizeof(cs35l41_otp_map_1) / sizeof(cs35l41_otp_map_1[0]);
	} else if (id == 2 || id == 6) {
		map = cs35l41_otp_map_2;
		count = sizeof(cs35l41_otp_map_2) / sizeof(cs35l41_otp_map_2[0]);
	} else {
		say("umi-audio: amp %#x unsupported OTP trim map %#x\n", a, id);
		return false;
	}
	for (unsigned i = 0; i < 32; i++) {
		if (!cs35l41_read(a, 0x400 + 4 * i, &words[i])) return false;
	}
	if (!cs35l41_write(a, 0x40, 0x55) || !cs35l41_write(a, 0x40, 0xaa)) return false;
	bool ok = true;
	unsigned bit = 80; /* Maps 1/2/6/8 start at OTP word 2, bit 16. */
	for (unsigned i = 0; i < count; i++) {
		unsigned size = map[i].size, shift = map[i].shift;
		if (!size || size > 32 || shift + size > 32 || bit + size > 1024) { ok = false; break; }
		uint64_t pair = words[bit / 32];
		if (bit % 32 + size > 32) pair |= (uint64_t)words[bit / 32 + 1] << 32;
		uint32_t mask = (uint32_t)((1ull << size) - 1);
		uint32_t value = (uint32_t)(pair >> (bit % 32)) & mask;
		bit += size;
		if (map[i].reg && !cs35l41_update(a, map[i].reg, mask << shift, value << shift)) {
			ok = false;
			break;
		}
	}
	bool lock = cs35l41_write(a, 0x40, 0xcc) && cs35l41_write(a, 0x40, 0x33);
	say("umi-audio: amp %#x OTP map %#x: %u trim fields, %s\n", a, id, count, ok && lock ? "applied" : "failed");
	return ok && lock;
}

static bool
cs35l41_board_setup(uint8_t a)
{
	uint32_t status = 0;
	unsigned waited;
	for (waited = 0; waited < 100; waited++) {
		if (!cs35l41_read(a, 0x1001c, &status)) return false;
		if (status & 2) break;
		wait_ms(1);
	}
	if (waited == 100 || !cs35l41_read(a, 0x10018, &status) || (status & 0x80000000)) return false;
	/* Rev B2 errata sequence from Xiaomi's Cirrus driver. */
	static const struct { uint32_t reg, value; } patch[] = {
		{0x40, 0x5555}, {0x40, 0xaaaa}, {0x4100, 0}, {0x4310, 0}, {0x4400, 0},
		{0x381c, 0x51}, {0x02bc20e0, 0}, {0x02bc2020, 0}, {0x4854, 0x01010000},
		{0x40, 0xcccc}, {0x40, 0x3333},
	};
	for (unsigned i = 0; i < sizeof(patch) / sizeof(patch[0]); i++) {
		if (!cs35l41_write(a, patch[i].reg, patch[i].value)) return false;
	}
	if (!cs35l41_trims(a)) return false;
	/* device tree: 1 uH, 15 uF, 4000 mA peak; brownout defaults from cs35l41_probe.
	 * Configure limits without enabling the output or boost. */
	return cs35l41_update(a, 0x3810, 0xffff, 0x2424) &&
	    cs35l41_update(a, 0x3814, 0xff03, 0x7500) &&
	    cs35l41_update(a, 0x3808, 0x7f, 0x40) &&
	    cs35l41_update(a, 0x201c, 0x1000, 0x1000) &&
	    cs35l41_write(a, 0x6404, 0x0200530e);
}

static bool
cs35l41_mailbox(uint8_t a, uint32_t cmd, uint32_t expected)
{
	uint32_t status = 0;
	if (!cs35l41_write(a, 0x00010814, 1u << 20) || /* IRQ2_STATUS2: clear DSP sticky */
	    !cs35l41_write(a, 0x00010014, 1u << 21) || /* IRQ1_STATUS2: clear AP sticky */
	    !cs35l41_update(a, 0x00010914, 1u << 20, 0) || /* IRQ2_MASK2 */
	    !cs35l41_write(a, 0x00013020, cmd)) return false;
	bool ack = false;
	for (unsigned i = 0; i < 30; i++) {
		wait_ms(1);
		if (!cs35l41_read(a, 0x00010014, &status)) break;
		if (status & (1u << 21)) { ack = true; break; }
	}
	cs35l41_write(a, 0x00010014, 1u << 21);
	cs35l41_update(a, 0x00010914, 1u << 20, 1u << 20);
	if (!cs35l41_read(a, 0x00013004, &status)) return false;
	say("umi-audio: amp %#x HALO mailbox cmd %u: ack=%u state=%u (expected %u)\n", a, cmd, ack, status, expected);
	return ack && status == expected;
}

static bool
cs35l41_dsp_boot(uint8_t a)
{
	/* 48 kHz I2S slave, 16-bit RX, BCLK reference 1.536 MHz (PLL code 0x1b).
	 * DSP-only test: GLOBAL_EN and AMP_EN remain zero, DAC is digitally muted. */
	if (!cs35l41_write(a, 0x00006000, 0x2004) ||
	    !cs35l41_update(a, 0x00002c0c, 0x1f, 3) ||
	    !cs35l41_update(a, 0x00004808, 0xff000755, 0x10000200) ||
	    !cs35l41_update(a, 0x00004840, 0x3f, 16) ||
	    !cs35l41_update(a, 0x00004820, 0x3f3f, a == CS35L41_SPK_ADDR ? 1 : 0x100) ||
	    !cs35l41_write(a, 0x00004c40, 8) || !cs35l41_write(a, 0x00004c44, 8) ||
	    !cs35l41_update(a, 0x00004800, 0x30000, 0x10000) ||
	    !cs35l41_update(a, 0x00002c04, 0x800, 0x800) ||
	    !cs35l41_update(a, 0x00002c04, 0x7e0, 0x1b << 5) ||
	    !cs35l41_update(a, 0x00002c04, 0x10, 0) ||
	    !cs35l41_update(a, 0x00002c04, 7, 0) ||
	    !cs35l41_update(a, 0x00002c04, 0x800, 0) ||
	    !cs35l41_update(a, 0x00002c04, 0x10010, 0x10010)) return false;
	uint32_t xm_bank, ym_bank, xm_size, ym_size;
	if (!cs35l41_read(a, 0x025e0038, &xm_bank) || !cs35l41_read(a, 0x025e003c, &ym_bank) ||
	    !cs35l41_read(a, 0x025e0010, &xm_size) || !cs35l41_read(a, 0x025e0018, &ym_size) ||
	    !xm_bank || !ym_bank || xm_size % xm_bank || ym_size % ym_bank ||
	    xm_size / xm_bank == 0 || xm_size / xm_bank > 31 || ym_size / ym_bank == 0 || ym_size / ym_bank > 31) {
		say("umi-audio: amp %#x invalid HALO memory-bank geometry\n", a);
		return false;
	}
	say("umi-audio: amp %#x HALO geometry: XM %u/%u, YM %u/%u\n", a, xm_size, xm_bank, ym_size, ym_bank);
	const uint32_t dsp = 0x02b80000;
	for (unsigned i = 0; i < 8; i++) {
		if (!cs35l41_update(a, dsp + 0x80 + 8 * i, 0x1f, 1) ||
		    !cs35l41_update(a, dsp + 0x280 + 8 * i, 0x1f, 1)) return false;
	}
	/* Clear HALO stream arbitration before its firmware owns it. */
	for (unsigned i = 0; i < 6; i++) {
		for (unsigned j = 0; j < 3; j++) {
			if (!cs35l41_write(a, dsp + 0x45000 + 16 * i + 4 * j, 0)) return false;
		}
	}
	for (unsigned i = 0; i < 8; i++) {
		if (!cs35l41_write(a, dsp + 0x45200 + 8 * i, 0xfc) ||
		    !cs35l41_write(a, dsp + 0x45400 + 8 * i, 0xfc) ||
		    !cs35l41_write(a, dsp + 0x45600 + 16 * i, 0xfc) ||
		    !cs35l41_write(a, dsp + 0x45604 + 16 * i, 0)) return false;
	}
	if (!cs35l41_write(a, dsp + 0x46020, 0xffffff) ||
	    !cs35l41_write(a, dsp + 0x46008, 0) ||
	    !cs35l41_write(a, dsp + 0x43140, 0x5555) ||
	    !cs35l41_write(a, dsp + 0x43140, 0xaaaa) ||
	    !cs35l41_write(a, dsp + 0x43000, (1u << (xm_size / xm_bank)) - 1) ||
	    !cs35l41_write(a, dsp + 0x43004, (1u << (ym_size / ym_bank)) - 1)) return false;
	static const uint32_t restricted[] = {
		0x43008, 0x4300c, 0x43014, 0x43018, 0x4301c, 0x43020, 0x43024, 0x4302c,
		0x43030, 0x43034, 0x43038, 0x4303c, 0x43044, 0x43048, 0x4304c, 0x43050, 0x43054, 0x4305c,
	};
	for (unsigned i = 0; i < sizeof(restricted) / sizeof(restricted[0]); i++) {
		if (!cs35l41_write(a, dsp + restricted[i], 0)) return false;
	}
	if (runtime_preparing) {
		uint32_t xm = cspl_xm[a == CS35L41_RCV_ADDR];
		/* Persisted Android resistance is a little-endian uint32 per amp.
		 * Keep CAL_AMBIENT from this amp's stock protection tuning, as Android does. */
		uint64_t cal_size = 0;
		const char *cal_name = a == CS35L41_RCV_ADDR ? "cs35l41_cal_right.bin" : "cs35l41_cal.bin";
		const uint8_t *cal = hakios_image_file("fw/cs35l41", cal_name, &cal_size, NULL);
		uint32_t resistance = cal && cal_size == 4 ? le32(cal) : 0;
		unit_calibrated[a == CS35L41_RCV_ADDR] = resistance >= 2000 && resistance <= 30000;
		if (!unit_calibrated[a == CS35L41_RCV_ADDR]) resistance = 8392;
		say("umi-audio: amp %#x: %s calibration R=%u; stock %s channel\n", a,
		    unit_calibrated[a == CS35L41_RCV_ADDR] ? "per-unit" : "fallback", resistance,
		    a == CS35L41_RCV_ADDR ? "top/left" : "bottom/right");
		if (!xm || !cs35l41_update(a, xm + 7 * 4, 0xffffff, resistance) ||
		    !cs35l41_update(a, xm + 9 * 4, 0xffffff, 1) ||
		    !cs35l41_update(a, xm + 10 * 4, 0xffffff, resistance + 1) ||
		    !cs35l41_write(a, 0x4c50, 0x28) || !cs35l41_write(a, 0x4c54, 0x21) ||
		    !cs35l41_write(a, 0x4c58, 0x3a) || !cs35l41_write(a, 0x4c5c, 0x3b)) return false;
	}
	if (!cs35l41_write(a, dsp + 0x43140, 0) || !cs35l41_write(a, 0x02bc1000, 1)) return false;
	wait_ms(30);
	uint32_t power, amp;
	if (!cs35l41_read(a, 0x2014, &power) || !cs35l41_read(a, 0x2018, &amp)) return false;
	say("umi-audio: amp %#x after HALO start: global power %#x, amplifier power %#x\n", a, power, amp);
	/* The protection firmware prepares AMP_EN/ADCs/boost itself (0x3321).
	 * GLOBAL_EN remains the host's output interlock throughout. */
	if (power & 1) return false;
	uint32_t heartbeat1 = 0, heartbeat2 = 0, cspl_state = 0, cspl_error = 0;
	uint32_t halo = halo_xm[a == CS35L41_RCV_ADDR], cspl = cspl_xm[a == CS35L41_RCV_ADDR];
	if (!halo || !cspl || !cs35l41_read(a, halo + 4, &heartbeat1)) return false;
	wait_ms(20);
	if (!cs35l41_read(a, halo + 4, &heartbeat2) ||
	    !cs35l41_read(a, cspl + 8, &cspl_state) || !cs35l41_read(a, cspl + 12, &cspl_error)) return false;
	say("umi-audio: amp %#x HALO heartbeat %u -> %u; CSPL state %u, error %#x\n", a,
	    heartbeat1, heartbeat2, cspl_state, cspl_error);
	if (halo_fw_version[a == CS35L41_RCV_ADDR] == 0xd00) {
		/* K11A firmware: no mailbox while GLOBAL_EN is zero (the vendor driver asks only after setting it).
		 * It has run if it brought the amplifier to its power-up state itself; umi_speaker_start() then
		 * proves the mailbox, mutes on, before any output. */
		bool ran = (amp & 0xffff) == 0x3321 && cspl_error == 0;
		say("umi-audio: amp %#x K11A protection firmware %s (amplifier power %#x, CSPL error %#x); mailbox checked at start\n",
		    a, ran ? "running" : "NOT RUNNING", amp, cspl_error);
		return ran;
	}
	/* Audio-frame heartbeat may pause while GLOBAL_EN is zero; mailbox ACK/state changes prove execution. */
	return cs35l41_mailbox(a, 1, 1) && cs35l41_mailbox(a, 2, 0);
}

static bool output_ready;
static bool output_on, reset_asserted;
static uint32_t reset_cfg, reset_io;
static uint32_t volume_attenuation = 320; /* register starts at -40 dB */

void
umi_speaker_quiesce(void)
{
	if (output_ready && tlmm) {
		wr(GPIO_IO(CS35L41_RESET), 0);
		__asm__ volatile("dmb oshst" ::: "memory");
		reset_asserted = true;
		output_on = false;
	}
}

/* A preempted bit-banged read can NACK even though the amp is healthy.
 * Retry transport failures only; a reported protection fault is never retried. */
static bool
cs35l41_health_read(uint8_t a, uint32_t reg, uint32_t *value)
{
	for (unsigned attempt = 0; attempt < 3; attempt++) {
		if (cs35l41_read(a, reg, value)) {
			if (attempt) say("umi-audio: amp %#x recovered I2C read at %#x after %u retries\n", a, reg, attempt);
			return true;
		}
		wait_ms(2);
	}
	say("umi-audio: amp %#x I2C read failed three times at %#x; output stopped\n", a, reg);
	return false;
}

/*
 * A word of all ones is what a read gives that the chip never drove, not what the chip holds. Such a word -- or a DSP
 * word of 24 ones -- is read again, with the chip's ID as a check of the transfer, before it counts.
 */
static bool
cs35l41_health_word(uint8_t a, uint32_t reg, uint32_t *value)
{
	if (!cs35l41_health_read(a, reg, value)) return false;
	for (unsigned again = 0; (*value == 0xffffffffu || *value == 0x00ffffffu) && again < 3; again++) {
		uint32_t id = 0;

		wait_ms(2);
		if (!cs35l41_health_read(a, 0, &id) || !cs35l41_health_read(a, reg, value)) return false;
		say("umi-audio: amp %#x read %#x as all ones; read again: %#x (chip ID %#x%s)\n", a, reg, *value, id,
		    id == CS35L41_CHIP_ID ? "" : ", NOT the CS35L41's");
	}
	return true;
}

/* boot-arg sound_test_fault=S: one health look S seconds after the first fails, as a fault would (the recovery, tried) */
static uint64_t test_fault_at;

bool
umi_speaker_healthy(void)
{
	if (!output_ready || reset_asserted) return false;
	if (test_fault_at != 0 && mach_absolute_time() >= test_fault_at) {
		test_fault_at = 0;
		say("umi-audio: sound_test_fault: this look fails as a fault would\n");
		say("umi-audio: both chips held in reset following amp %#x health failure\n", CS35L41_SPK_ADDR);
		umi_speaker_quiesce();
		return false;
	}
	for (unsigned i = 0; i < 2; i++) {
		uint8_t a = i ? CS35L41_RCV_ADDR : CS35L41_SPK_ADDR;
		uint32_t status = 0, error = 0;
		if (!cs35l41_health_word(a, 0x10010, &status)) goto fault;
		if (status & 0x800281c0) {
			say("umi-audio: amp %#x hardware protection: IRQ1_STATUS1=%#x, faults=%#x\n",
			    a, status, status & 0x800281c0);
			goto fault;
		}
		if (!cs35l41_health_word(a, cspl_xm[i] + 12, &error)) goto fault;
		if (error) {
			say("umi-audio: amp %#x protection DSP error=%#x, IRQ1_STATUS1=%#x\n", a, error, status);
			goto fault;
		}
		continue;
	fault:
		say("umi-audio: both chips held in reset following amp %#x health failure\n", a);
		umi_speaker_quiesce();
		return false;
	}
	return true;
}

void
umi_speaker_stop(void)
{
	if (!output_ready || !output_on || reset_asserted) return;
	for (unsigned i = 0; i < 2; i++) {
		uint8_t a = i ? CS35L41_RCV_ADDR : CS35L41_SPK_ADDR;
		cs35l41_write(a, 0x6000, 0x2004);
		cs35l41_update(a, 0x2024, 0x10, 0x10);
	}
	wait_ms(5);
	for (unsigned i = 0; i < 2; i++) {
		uint8_t a = i ? CS35L41_RCV_ADDR : CS35L41_SPK_ADDR;
		cs35l41_mailbox(a, 1, 1);
		cs35l41_update(a, 0x2014, 1, 0);
	}
	output_on = false;
	say("umi-audio: outputs muted and global power off; HALO protection remains ready\n");
}

/* Keep the amp's DSP and calibration loaded across brief silences. iOS may
 * start a new stream at any time; only the run's final teardown resets chips. */
void
umi_speaker_shutdown(void)
{
	if (!output_ready) return;
	umi_speaker_stop();
	if (!reset_asserted) {
		wr(GPIO_IO(CS35L41_RESET), 0);
		__asm__ volatile("dmb oshst" ::: "memory");
		spin_us(2000);
	}
	wr(GPIO_IO(CS35L41_RESET), reset_io & 2);
	wr(GPIO_CFG(CS35L41_RESET), reset_cfg);
	output_ready = false;
	reset_asserted = false;
	say("umi-audio: shared reset and I2C pins restored\n");
}

bool
umi_speaker_start(void)
{
	if (!output_ready || reset_asserted) return false;
	if (output_on) return umi_speaker_healthy();
	for (unsigned i = 0; i < 2; i++) {
		uint8_t a = i ? CS35L41_RCV_ADDR : CS35L41_SPK_ADDR;
		/* Keep the analog mute asserted while power comes up. Firmware and
		 * calibration are already running; the host owns GLOBAL_EN. */
		if (!cs35l41_update(a, 0x2024, 0x10, 0x10) ||
		    !cs35l41_write(a, 0x6000, 0x2004) ||
		    !cs35l41_write(a, 0x4c00, 0x32) || /* DAC from protection DSP */
		    !cs35l41_update(a, 0x6c04, 0x3e0, 18u << 5) ||
		    !cs35l41_update(a, 0x201c, 0x100010, 0x100010) ||
		    !cs35l41_write(a, 0x10010, 0xffffffff) ||
		    !cs35l41_write(a, 0x40, 0x55) || !cs35l41_write(a, 0x40, 0xaa) ||
		    !cs35l41_write(a, 0x2084, 0x002f1aa0) ||
		    !cs35l41_write(a, 0x40, 0xcc) || !cs35l41_write(a, 0x40, 0x33) ||
		    !cs35l41_update(a, 0x2014, 1, 1)) goto fail;
		wait_ms(2);
		if (!cs35l41_mailbox(a, 2, 0)) goto fail;
	}
	if (!umi_speaker_healthy()) goto fail;
	volume_attenuation = 320;
	for (unsigned i = 0; i < 2; i++) {
		uint8_t a = i ? CS35L41_RCV_ADDR : CS35L41_SPK_ADDR;
		/* Fixed initial test ceiling: -40 dB digital, 4 ms soft ramp. */
		if (!cs35l41_update(a, 0x6000, 0x3fff, cs35l41_volume_register(320)) ||
		    !cs35l41_update(a, 0x2024, 0x10, 0)) goto fail;
	}
	output_on = true;
	say("umi-audio: both protected outputs started at fixed -40 dB digital attenuation\n");
	return true;
fail:
	umi_speaker_quiesce();
	return false;
}

/* CS35L41 digital volume is centered at 0 dB in code 2048, in 1/8 dB
 * steps. The kernel's sound_below and the iOS slider are both attenuation;
 * keep the digital stage at or below unity and ramp in 6 dB steps. */
bool
umi_speaker_volume(uint32_t below, uint32_t step_ms)
{
	uint32_t target_attenuation = below > CS35L41_MAX_ATTENUATION ? CS35L41_MAX_ATTENUATION : below;
	if (target_attenuation == 0) target_attenuation = 1;

	if (!output_ready || !output_on || reset_asserted) return false;
	for (;;) {
		uint32_t next = volume_attenuation;
		if (next > target_attenuation) {
			next = next - target_attenuation > 48 ? next - 48 : target_attenuation;
		} else if (next < target_attenuation) {
			next = target_attenuation - next > 48 ? next + 48 : target_attenuation;
		} else {
			break;
		}
		for (unsigned i = 0; i < 2; i++) {
			uint8_t a = i ? CS35L41_RCV_ADDR : CS35L41_SPK_ADDR;
			if (!cs35l41_update(a, 0x6000, 0x3fff, cs35l41_volume_register(next))) {
				umi_speaker_quiesce();
				return false;
			}
		}
		volume_attenuation = next;
		if (step_ms) wait_ms(step_ms);
		if (step_ms >= 10 && !umi_speaker_healthy()) return false;
	}
	if (!umi_speaker_healthy()) return false;
	say("umi-audio: digital volume at -%u.%03u dB (under unity gain)\n",
	    target_attenuation / 8, target_attenuation % 8 * 125);
	return true;
}

static bool
umi_speaker_begin(bool keep)
{
	static bool args;

	if (!args) {
		uint32_t fix = 1;

		args = true;
		if (PE_parse_boot_argn("sound_i2c_fix", &fix, sizeof(fix)) && fix == 0) {
			i2c_careful = false;
			say("umi-audio: sound_i2c_fix=0: the bus's timing as it was before the careful one\n");
		}
	}
	if (setup_abort) return false;
	if (tlmm == 0) tlmm = ml_io_map(TLMM_NORTH_PHYS, TLMM_SIZE);
	if (tlmm == 0) return false;
	chunks_again = 0;
	uint32_t cfg = rd(GPIO_CFG(CS35L41_RESET)), io = rd(GPIO_IO(CS35L41_RESET));
	runtime_preparing = keep;
	wr(GPIO_IO(CS35L41_RESET), 0);
	wr(GPIO_CFG(CS35L41_RESET), CFG_OUTPUT);
	spin_us(2000);
	wr(GPIO_IO(CS35L41_RESET), 2);
	wait_ms(10);
	bool ok = true;
	for (unsigned i = 0; i < 2; i++) {
		uint8_t a = i ? CS35L41_RCV_ADDR : CS35L41_SPK_ADDR;
		uint32_t id, rev;
		if (!cs35l41_read(a, 0, &id) || id != CS35L41_CHIP_ID ||
		    !cs35l41_read(a, 4, &rev) || rev != 0xb2 ||
		    (keep && !cs35l41_board_setup(a)) || !cs35l41_preload(a) || !cs35l41_dsp_boot(a)) {
			say("umi-audio: amp %#x HALO startup test failed; outputs kept disabled\n", a);
			ok = false;
			break;
		}
	}
	if (chunks_again != 0) {
		say("umi-audio: %u chunks of DSP memory were written again: they had not read back as written\n",
		    chunks_again);
	}
	if (keep && ok) {
		static bool saved;
		uint32_t fault_s = 0;

		/* (the pins as they were before the first: a set-up again after a fault finds them holding the reset) */
		if (!saved) {
			saved = true;
			reset_cfg = cfg;
			reset_io = io;
			if (PE_parse_boot_argn("sound_test_fault", &fault_s, sizeof(fault_s)) && fault_s != 0) {
				uint64_t interval;

				nanoseconds_to_absolutetime((uint64_t)fault_s * NSEC_PER_SEC, &interval);
				test_fault_at = mach_absolute_time() + interval;
				say("umi-audio: sound_test_fault: a health look fails in %u s\n", fault_s);
			}
		}
		output_on = false;
		reset_asserted = false;
		output_ready = true;
		return true;
	}
	wr(GPIO_IO(CS35L41_RESET), 0);
	spin_us(2000);
	wr(GPIO_IO(CS35L41_RESET), io & 2);
	wr(GPIO_CFG(CS35L41_RESET), cfg);
	say("umi-audio: HALO execution/mailbox test %s; both chips reset, output stages never enabled\n", ok ? "passed" : "failed");
	return ok;
}

bool umi_speaker_dsp_test(void) { return umi_speaker_begin(false); }
bool umi_speaker_prepare(void) { return umi_speaker_begin(true); }

/* The sound is being taken down: a set-up on the way gives up at its next chunk, and none begins. */
void
umi_speaker_abort(void)
{
	setup_abort = true;
}

/*
 * boot-arg sound_i2c_test=N: the chip's ID read N times from each amplifier, and what came back counted -- the bus's
 * timing tried (with sound_i2c_fix=0 the old one). A misframed read of it writes into a register that cannot be
 * written, so the test does no harm.
 */
void
umi_speaker_i2c_test(uint32_t reads)
{
	if (!output_ready || reset_asserted || output_on) return;
	for (unsigned i = 0; i < 2; i++) {
		uint8_t a = i ? CS35L41_RCV_ADDR : CS35L41_SPK_ADDR;
		uint32_t wrong = 0, unanswered = 0, ones = 0, last_wrong = 0;
		uint64_t began = mach_absolute_time(), took;

		for (uint32_t n = 0; n < reads; n++) {
			uint32_t id = 0;

			if (!cs35l41_read(a, CS35L41_DEVID, &id)) {
				unanswered++;
			} else if (id != CS35L41_CHIP_ID) {
				wrong++;
				ones += id == 0xffffffffu;
				last_wrong = id;
			}
		}
		absolutetime_to_nanoseconds(mach_absolute_time() - began, &took);
		say("umi-audio: sound_i2c_test: amp %#x, %u reads of the chip ID in %llu ms (%s timing): %u wrong (%u all ones, "
		    "the last %#x), %u not answered\n", a, reads, took / 1000000, i2c_careful ? "the careful" : "the old",
		    wrong, ones, last_wrong, unanswered);
	}
}

bool umi_speaker_calibrated(void) { return output_ready && unit_calibrated[0] && unit_calibrated[1]; }

static void
amp_probe_thread(__unused void *parameter, __unused wait_result_t result)
{
	static const struct { uint8_t address; const char *name; } amps[] = {
		{ CS35L41_SPK_ADDR, "speaker amp" },
		{ CS35L41_RCV_ADDR, "receiver amp" },
	};
	uint32_t devid, revid;

	say("umi-audio: probe stage %u starting; mapping TLMM NORTH at %#llx\n", amp_probe_level,
	    (uint64_t)TLMM_NORTH_PHYS);
	if (tlmm == 0) {
		tlmm = ml_io_map(TLMM_NORTH_PHYS, TLMM_SIZE);
	}
	if (tlmm == 0) {
		say("umi-audio: TLMM mapping failed\n");
		thread_terminate(current_thread());
		return;
	}
	static const unsigned pins[] = {
		CS35L41_IRQ_RCV, CS35L41_IRQ_SPK, CS35L41_RESET, CS35L41_I2C_SDA, CS35L41_I2C_SCL,
	};
	for (unsigned i = 0; i < sizeof(pins) / sizeof(pins[0]); i++) {
		unsigned pin = pins[i];
		say("umi-audio: GPIO%u cfg=%#x io=%#x\n", pin, rd(GPIO_CFG(pin)), rd(GPIO_IO(pin)));
	}
	if (amp_probe_level == 1) {
		say("umi-audio: passive GPIO read complete; no pins changed\n");
		thread_terminate(current_thread());
		return;
	}
	if (amp_probe_level == 2) {
		uint32_t before = rd(GPIO_CFG(CS35L41_I2C_SDA));
		say("umi-audio: harmless same-value GPIO119 config write, value=%#x\n", before);
		wr(GPIO_CFG(CS35L41_I2C_SDA), before);
		say("umi-audio: GPIO119 config readback=%#x\n", rd(GPIO_CFG(CS35L41_I2C_SDA)));
		say("umi-audio: same-value write check complete; no pin state changed\n");
		thread_terminate(current_thread());
		return;
	}
	if (amp_probe_level == 3) {
		bool idle = i2c_bus_take();
		bool sda = i2c_level(CS35L41_I2C_SDA), scl = i2c_level(CS35L41_I2C_SCL);
		if (idle) {
			say("umi-audio: SE3 lines released high (GPIO119=%u, GPIO120=%u); restoring pins\n", sda, scl);
			i2c_bus_give();
		} else {
			say("umi-audio: SE3 lines stayed low after release (GPIO119=%u, GPIO120=%u); pins restored\n", sda, scl);
		}
		say("umi-audio: pin-release check complete; no I2C transaction sent\n");
		thread_terminate(current_thread());
		return;
	}
	uint32_t rcfg = 0, rio = 0;
	if (amp_probe_level >= 4) {
		rcfg = rd(GPIO_CFG(CS35L41_RESET));
		rio = rd(GPIO_IO(CS35L41_RESET));
		say("umi-audio: pulsing shared CS35L41 reset GPIO%u low 2 ms, then high; saved cfg=%#x io=%#x\n",
		    CS35L41_RESET, rcfg, rio);
		wr(GPIO_IO(CS35L41_RESET), 0);
		wr(GPIO_CFG(CS35L41_RESET), CFG_OUTPUT);
		__asm__ volatile("dmb oshst" ::: "memory");
		spin_us(2000);
		wr(GPIO_IO(CS35L41_RESET), 2);
		__asm__ volatile("dmb oshst" ::: "memory");
		spin_us(10000);
		say("umi-audio: reset released; GPIO%u cfg=%#x io=%#x\n", CS35L41_RESET,
		    rd(GPIO_CFG(CS35L41_RESET)), rd(GPIO_IO(CS35L41_RESET)));
	}
	say("umi-audio: read-only CS35L41 ID probe on SE3; amplifier registers are not written\n");
	for (unsigned i = 0; i < sizeof(amps) / sizeof(amps[0]); i++) {
		if (!cs35l41_read(amps[i].address, CS35L41_DEVID, &devid)) {
			say("umi-audio: %s at 0x%02x did not acknowledge the ID read\n", amps[i].name, amps[i].address);
			continue;
		}
		if (!cs35l41_read(amps[i].address, CS35L41_REVID, &revid)) {
			say("umi-audio: %s at 0x%02x answered, but the revision read failed (ID %#x)\n",
			    amps[i].name, amps[i].address, devid);
			continue;
		}
		say("umi-audio: %s at 0x%02x: DEVID=%#x REVID=%#x%s\n", amps[i].name, amps[i].address,
		    devid, revid, devid == CS35L41_CHIP_ID ? " (CS35L41 confirmed)" : " (unexpected chip ID)");
	}
	if (amp_probe_level == 5) {
		for (unsigned i = 0; i < sizeof(amps) / sizeof(amps[0]); i++) {
			if (!cs35l41_read(amps[i].address, CS35L41_DEVID, &devid) || devid != CS35L41_CHIP_ID ||
			    !cs35l41_read(amps[i].address, CS35L41_REVID, &revid) || revid != 0xb2 ||
			    !cs35l41_preload(amps[i].address)) {
				say("umi-audio: amp %#x firmware staging failed; stopping before playback\n", amps[i].address);
				break;
			}
		}
		/* Clear staged DSP memory and leave reset state as found. */
		wr(GPIO_IO(CS35L41_RESET), 0);
		spin_us(2000);
	}
	say("umi-audio: probe complete; SE3 pins restored\n");
	if (amp_probe_level >= 4) {
		wr(GPIO_IO(CS35L41_RESET), rio & 2);
		wr(GPIO_CFG(CS35L41_RESET), rcfg);
		__asm__ volatile("dmb oshst" ::: "memory");
		say("umi-audio: reset pin restored to cfg=%#x io=%#x\n", rd(GPIO_CFG(CS35L41_RESET)),
		    rd(GPIO_IO(CS35L41_RESET)));
	}
	thread_terminate(current_thread());
}

/*
 * The CS35L41 amplifiers, started by umi_amp_probe=N (a read-only look) -- the part driver's
 * init is started from board/drivers.c only for boards whose board.dts lists "speaker-cs35l41".
 */
void
hakios_speaker_cs35l41_init(void)
{
	thread_t thread;
	uint32_t probe = 0;

	if (!hakios_board_has(HAKIOS_HAS_SPEAKER_CS35L41)) {
		return;
	}
	if (PE_parse_boot_argn("umi_amp_probe", &probe, sizeof(probe)) && probe >= 1 && probe <= 5) {
		amp_probe_level = probe;
		if (kernel_thread_start(amp_probe_thread, NULL, &thread) == KERN_SUCCESS) {
			thread_set_thread_name(thread, "speaker:umi_amp_probe_thread");
			thread_deallocate(thread);
		}
	}
}
