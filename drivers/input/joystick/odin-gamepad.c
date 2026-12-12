// SPDX-License-Identifier: GPL-2.0
/*
 * AYN Odin (sdm845) gamepad: 17 GPIO buttons and two sticks plus two analog
 * triggers on PMIC VADC channels, exposed under a moorechip-compatible sysfs
 * class for AynParts.
 */

#include <linux/atomic.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/gpio/consumer.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/kthread.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/sysfs.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#include <linux/qpnp/qpnp-adc.h>

#define DRV_NAME "odin-gamepad"

/*
 * Same identity in both layouts, so the input descriptor and everything
 * Android keys on it stays. The version keeps the key layout of a real
 * Xbox 360 pad from matching, the unique id makes the descriptor AynParts
 * expects.
 */
#define ODIN_INPUT_VENDOR	0x045e
#define ODIN_INPUT_PRODUCT	0x028e
#define ODIN_INPUT_VERSION	0x1234
#define ODIN_INPUT_UNIQ		"moorechip"

/* Newer than this kernel, AynParts maps rear buttons to them */
#ifndef KEY_ASSISTANT
#define KEY_ASSISTANT		0x247
#endif
#ifndef KEY_DO_NOT_DISTURB
#define KEY_DO_NOT_DISTURB	0x24f
#endif

#define ODIN_STICK_MAX		32767
#define ODIN_STICK_FUZZ		16
#define ODIN_TRIG_MAX		1023

/* Sampling period of the six VADC channels */
#define ODIN_ADC_PERIOD_US	4000
/* Samples ignored after (re)starting, while the VADC settles */
#define ODIN_ADC_WARMUP		8
/* Samples averaged to find the rest position of uncalibrated axes */
#define ODIN_CENTER_SAMPLES	32
/* Largest spread of those samples that still counts as rest */
#define ODIN_CENTER_MAX_SPREAD	20000

/*
 * Buttons are polled, a level has to be read twice in a row. Their direct
 * connect interrupts lose edges in the dual edge mode.
 */
#define ODIN_BTN_POLL_MS	4
#define ODIN_BTN_POLL_OFF_MS	200

/*
 * The calibration interface of AynParts works in raw units around zero.
 * Raw is the stick voltage in units of 500 µV from a fixed reference, and
 * goes down when the stick moves right or down, like moorechip sticks.
 */
#define ODIN_RAW_UNIT_UV	500
#define ODIN_RAW_REF_UV		900000
/* Calibration AynParts writes before the user calibrated anything */
#define ODIN_RAW_IDENTITY	1350

/* Half travel of an uncalibrated stick; real sticks reach 390-580 mV */
#define ODIN_DEFAULT_SPAN_UV	360000

/* Fixed point unit for normalized stick positions */
#define ODIN_ONE		4096

/*
 * Radial deadzone and outer saturation, percent of the stick travel. The
 * calibration preview of AynParts saturates over the outer 10% as well.
 */
#define ODIN_DEADZONE_PCT	8
#define ODIN_OUTER_PCT		90

/* min:max:center:deadzone of four stick axes and two triggers */
#define ODIN_CALIB_FIELDS	20

/* Trigger defaults: full press drops the voltage to below this fraction */
#define ODIN_TRIG_FULL_PCT	30
/*
 * The trigger calibration of AynParts works in mV, which drop when pressed,
 * and writes 0:1900 before the user calibrated anything.
 */
#define ODIN_TRIG_RAW_UNIT_UV	1000
#define ODIN_TRIG_RAW_IDENTITY	1900
/* Digital trigger threshold out of 255, released 10% of the travel lower */
#define ODIN_TRIG_THRESHOLD	127
#define ODIN_TRIG_THRESHOLD_MAX	255
#define ODIN_TRIG_HYSTERESIS	(ODIN_TRIG_MAX / 10)

enum odin_axis {
	ODIN_LX,
	ODIN_LY,
	ODIN_RX,
	ODIN_RY,
	ODIN_STICK_AXES,
	ODIN_L2 = ODIN_STICK_AXES,
	ODIN_R2,
	ODIN_CHANNELS,
};

static const char * const odin_axis_names[ODIN_CHANNELS] = {
	"LX", "LY", "RX", "RY", "L2", "R2",
};

/* PM8998 VADC channels of the Odin, in odin_axis order */
static const u32 odin_default_channels[ODIN_CHANNELS] = {
	VADC_AMUX1_GPIO + 2,	/* gpio10 */
	VADC_AMUX1_GPIO + 1,	/* gpio9 */
	VADC_AMUX1_GPIO + 4,	/* gpio12 */
	VADC_AMUX6_GPIO_DIV_3,	/* gpio21 */
	VADC_AMUX1_GPIO,	/* gpio8 */
	VADC_AMUX1_GPIO + 3,	/* gpio11 */
};

enum odin_trigger_mode {
	ODIN_TRIG_ANALOG,
	ODIN_TRIG_DIGITAL,
	ODIN_TRIG_BOTH,
};

/* Button roles; the order also defines the bit layout of `raw` */
enum odin_btn_role {
	ODIN_BTN_UP,
	ODIN_BTN_DOWN,
	ODIN_BTN_LEFT,
	ODIN_BTN_RIGHT,
	ODIN_BTN_X,
	ODIN_BTN_Y,
	ODIN_BTN_A,
	ODIN_BTN_B,
	ODIN_BTN_TL,
	ODIN_BTN_TR,
	ODIN_BTN_SELECT,
	ODIN_BTN_START,
	ODIN_BTN_THUMBL,
	ODIN_BTN_THUMBR,
	ODIN_BTN_HOME,
	ODIN_BTN_BACK,
	ODIN_BTN_M0,
	ODIN_BTN_M1,
	ODIN_BTN_COUNT,
};

static const struct {
	const char *of_name;
	u16 mask_bit;
} odin_btn_defs[ODIN_BTN_COUNT] = {
	[ODIN_BTN_UP]		= { "dpad-up",		BIT(0) },
	[ODIN_BTN_DOWN]		= { "dpad-down",	BIT(1) },
	[ODIN_BTN_LEFT]		= { "dpad-left",	BIT(2) },
	[ODIN_BTN_RIGHT]	= { "dpad-right",	BIT(3) },
	[ODIN_BTN_X]		= { "west-btn",		BIT(4) },
	[ODIN_BTN_Y]		= { "north-btn",	BIT(5) },
	[ODIN_BTN_A]		= { "south-btn",	BIT(6) },
	[ODIN_BTN_B]		= { "east-btn",		BIT(7) },
	[ODIN_BTN_TL]		= { "l1-btn",		BIT(8) },
	[ODIN_BTN_TR]		= { "r1-btn",		BIT(9) },
	[ODIN_BTN_SELECT]	= { "select-btn",	BIT(10) },
	[ODIN_BTN_START]	= { "start-btn",	BIT(11) },
	[ODIN_BTN_THUMBL]	= { "thumb-l-btn",	BIT(12) },
	[ODIN_BTN_THUMBR]	= { "thumb-r-btn",	BIT(13) },
	[ODIN_BTN_HOME]		= { "home-btn",		BIT(14) },
	[ODIN_BTN_BACK]		= { NULL,		BIT(15) },
	[ODIN_BTN_M0]		= { "rear-l-btn",	0 },
	[ODIN_BTN_M1]		= { "rear-r-btn",	0 },
};

/* moorechip "ignore" bits */
#define ODIN_IGN_L2		BIT(16)
#define ODIN_IGN_R2		BIT(17)
#define ODIN_IGN_LEFT_STICK	BIT(18)
#define ODIN_IGN_RIGHT_STICK	BIT(19)

struct odin_btn {
	struct gpio_desc *desc;
	bool pressed;
	bool last;
	u32 code;		/* reported while pressed, released with it */
};

/* Finds the voltage of an axis left at rest */
struct odin_rest {
	bool found;
	int value;
	s64 sum;
	int min, max, count;
};

/* Stick axis in µV; sign orients it so that right and down are positive */
struct odin_stick_axis {
	int sign;		/* +1 or -1, from the wiring */
	struct odin_rest center;
	int span_pos;		/* travel to the right / down */
	int span_neg;		/* travel to the left / up */
	bool calibrated;
};

struct odin_trigger {
	struct odin_rest rest;	/* voltage released */
	int full;		/* voltage fully pressed */
	bool calibrated;
	bool pressed;		/* digital state of the trigger */
	int btn_held;		/* rear buttons mapped to it */
};

struct odin_gamepad {
	struct device *dev;
	struct input_dev *input;
	struct qpnp_vadc_chip *vadc;
	u32 channels[ODIN_CHANNELS];
	struct task_struct *adc_task;
	struct mutex lock;	/* everything below and the input device */

	struct odin_btn btns[ODIN_BTN_COUNT];
	struct delayed_work btn_work;

	struct odin_stick_axis axis[ODIN_STICK_AXES];
	struct odin_trigger trig[2];
	int deadzone_pct;	/* radial inner deadzone */
	int outer_pct;		/* radial outer saturation */
	bool swap_left;

	bool layout_xbox;
	enum odin_trigger_mode trigger_mode;
	int trig_threshold;
	bool recovery_mode;
	u32 ignore_mask;
	u32 m0_code;
	u32 m1_code;

	/* Last samples for sysfs */
	int uv[ODIN_CHANNELS];
	int hist[ODIN_CHANNELS][3];
	int warmup;
	u16 keys;
	int out[ODIN_CHANNELS];

	/* Sampling statistics */
	u32 conv_us;
	u32 rate_hz;
	u32 read_errors;

	/* Calibration as written, for reading back */
	int calib[ODIN_CALIB_FIELDS];

	struct class *class;
	struct device *cdev;
};

static atomic_t odin_screen_on = ATOMIC_INIT(1);
static DECLARE_WAIT_QUEUE_HEAD(odin_wq);
static struct odin_gamepad *odin_instance;

/* The DSI panel driver calls these on unblank / blank */
int ayn_panel_power_on(void)
{
	struct odin_gamepad *odin = READ_ONCE(odin_instance);

	atomic_set(&odin_screen_on, 1);
	wake_up(&odin_wq);
	/* Leave the slow screen off polling at once */
	if (odin)
		mod_delayed_work(system_highpri_wq, &odin->btn_work, 0);
	return 0;
}
EXPORT_SYMBOL(ayn_panel_power_on);

int ayn_panel_power_off(void)
{
	atomic_set(&odin_screen_on, 0);
	return 0;
}
EXPORT_SYMBOL(ayn_panel_power_off);

/* Key codes */

static u32 odin_layout_code(struct odin_gamepad *odin, u32 code)
{
	if (code == BTN_SOUTH)
		return odin->layout_xbox ? BTN_EAST : BTN_SOUTH;
	if (code == BTN_EAST)
		return odin->layout_xbox ? BTN_SOUTH : BTN_EAST;
	return code;
}

static u32 odin_btn_code(struct odin_gamepad *odin, int role)
{
	static const u32 codes[ODIN_BTN_COUNT] = {
		[ODIN_BTN_UP]		= BTN_DPAD_UP,
		[ODIN_BTN_DOWN]		= BTN_DPAD_DOWN,
		[ODIN_BTN_LEFT]		= BTN_DPAD_LEFT,
		[ODIN_BTN_RIGHT]	= BTN_DPAD_RIGHT,
		[ODIN_BTN_X]		= BTN_WEST,
		[ODIN_BTN_Y]		= BTN_NORTH,
		[ODIN_BTN_A]		= BTN_SOUTH,
		[ODIN_BTN_B]		= BTN_EAST,
		[ODIN_BTN_TL]		= BTN_TL,
		[ODIN_BTN_TR]		= BTN_TR,
		[ODIN_BTN_SELECT]	= BTN_SELECT,
		[ODIN_BTN_START]	= BTN_START,
		[ODIN_BTN_THUMBL]	= BTN_THUMBL,
		[ODIN_BTN_THUMBR]	= BTN_THUMBR,
		[ODIN_BTN_HOME]		= KEY_HOME,
		[ODIN_BTN_BACK]		= KEY_BACK,
	};

	if (role == ODIN_BTN_M0)
		return odin->m0_code ? odin_layout_code(odin, odin->m0_code) : 0;
	if (role == ODIN_BTN_M1)
		return odin->m1_code ? odin_layout_code(odin, odin->m1_code) : 0;
	return odin_layout_code(odin, codes[role]);
}

/* Input device */

static bool odin_trig_analog(struct odin_gamepad *odin)
{
	return odin->trigger_mode != ODIN_TRIG_DIGITAL;
}

static bool odin_trig_digital(struct odin_gamepad *odin)
{
	return odin->trigger_mode != ODIN_TRIG_ANALOG;
}

static void odin_input_unregister(struct odin_gamepad *odin)
{
	if (odin->input) {
		input_unregister_device(odin->input);
		odin->input = NULL;
	}
}

static int odin_input_register(struct odin_gamepad *odin)
{
	static const u32 keys[] = {
		BTN_DPAD_UP, BTN_DPAD_DOWN, BTN_DPAD_LEFT, BTN_DPAD_RIGHT,
		BTN_NORTH, BTN_WEST, BTN_EAST, BTN_SOUTH, BTN_TL, BTN_TR,
		BTN_SELECT, BTN_START, BTN_THUMBL, BTN_THUMBR, KEY_HOME,
		KEY_BACK,
		/* Rear button functions */
		BTN_TL2, BTN_TR2, BTN_C, BTN_Z, BTN_MODE, KEY_ASSISTANT,
		KEY_APPSELECT, KEY_DO_NOT_DISTURB, KEY_BRIGHTNESSDOWN,
		KEY_BRIGHTNESSUP, KEY_VOLUMEDOWN, KEY_VOLUMEUP, KEY_SYSRQ,
		KEY_POWER,
	};
	struct input_dev *in;
	int i, ret;

	in = input_allocate_device();
	if (!in)
		return -ENOMEM;

	in->dev.parent = odin->dev;
	in->name = "moorechip";
	in->uniq = ODIN_INPUT_UNIQ;
	in->id.bustype = BUS_VIRTUAL;
	in->id.vendor = ODIN_INPUT_VENDOR;
	in->id.product = ODIN_INPUT_PRODUCT;
	in->id.version = ODIN_INPUT_VERSION;

	for (i = 0; i < ARRAY_SIZE(keys); i++)
		input_set_capability(in, EV_KEY, keys[i]);

	input_set_abs_params(in, ABS_X, -ODIN_STICK_MAX, ODIN_STICK_MAX,
			     ODIN_STICK_FUZZ, 0);
	input_set_abs_params(in, ABS_Y, -ODIN_STICK_MAX, ODIN_STICK_MAX,
			     ODIN_STICK_FUZZ, 0);
	input_set_abs_params(in, ABS_RX, -ODIN_STICK_MAX, ODIN_STICK_MAX,
			     ODIN_STICK_FUZZ, 0);
	input_set_abs_params(in, ABS_RY, -ODIN_STICK_MAX, ODIN_STICK_MAX,
			     ODIN_STICK_FUZZ, 0);
	if (odin_trig_analog(odin)) {
		input_set_abs_params(in, ABS_Z, 0, ODIN_TRIG_MAX, 0, 0);
		input_set_abs_params(in, ABS_RZ, 0, ODIN_TRIG_MAX, 0, 0);
	}

	ret = input_register_device(in);
	if (ret) {
		input_free_device(in);
		return ret;
	}
	odin->input = in;
	return 0;
}

/* Held buttons are reported again to the new device by the next poll */
static int odin_input_recreate(struct odin_gamepad *odin)
{
	int i;

	odin_input_unregister(odin);
	for (i = 0; i < ODIN_BTN_COUNT; i++) {
		odin->btns[i].pressed = false;
		odin->btns[i].code = 0;
	}
	for (i = 0; i < 2; i++) {
		odin->trig[i].pressed = false;
		odin->trig[i].btn_held = 0;
	}
	return odin_input_register(odin);
}

/* BTN_TL2 / BTN_TR2 come from the trigger and from rear buttons mapped to it */
static void odin_report_trig_key(struct odin_gamepad *odin, int idx)
{
	struct odin_trigger *t = &odin->trig[idx];

	input_report_key(odin->input, idx ? BTN_TR2 : BTN_TL2,
			 t->pressed || t->btn_held);
}

/* Buttons */

static bool odin_btn_ignored(struct odin_gamepad *odin, int role)
{
	u32 ignore = READ_ONCE(odin->ignore_mask);
	u16 bit = odin_btn_defs[role].mask_bit;

	/* The rear buttons have no bit and go with all the others */
	return bit ? ignore & bit : (ignore & 0xffff) == 0xffff;
}

static void odin_btn_work(struct work_struct *work)
{
	struct odin_gamepad *odin =
		container_of(to_delayed_work(work), struct odin_gamepad, btn_work);
	bool any = false;
	int i;

	mutex_lock(&odin->lock);
	for (i = 0; i < ODIN_BTN_COUNT; i++) {
		struct odin_btn *b = &odin->btns[i];
		bool pressed;
		int val;
		u32 code;

		if (!b->desc)
			continue;
		val = gpiod_get_value_cansleep(b->desc);
		if (val < 0)
			continue;
		pressed = !!val;
		if (pressed != b->last) {
			b->last = pressed;
			continue;
		}
		if (pressed == b->pressed)
			continue;

		b->pressed = pressed;
		if (odin_btn_defs[i].mask_bit) {
			if (pressed)
				odin->keys |= odin_btn_defs[i].mask_bit;
			else
				odin->keys &= ~odin_btn_defs[i].mask_bit;
		}

		/* A remap while held must not leave the old key pressed */
		if (pressed)
			b->code = odin_btn_ignored(odin, i) ?
				  0 : odin_btn_code(odin, i);
		code = b->code;
		if (!pressed)
			b->code = 0;
		if (!code || !odin->input)
			continue;

		if (code == BTN_TL2 || code == BTN_TR2) {
			int idx = code == BTN_TR2;

			odin->trig[idx].btn_held += pressed ? 1 : -1;
			odin_report_trig_key(odin, idx);
		} else {
			input_report_key(odin->input, code, pressed);
		}
		any = true;
	}
	if (any)
		input_sync(odin->input);
	mutex_unlock(&odin->lock);

	queue_delayed_work(system_highpri_wq, &odin->btn_work,
			   msecs_to_jiffies(atomic_read(&odin_screen_on) ?
					    ODIN_BTN_POLL_MS :
					    ODIN_BTN_POLL_OFF_MS));
}

/* Sticks */

static int odin_median3(const int *v)
{
	int a = v[0], b = v[1], c = v[2];

	if (a > b)
		swap(a, b);
	if (b > c)
		swap(b, c);
	return max(a, b);
}

static int odin_raw_to_uv(const struct odin_stick_axis *ax, int raw)
{
	/* raw goes down to the right / down, the oriented voltage goes up */
	return ODIN_RAW_REF_UV - ax->sign * raw * ODIN_RAW_UNIT_UV;
}

static int odin_uv_to_raw(const struct odin_stick_axis *ax, int uv)
{
	return ax->sign * (ODIN_RAW_REF_UV - uv) / ODIN_RAW_UNIT_UV;
}

static void odin_rest_reset(struct odin_rest *r)
{
	r->found = false;
	r->count = 0;
}

static void odin_rest_set(struct odin_rest *r, int uv)
{
	r->value = uv;
	r->found = true;
}

/* Returns true once the axis was steady for ODIN_CENTER_SAMPLES samples */
static bool odin_rest_find(struct odin_rest *r, int uv)
{
	if (r->found)
		return true;

	if (!r->count) {
		r->min = r->max = uv;
		r->sum = 0;
	}
	r->sum += uv;
	r->min = min(r->min, uv);
	r->max = max(r->max, uv);

	if (++r->count < ODIN_CENTER_SAMPLES)
		return false;

	r->count = 0;
	if (r->max - r->min > ODIN_CENTER_MAX_SPREAD)
		return false;
	odin_rest_set(r, div_s64(r->sum, ODIN_CENTER_SAMPLES));
	return true;
}

/* Position in ODIN_ONE units, right / down positive, unclamped */
static int odin_axis_pos(const struct odin_stick_axis *ax, int uv)
{
	int d = ax->sign * (uv - ax->center.value);
	int span = d >= 0 ? ax->span_pos : ax->span_neg;

	if (span <= 0)
		return 0;
	return clamp(d * (s64)ODIN_ONE / span, -2LL * ODIN_ONE, 2LL * ODIN_ONE);
}

/*
 * Circular gate with a radial inner deadzone: below the deadzone the stick
 * reports center, past it the magnitude is rescaled so motion starts from
 * zero without a jump, and it saturates at the outer edge.
 */
static void odin_stick_output(struct odin_gamepad *odin, int px, int py,
			      int *ox, int *oy)
{
	int dz = odin->deadzone_pct * ODIN_ONE / 100;
	int outer = odin->outer_pct * ODIN_ONE / 100;
	int m = int_sqrt((s64)px * px + (s64)py * py);
	int r;

	if (m <= dz || outer <= dz) {
		*ox = *oy = 0;
		return;
	}

	r = min(m, outer);
	/* new magnitude in ODIN_ONE units */
	r = (r - dz) * ODIN_ONE / (outer - dz);

	*ox = clamp_t(s64, (s64)px * r / m * ODIN_STICK_MAX / ODIN_ONE,
		      -ODIN_STICK_MAX, ODIN_STICK_MAX);
	*oy = clamp_t(s64, (s64)py * r / m * ODIN_STICK_MAX / ODIN_ONE,
		      -ODIN_STICK_MAX, ODIN_STICK_MAX);
}

/* Triggers */

static int odin_trigger_output(struct odin_trigger *t, int uv)
{
	int travel, pos;

	if (!t->calibrated) {
		/*
		 * The voltage only drops when pressed, so a trigger held
		 * while the rest was measured shows up as a rise later.
		 */
		if (t->rest.found && uv > t->rest.value + ODIN_CENTER_MAX_SPREAD)
			odin_rest_reset(&t->rest);
		if (!t->rest.found) {
			if (!odin_rest_find(&t->rest, uv))
				return 0;
			t->full = t->rest.value * ODIN_TRIG_FULL_PCT / 100;
		}
		/* It may press deeper than assumed */
		t->full = min(t->full, uv);
	}

	travel = t->rest.value - t->full;
	if (travel <= 0)
		return 0;
	pos = (t->rest.value - uv) * (s64)ODIN_TRIG_MAX / travel;
	/* the first 5% of travel is slack */
	pos = (pos - ODIN_TRIG_MAX / 20) * 20 / 19;
	return clamp(pos, 0, ODIN_TRIG_MAX);
}

static void odin_report_trigger(struct odin_gamepad *odin, int idx, int out)
{
	struct odin_trigger *t = &odin->trig[idx];
	u32 ignore = idx ? ODIN_IGN_R2 : ODIN_IGN_L2;

	if (READ_ONCE(odin->ignore_mask) & ignore)
		out = 0;

	if (odin_trig_analog(odin))
		input_report_abs(odin->input, idx ? ABS_RZ : ABS_Z, out);

	if (odin_trig_digital(odin)) {
		int press = odin->trig_threshold * ODIN_TRIG_MAX /
			    ODIN_TRIG_THRESHOLD_MAX;

		if (!t->pressed && out >= max(press, 1))
			t->pressed = true;
		else if (t->pressed &&
			 out <= max(press - ODIN_TRIG_HYSTERESIS, 0))
			t->pressed = false;
		odin_report_trig_key(odin, idx);
	}
}

/* Sampling */

static void odin_process(struct odin_gamepad *odin)
{
	u32 ignore = READ_ONCE(odin->ignore_mask);
	int pos[ODIN_STICK_AXES];
	int i, lx, ly;

	for (i = 0; i < ODIN_STICK_AXES; i++) {
		struct odin_stick_axis *ax = &odin->axis[i];

		pos[i] = odin_rest_find(&ax->center, odin->uv[i]) ?
			 odin_axis_pos(ax, odin->uv[i]) : 0;
	}

	lx = ODIN_LX;
	ly = ODIN_LY;
	if (odin->swap_left)
		swap(lx, ly);

	odin_stick_output(odin, pos[lx], pos[ly],
			  &odin->out[ODIN_LX], &odin->out[ODIN_LY]);
	odin_stick_output(odin, pos[ODIN_RX], pos[ODIN_RY],
			  &odin->out[ODIN_RX], &odin->out[ODIN_RY]);
	odin->out[ODIN_L2] = odin_trigger_output(&odin->trig[0], odin->uv[ODIN_L2]);
	odin->out[ODIN_R2] = odin_trigger_output(&odin->trig[1], odin->uv[ODIN_R2]);

	if (ignore & ODIN_IGN_LEFT_STICK)
		odin->out[ODIN_LX] = odin->out[ODIN_LY] = 0;
	if (ignore & ODIN_IGN_RIGHT_STICK)
		odin->out[ODIN_RX] = odin->out[ODIN_RY] = 0;

	if (!odin->input)
		return;

	input_report_abs(odin->input, ABS_X, odin->out[ODIN_LX]);
	input_report_abs(odin->input, ABS_Y, odin->out[ODIN_LY]);
	input_report_abs(odin->input, ABS_RX, odin->out[ODIN_RX]);
	input_report_abs(odin->input, ABS_RY, odin->out[ODIN_RY]);
	odin_report_trigger(odin, 0, odin->out[ODIN_L2]);
	odin_report_trigger(odin, 1, odin->out[ODIN_R2]);
	input_sync(odin->input);
}

static bool odin_sampling_allowed(struct odin_gamepad *odin)
{
	return atomic_read(&odin_screen_on) && !READ_ONCE(odin->recovery_mode);
}

static int odin_adc_thread(void *arg)
{
	struct odin_gamepad *odin = arg;
	ktime_t window = ktime_get();
	u32 samples = 0;

	while (!kthread_should_stop()) {
		struct qpnp_vadc_result res;
		int uv[ODIN_CHANNELS];
		ktime_t start;
		bool ok = true;
		int i;
		s64 took;

		if (!odin_sampling_allowed(odin)) {
			/* Let the VADC settle again once sampling resumes */
			odin->warmup = 0;
			wait_event_interruptible_timeout(odin_wq,
				odin_sampling_allowed(odin) || kthread_should_stop(),
				msecs_to_jiffies(1000));
			continue;
		}

		start = ktime_get();
		for (i = 0; i < ODIN_CHANNELS; i++) {
			if (qpnp_vadc_read(odin->vadc, odin->channels[i], &res)) {
				odin->read_errors++;
				ok = false;
				break;
			}
			uv[i] = res.physical;
		}
		took = ktime_us_delta(ktime_get(), start);

		if (ok) {
			mutex_lock(&odin->lock);
			odin->conv_us = took;
			for (i = 0; i < ODIN_CHANNELS; i++) {
				int *h = odin->hist[i];

				if (odin->warmup < 3) {
					h[0] = h[1] = h[2] = uv[i];
				} else {
					h[0] = h[1];
					h[1] = h[2];
					h[2] = uv[i];
				}
				odin->uv[i] = odin_median3(h);
			}
			if (odin->warmup < ODIN_ADC_WARMUP)
				odin->warmup++;
			else
				odin_process(odin);
			mutex_unlock(&odin->lock);
			samples++;
		}

		if (ktime_us_delta(ktime_get(), window) >= USEC_PER_SEC) {
			odin->rate_hz = samples;
			samples = 0;
			window = ktime_get();
		}

		if (took < ODIN_ADC_PERIOD_US)
			usleep_range(ODIN_ADC_PERIOD_US - took,
				     ODIN_ADC_PERIOD_US - took + 200);
		else
			usleep_range(500, 700);
	}
	return 0;
}

/* Calibration */

static void odin_reset_stick(struct odin_stick_axis *ax)
{
	ax->calibrated = false;
	odin_rest_reset(&ax->center);
	ax->span_pos = ODIN_DEFAULT_SPAN_UV;
	ax->span_neg = ODIN_DEFAULT_SPAN_UV;
}

static void odin_reset_trigger(struct odin_trigger *t)
{
	t->calibrated = false;
	odin_rest_reset(&t->rest);
}

/* min:max:center:deadzone of one axis, in raw units */
static void odin_apply_axis_calib(struct odin_stick_axis *ax, const int *v,
				  int *deadzone_pct)
{
	int lo = v[0], hi = v[1], center = v[2], dz = v[3];

	if (lo == -ODIN_RAW_IDENTITY && hi == ODIN_RAW_IDENTITY && !center) {
		/* Keep a rest position that was already found */
		if (ax->calibrated)
			odin_reset_stick(ax);
		return;
	}
	if (lo >= center || hi <= center)
		return;

	odin_rest_set(&ax->center, odin_raw_to_uv(ax, center));
	/* raw goes down to the right / down */
	ax->span_pos = (center - lo) * ODIN_RAW_UNIT_UV;
	ax->span_neg = (hi - center) * ODIN_RAW_UNIT_UV;
	ax->calibrated = true;

	if (dz > 0) {
		int pct = dz * 100 / max(min(center - lo, hi - center), 1);

		*deadzone_pct = max(*deadzone_pct, clamp(pct, 2, 30));
	}
}

/* min:max of one trigger in mV, max is released */
static void odin_apply_trigger_calib(struct odin_trigger *t, const int *v)
{
	int lo = v[0], hi = v[1];

	if (lo < 0 || lo >= hi ||
	    (!lo && hi == ODIN_TRIG_RAW_IDENTITY)) {
		if (t->calibrated)
			odin_reset_trigger(t);
		return;
	}

	odin_rest_set(&t->rest, hi * ODIN_TRIG_RAW_UNIT_UV);
	t->full = lo * ODIN_TRIG_RAW_UNIT_UV;
	t->calibrated = true;
}

static ssize_t calibration_store(struct device *dev,
				 struct device_attribute *attr,
				 const char *buf, size_t count)
{
	struct odin_gamepad *odin = dev_get_drvdata(dev);
	int vals[ODIN_CALIB_FIELDS], dz = 0, i;
	char *copy, *next, *tok;

	copy = kstrdup(buf, GFP_KERNEL);
	if (!copy)
		return -ENOMEM;
	next = strim(copy);
	for (i = 0; i < ODIN_CALIB_FIELDS; i++) {
		tok = strsep(&next, ":");
		if (!tok || kstrtoint(tok, 10, &vals[i])) {
			kfree(copy);
			return -EINVAL;
		}
	}
	kfree(copy);

	mutex_lock(&odin->lock);
	memcpy(odin->calib, vals, sizeof(vals));
	for (i = 0; i < ODIN_STICK_AXES; i++)
		odin_apply_axis_calib(&odin->axis[i], &vals[i * 4], &dz);
	odin->deadzone_pct = dz ?: ODIN_DEADZONE_PCT;
	for (i = 0; i < 2; i++)
		odin_apply_trigger_calib(&odin->trig[i],
					 &vals[ODIN_STICK_AXES * 4 + i * 2]);
	mutex_unlock(&odin->lock);
	return count;
}

static ssize_t calibration_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	struct odin_gamepad *odin = dev_get_drvdata(dev);
	ssize_t ret = 0;
	int i;

	mutex_lock(&odin->lock);
	for (i = 0; i < ODIN_CALIB_FIELDS; i++)
		ret += scnprintf(buf + ret, PAGE_SIZE - ret, i ? ":%d" : "%d",
				 odin->calib[i]);
	mutex_unlock(&odin->lock);
	return ret;
}
static DEVICE_ATTR_RW(calibration);

/* Uncalibrated position for calibration: keys:lx:ly:rx:ry:l2:r2, l2/r2 in mV */
static ssize_t raw_show(struct device *dev, struct device_attribute *attr,
			char *buf)
{
	struct odin_gamepad *odin = dev_get_drvdata(dev);
	int raw[ODIN_STICK_AXES], i;
	ssize_t ret;

	mutex_lock(&odin->lock);
	for (i = 0; i < ODIN_STICK_AXES; i++)
		raw[i] = odin_uv_to_raw(&odin->axis[i], odin->uv[i]);
	ret = scnprintf(buf, PAGE_SIZE, "%04x:%d:%d:%d:%d:%d:%d", odin->keys,
			raw[ODIN_LX], raw[ODIN_LY], raw[ODIN_RX], raw[ODIN_RY],
			odin->uv[ODIN_L2] / ODIN_TRIG_RAW_UNIT_UV,
			odin->uv[ODIN_R2] / ODIN_TRIG_RAW_UNIT_UV);
	mutex_unlock(&odin->lock);
	return ret;
}
static DEVICE_ATTR_RO(raw);

static ssize_t stickdbg_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	struct odin_gamepad *odin = dev_get_drvdata(dev);
	static const int order[] = { ODIN_LY, ODIN_LX, ODIN_RY, ODIN_RX };
	ssize_t ret = 0;
	int i;

	mutex_lock(&odin->lock);
	for (i = 0; i < ARRAY_SIZE(order); i++) {
		struct odin_stick_axis *ax = &odin->axis[order[i]];

		ret += scnprintf(buf + ret, PAGE_SIZE - ret,
				 "%s uv=%d c=%d +%d -%d out=%d%s\n",
				 odin_axis_names[order[i]], odin->uv[order[i]],
				 ax->center.value, ax->span_pos, ax->span_neg,
				 odin->out[order[i]],
				 ax->center.found ?
				 (ax->calibrated ? "" : " (auto)") : " (uncentered)");
	}
	for (i = 0; i < 2; i++)
		ret += scnprintf(buf + ret, PAGE_SIZE - ret,
				 "%s uv=%d rest=%d full=%d out=%d%s\n",
				 odin_axis_names[ODIN_L2 + i], odin->uv[ODIN_L2 + i],
				 odin->trig[i].rest.value, odin->trig[i].full,
				 odin->out[ODIN_L2 + i],
				 odin->trig[i].calibrated ? "" : " (auto)");
	mutex_unlock(&odin->lock);
	return ret;
}
static DEVICE_ATTR_RO(stickdbg);

static ssize_t stats_show(struct device *dev, struct device_attribute *attr,
			  char *buf)
{
	struct odin_gamepad *odin = dev_get_drvdata(dev);

	return scnprintf(buf, PAGE_SIZE, "rate_hz=%u conv_us=%u errors=%u\n",
			 odin->rate_hz, odin->conv_us, odin->read_errors);
}
static DEVICE_ATTR_RO(stats);

/* Lets AynParts offer the trigger calibration */
static ssize_t triggers_type_show(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "analog");
}
static DEVICE_ATTR_RO(triggers_type);

/* Press of a digital trigger, 0..255 */
static ssize_t digital_trigger_threshold_store(struct device *dev,
					       struct device_attribute *attr,
					       const char *buf, size_t count)
{
	struct odin_gamepad *odin = dev_get_drvdata(dev);
	int v;

	if (kstrtoint(buf, 10, &v) || v < 0 || v > ODIN_TRIG_THRESHOLD_MAX)
		return -EINVAL;

	mutex_lock(&odin->lock);
	odin->trig_threshold = v;
	mutex_unlock(&odin->lock);
	return count;
}

static ssize_t digital_trigger_threshold_show(struct device *dev,
					      struct device_attribute *attr,
					      char *buf)
{
	struct odin_gamepad *odin = dev_get_drvdata(dev);

	return scnprintf(buf, PAGE_SIZE, "%d", odin->trig_threshold);
}
static DEVICE_ATTR_RW(digital_trigger_threshold);

/* deadzone_pct:outer_pct */
static ssize_t stick_tuning_store(struct device *dev,
				  struct device_attribute *attr,
				  const char *buf, size_t count)
{
	struct odin_gamepad *odin = dev_get_drvdata(dev);
	int dz, outer;

	if (sscanf(buf, "%d:%d", &dz, &outer) != 2 || dz < 0 || dz > 50 ||
	    outer < 50 || outer > 100 || dz >= outer)
		return -EINVAL;

	mutex_lock(&odin->lock);
	odin->deadzone_pct = dz;
	odin->outer_pct = outer;
	mutex_unlock(&odin->lock);
	return count;
}

static ssize_t stick_tuning_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct odin_gamepad *odin = dev_get_drvdata(dev);

	return scnprintf(buf, PAGE_SIZE, "%d:%d", odin->deadzone_pct,
			 odin->outer_pct);
}
static DEVICE_ATTR_RW(stick_tuning);

static ssize_t layout_store(struct device *dev, struct device_attribute *attr,
			    const char *buf, size_t count)
{
	struct odin_gamepad *odin = dev_get_drvdata(dev);
	bool xbox;
	int ret = 0;

	if (sysfs_streq(buf, "xbox"))
		xbox = true;
	else if (sysfs_streq(buf, "nintendo"))
		xbox = false;
	else
		return -EINVAL;

	mutex_lock(&odin->lock);
	if (odin->layout_xbox != xbox) {
		odin->layout_xbox = xbox;
		ret = odin_input_recreate(odin);
	}
	mutex_unlock(&odin->lock);
	return ret ?: count;
}

static ssize_t layout_show(struct device *dev, struct device_attribute *attr,
			   char *buf)
{
	struct odin_gamepad *odin = dev_get_drvdata(dev);

	return scnprintf(buf, PAGE_SIZE, "%s",
			 odin->layout_xbox ? "xbox" : "nintendo");
}
static DEVICE_ATTR_RW(layout);

static ssize_t triggers_store(struct device *dev, struct device_attribute *attr,
			      const char *buf, size_t count)
{
	struct odin_gamepad *odin = dev_get_drvdata(dev);
	enum odin_trigger_mode mode;
	int ret = 0;

	if (sysfs_streq(buf, "analog"))
		mode = ODIN_TRIG_ANALOG;
	else if (sysfs_streq(buf, "digital"))
		mode = ODIN_TRIG_DIGITAL;
	else if (sysfs_streq(buf, "both"))
		mode = ODIN_TRIG_BOTH;
	else
		return -EINVAL;

	mutex_lock(&odin->lock);
	if (odin->trigger_mode != mode) {
		odin->trigger_mode = mode;
		ret = odin_input_recreate(odin);
	}
	mutex_unlock(&odin->lock);
	return ret ?: count;
}

static ssize_t triggers_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	static const char * const names[] = { "analog", "digital", "both" };
	struct odin_gamepad *odin = dev_get_drvdata(dev);

	return scnprintf(buf, PAGE_SIZE, "%s", names[odin->trigger_mode]);
}
static DEVICE_ATTR_RW(triggers);

static ssize_t ignore_mask_store(struct device *dev,
				 struct device_attribute *attr,
				 const char *buf, size_t count)
{
	struct odin_gamepad *odin = dev_get_drvdata(dev);
	u32 v;

	if (kstrtou32(buf, 16, &v))
		return -EINVAL;
	WRITE_ONCE(odin->ignore_mask, v);
	return count;
}

static ssize_t ignore_mask_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	struct odin_gamepad *odin = dev_get_drvdata(dev);

	return scnprintf(buf, PAGE_SIZE, "%x", odin->ignore_mask);
}
static DEVICE_ATTR_RW(ignore_mask);

static ssize_t firmware_version_show(struct device *dev,
				     struct device_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "kernel-%s", DRV_NAME);
}
static DEVICE_ATTR_RO(firmware_version);

static const struct {
	const char *name;
	u32 code;
} odin_func_map[] = {
	{ "none",   0 },
	{ "home",   KEY_HOME },
	{ "select", BTN_SELECT },
	{ "start",  BTN_START },
	{ "back",   KEY_BACK },
	{ "a",      BTN_SOUTH },
	{ "b",      BTN_EAST },
	{ "x",      BTN_WEST },
	{ "y",      BTN_NORTH },
	{ "l1",     BTN_TL },
	{ "l2",     BTN_TL2 },
	{ "l3",     BTN_THUMBL },
	{ "r1",     BTN_TR },
	{ "r2",     BTN_TR2 },
	{ "r3",     BTN_THUMBR },
	{ "down",   BTN_DPAD_DOWN },
	{ "up",     BTN_DPAD_UP },
	{ "left",   BTN_DPAD_LEFT },
	{ "right",  BTN_DPAD_RIGHT },
	{ "c",      BTN_C },
	{ "z",      BTN_Z },
	{ "mode",   BTN_MODE },
	{ "assist", KEY_ASSISTANT },
	{ "app_switch", KEY_APPSELECT },
	{ "dnd",    KEY_DO_NOT_DISTURB },
	{ "brightness_down", KEY_BRIGHTNESSDOWN },
	{ "brightness_up", KEY_BRIGHTNESSUP },
	{ "volume_down", KEY_VOLUMEDOWN },
	{ "volume_up", KEY_VOLUMEUP },
	{ "screenshot", KEY_SYSRQ },
	{ "power",  KEY_POWER },
};

static ssize_t odin_func_store(struct odin_gamepad *odin, u32 *code,
			       const char *buf, size_t count)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(odin_func_map); i++) {
		if (sysfs_streq(buf, odin_func_map[i].name)) {
			mutex_lock(&odin->lock);
			*code = odin_func_map[i].code;
			mutex_unlock(&odin->lock);
			return count;
		}
	}
	return -EINVAL;
}

static ssize_t odin_func_show(char *buf, u32 code)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(odin_func_map); i++)
		if (odin_func_map[i].code == code)
			return scnprintf(buf, PAGE_SIZE, "%s",
					 odin_func_map[i].name);
	return scnprintf(buf, PAGE_SIZE, "none");
}

static ssize_t m0_function_store(struct device *dev,
				 struct device_attribute *attr,
				 const char *buf, size_t count)
{
	struct odin_gamepad *odin = dev_get_drvdata(dev);

	return odin_func_store(odin, &odin->m0_code, buf, count);
}

static ssize_t m0_function_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	struct odin_gamepad *odin = dev_get_drvdata(dev);

	return odin_func_show(buf, odin->m0_code);
}
static DEVICE_ATTR_RW(m0_function);

static ssize_t m1_function_store(struct device *dev,
				 struct device_attribute *attr,
				 const char *buf, size_t count)
{
	struct odin_gamepad *odin = dev_get_drvdata(dev);

	return odin_func_store(odin, &odin->m1_code, buf, count);
}

static ssize_t m1_function_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	struct odin_gamepad *odin = dev_get_drvdata(dev);

	return odin_func_show(buf, odin->m1_code);
}
static DEVICE_ATTR_RW(m1_function);

static ssize_t left_stick_axis_swap_store(struct device *dev,
					  struct device_attribute *attr,
					  const char *buf, size_t count)
{
	struct odin_gamepad *odin = dev_get_drvdata(dev);
	bool swap;

	if (kstrtobool(buf, &swap))
		return -EINVAL;
	mutex_lock(&odin->lock);
	odin->swap_left = swap;
	mutex_unlock(&odin->lock);
	return count;
}

static ssize_t left_stick_axis_swap_show(struct device *dev,
					 struct device_attribute *attr,
					 char *buf)
{
	struct odin_gamepad *odin = dev_get_drvdata(dev);

	return scnprintf(buf, PAGE_SIZE, "%d", odin->swap_left);
}
static DEVICE_ATTR_RW(left_stick_axis_swap);

/* Stops VADC sampling, so recovery keeps the ADC for itself */
static ssize_t recovery_mode_store(struct device *dev,
				   struct device_attribute *attr,
				   const char *buf, size_t count)
{
	struct odin_gamepad *odin = dev_get_drvdata(dev);
	bool v;

	if (kstrtobool(buf, &v))
		return -EINVAL;
	WRITE_ONCE(odin->recovery_mode, v);
	wake_up(&odin_wq);
	return count;
}

static ssize_t recovery_mode_show(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	struct odin_gamepad *odin = dev_get_drvdata(dev);

	return scnprintf(buf, PAGE_SIZE, "%d", odin->recovery_mode);
}
static DEVICE_ATTR_RW(recovery_mode);

static struct attribute *odin_class_attrs[] = {
	&dev_attr_calibration.attr,
	&dev_attr_raw.attr,
	&dev_attr_stickdbg.attr,
	&dev_attr_stats.attr,
	&dev_attr_triggers_type.attr,
	&dev_attr_digital_trigger_threshold.attr,
	&dev_attr_stick_tuning.attr,
	&dev_attr_layout.attr,
	&dev_attr_triggers.attr,
	&dev_attr_ignore_mask.attr,
	&dev_attr_firmware_version.attr,
	&dev_attr_m0_function.attr,
	&dev_attr_m1_function.attr,
	&dev_attr_left_stick_axis_swap.attr,
	&dev_attr_recovery_mode.attr,
	NULL,
};
ATTRIBUTE_GROUPS(odin_class);

/* Probe */

static void odin_setup_buttons(struct odin_gamepad *odin)
{
	int i;

	for (i = 0; i < ODIN_BTN_COUNT; i++) {
		struct gpio_desc *desc;

		if (!odin_btn_defs[i].of_name)
			continue;

		desc = devm_gpiod_get_optional(odin->dev,
					       odin_btn_defs[i].of_name, GPIOD_IN);
		if (IS_ERR_OR_NULL(desc)) {
			dev_warn(odin->dev, "no %s gpio\n",
				 odin_btn_defs[i].of_name);
			continue;
		}
		odin->btns[i].desc = desc;
	}
}

static void odin_parse_dt(struct odin_gamepad *odin)
{
	struct device_node *np = odin->dev->of_node;
	u32 invert[ODIN_STICK_AXES] = { 1, 0, 0, 0 };
	const char *layout;
	int i;

	memcpy(odin->channels, odin_default_channels, sizeof(odin->channels));
	of_property_read_u32_array(np, "ayn,adc-channels", odin->channels,
				   ODIN_CHANNELS);
	/*
	 * The voltage of the sticks drops to the right / down, except on the
	 * LX axis, which is wired the other way round.
	 */
	of_property_read_u32_array(np, "ayn,invert-axes", invert,
				   ODIN_STICK_AXES);

	for (i = 0; i < ODIN_STICK_AXES; i++) {
		odin->axis[i].sign = invert[i] ? 1 : -1;
		odin_reset_stick(&odin->axis[i]);
	}
	for (i = 0; i < 2; i++)
		odin_reset_trigger(&odin->trig[i]);

	odin->layout_xbox = true;
	if (!of_property_read_string(np, "ayn,default-layout", &layout) &&
	    !strcmp(layout, "nintendo"))
		odin->layout_xbox = false;
}

static void odin_init_calibration(struct odin_gamepad *odin)
{
	static const int identity[ODIN_CALIB_FIELDS] = {
		-ODIN_RAW_IDENTITY, ODIN_RAW_IDENTITY, 0, 30,
		-ODIN_RAW_IDENTITY, ODIN_RAW_IDENTITY, 0, 30,
		-ODIN_RAW_IDENTITY, ODIN_RAW_IDENTITY, 0, 30,
		-ODIN_RAW_IDENTITY, ODIN_RAW_IDENTITY, 0, 30,
		0, ODIN_TRIG_RAW_IDENTITY, 0, ODIN_TRIG_RAW_IDENTITY,
	};

	memcpy(odin->calib, identity, sizeof(identity));
	odin->deadzone_pct = ODIN_DEADZONE_PCT;
	odin->outer_pct = ODIN_OUTER_PCT;
}

static int odin_gamepad_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct odin_gamepad *odin;
	int ret;

	odin = devm_kzalloc(dev, sizeof(*odin), GFP_KERNEL);
	if (!odin)
		return -ENOMEM;

	odin->dev = dev;
	mutex_init(&odin->lock);
	INIT_DELAYED_WORK(&odin->btn_work, odin_btn_work);
	platform_set_drvdata(pdev, odin);

	odin->vadc = qpnp_get_vadc(dev, "gamepad");
	if (IS_ERR(odin->vadc)) {
		ret = PTR_ERR(odin->vadc);
		if (ret != -EPROBE_DEFER)
			dev_err(dev, "no vadc: %d\n", ret);
		return ret;
	}

	odin_parse_dt(odin);
	odin_init_calibration(odin);
	odin->trigger_mode = ODIN_TRIG_ANALOG;
	odin->trig_threshold = ODIN_TRIG_THRESHOLD;
	/* Defaults of AynParts */
	odin->m0_code = BTN_C;
	odin->m1_code = BTN_Z;

	ret = odin_input_register(odin);
	if (ret)
		return ret;

	odin_setup_buttons(odin);

	odin->class = class_create(THIS_MODULE, "moorechip-joystick");
	if (IS_ERR(odin->class)) {
		ret = PTR_ERR(odin->class);
		odin->class = NULL;
		goto err_input;
	}
	odin->cdev = device_create_with_groups(odin->class, NULL, 0, odin,
					       odin_class_groups, "joystick");
	if (IS_ERR(odin->cdev)) {
		ret = PTR_ERR(odin->cdev);
		odin->cdev = NULL;
		goto err_class;
	}

	odin->adc_task = kthread_run(odin_adc_thread, odin, "odin-gamepad");
	if (IS_ERR(odin->adc_task)) {
		ret = PTR_ERR(odin->adc_task);
		odin->adc_task = NULL;
		goto err_cdev;
	}

	queue_delayed_work(system_highpri_wq, &odin->btn_work, 0);
	WRITE_ONCE(odin_instance, odin);

	dev_info(dev, "ready, layout %s\n", odin->layout_xbox ? "xbox" : "nintendo");
	return 0;

err_cdev:
	device_destroy(odin->class, 0);
err_class:
	class_destroy(odin->class);
err_input:
	cancel_delayed_work_sync(&odin->btn_work);
	odin_input_unregister(odin);
	return ret;
}

static int odin_gamepad_remove(struct platform_device *pdev)
{
	struct odin_gamepad *odin = platform_get_drvdata(pdev);

	WRITE_ONCE(odin_instance, NULL);
	kthread_stop(odin->adc_task);
	device_destroy(odin->class, 0);
	class_destroy(odin->class);
	cancel_delayed_work_sync(&odin->btn_work);
	odin_input_unregister(odin);
	return 0;
}

static const struct of_device_id odin_gamepad_of_match[] = {
	{ .compatible = "ayntec,odin-gamepad" },
	{ }
};
MODULE_DEVICE_TABLE(of, odin_gamepad_of_match);

static struct platform_driver odin_gamepad_driver = {
	.probe = odin_gamepad_probe,
	.remove = odin_gamepad_remove,
	.driver = {
		.name = DRV_NAME,
		.of_match_table = odin_gamepad_of_match,
	},
};
module_platform_driver(odin_gamepad_driver);

MODULE_LICENSE("GPL v2");
MODULE_DESCRIPTION("AYN Odin (sdm845) gamepad driver");
