// ============================================================================
// XPT2046 4-wire touch controller on the TFT connector (J6)
// ----------------------------------------------------------------------------
// The panel module carries an XPT2046 (ADS7843-compatible) controller. The
// board routes its five signals to pins that do not line up with any hardware
// SPI peripheral:
//   J6 24 T_CS   -> PC13
//   J6 23 T_SCK  -> PB0
//   J6 26 T_MISO -> PB2   (BOOT1 strap, R12 10K pull-down on the board)
//   J6 25 T_MOSI -> PF11
//   J6 27 T_PEN  -> PB1   (through R17 10K, active low)
// So the bus is bit-banged in SPI mode 0: DCLK idles low, DIN is latched on
// the rising edge, and the controller shifts DOUT out on the falling edge.
// After the control byte the converter needs one extra clock to clear BUSY
// before the 16-bit result; the reference ATK/ALIENTEK driver does the same,
// and without it every reading is shifted right by several bits. Touch is
// detected from two stable X/Y conversions (values below 100 mean released),
// the same way the ATK driver does it, so the T_PEN line is only used for
// diagnostics.
//
// The display is driven landscape with MADCTL 0xE8 (rotation 3, i.e. 180 deg
// from the usual rotation 1). The touch glass stays in the panel's native
// portrait orientation, so the ADC axes are rotated into panel coordinates.
// The raw endpoints below are typical for a 2.8" ILI9341+XPT2046 module; they
// only affect the outer edges. If taps arrive mirrored on the real panel, flip
// TOUCH_FLIP_X / TOUCH_FLIP_Y (one line each).
// ============================================================================
#include <string.h>
#include "board.h"
#include "bsp_touch.h"
#include "storage.h"
#include "ff.h"

// Calibration endpoints. The panel's usable range is smaller than 0..4095;
// 300..3800 is a safe start for the common 2.8" module.
#define TOUCH_X_MIN     300
#define TOUCH_X_MAX     3800
#define TOUCH_Y_MIN     300
#define TOUCH_Y_MAX     3800

// Set to 1 if the pointer is mirrored along that panel axis.
#define TOUCH_FLIP_X    0
#define TOUCH_FLIP_Y    0

static uint16_t g_raw_x, g_raw_y;

// Calibration result: screen = (a*raw_x + b*raw_y + c) / 2^16. Set by
// touch_cal_finish() or loaded from the SD card; while valid it replaces the
// built-in default mapping.
static int32_t g_cal_x[3], g_cal_y[3];
static int g_cal_valid;

// ---------------------------------------------------------------------------
// Bit-banged SPI
// ---------------------------------------------------------------------------
// The board runs at 216 MHz (overdrive), so a delay calibrated from
// SystemCoreClock/DWT is one more thing that can be wrong. These fixed loops
// are deliberately clock-independent: at 216 MHz one call is about 1 us, so
// DCLK high/low are both well above the XPT2046 200 ns minimum and the bit
// rate (~300 kHz) stays far below the 2 MHz maximum. On the 168 MHz fallback
// (or 16 MHz last resort) the bus only gets slower, which is still legal.
static void t_delay(void)
{
    for (volatile int i = 0; i < 24; i++)
        __asm volatile("nop");
}

// Conversion time (at least 6 us at 216 MHz).
static void t_conv_wait(void)
{
    for (volatile int i = 0; i < 400; i++)
        __asm volatile("nop");
}

static void t_sck(int v)  { gpio_write(PIN_T_SCK, v); }
static void t_mosi(int v) { gpio_write(PIN_T_MOSI, v); }

static uint8_t t_xfer(uint8_t out)
{
    uint8_t in = 0;
    for (int i = 0; i < 8; i++) {
        t_mosi((out & 0x80u) != 0);
        t_delay();                  // DIN setup before the rising edge
        t_sck(1);
        t_delay();
        t_sck(0);
        t_delay();
        // DOUT changes on the falling edge, so sample after it.
        in = (uint8_t)((in << 1) | (gpio_read(PIN_T_MISO) ? 1u : 0u));
        out = (uint8_t)(out << 1);
    }
    return in;
}

// One XPT2046 conversion: 8-bit control, wait, clear BUSY, then clock out the
// 12 result bits. The BUSY clock is not optional: without it the following
// 16-bit read starts one bit late and every coordinate comes out shifted, so
// near-edge readings collapse below the touch threshold (the calibration
// crosses at the corners then look like "no touch at all").
static uint16_t xpt_read(uint8_t cmd)
{
    // DCLK must idle low before CS is asserted. The XPT2046 latches DIN on
    // the rising edge (the reference driver explicitly sets TCLK=0 before
    // TCS=0 for the same reason): if a previous read left SCK high, the first
    // control bit has no rising edge and the whole command is shifted by one
    // bit (0x90 becomes 0x20, whose start bit is 0, so Y is never converted).
    t_sck(0);
    t_mosi(0);
    gpio_write(PIN_T_CS, 0);

    t_xfer(cmd);

    t_conv_wait();

    // One clock to clear the converter's BUSY state.
    t_sck(0);
    t_delay();
    t_sck(1);
    t_delay();
    t_sck(0);

    uint16_t v = 0;
    for (int i = 0; i < 16; i++) {
        t_sck(0);
        t_delay();
        t_sck(1);
        t_delay();
        v = (uint16_t)((v << 1) | (gpio_read(PIN_T_MISO) ? 1u : 0u));
    }
    // Return DCLK to its idle-low level before releasing CS so the next
    // conversion starts with a clean first rising edge.
    t_sck(0);
    t_delay();
    gpio_write(PIN_T_CS, 1);
    return (uint16_t)(v >> 4);      // high 12 bits carry the ADC value
}

// ---------------------------------------------------------------------------
// Init / read
// ---------------------------------------------------------------------------
void touch_init(void)
{
    // PC13 is in the backup domain: it has no pull resistors and only a weak
    // driver, which is plenty for a <1 MHz chip select.
    gpio_config(PIN_T_CS, GPIO_MODE_OUTPUT, GPIO_PULL_NONE, 0, 1, 0);
    gpio_config(PIN_T_SCK, GPIO_MODE_OUTPUT, GPIO_PULL_DOWN, 0, 1, 0);
    gpio_config(PIN_T_MOSI, GPIO_MODE_OUTPUT, GPIO_PULL_DOWN, 0, 1, 0);
    gpio_config(PIN_T_MISO, GPIO_MODE_INPUT, GPIO_PULL_DOWN, 0, 1, 0);
    gpio_config(PIN_T_PEN, GPIO_MODE_INPUT, GPIO_PULL_UP, 0, 1, 0);

    gpio_write(PIN_T_CS, 1);
    gpio_write(PIN_T_SCK, 0);
    gpio_write(PIN_T_MOSI, 0);
}

static int scale_to(int v, int lo, int hi, int out_max)
{
    if (v <= lo)
        return 0;
    if (v >= hi)
        return out_max;
    return ((v - lo) * out_max + (hi - lo) / 2) / (hi - lo);
}

// One X/Y pair. The first conversion after the chip wakes up is often
// invalid, so each channel is sampled nine times and the middle seven are
// averaged (same as the ATK/ALIENTEK driver, with extra samples for a smoother
// reading). T_PEN is wired on this module and is the reliable pressed/released
// signal.
#define TOUCH_SAMPLES   9

static uint16_t read_channel(uint8_t cmd)
{
    uint16_t v[TOUCH_SAMPLES];

    for (int i = 0; i < TOUCH_SAMPLES; i++)
        v[i] = xpt_read(cmd);

    // Insertion sort, then drop the lowest and highest sample.
    for (int i = 1; i < TOUCH_SAMPLES; i++) {
        uint16_t t = v[i];
        int j = i - 1;
        while (j >= 0 && v[j] > t) {
            v[j + 1] = v[j];
            j--;
        }
        v[j + 1] = t;
    }

    uint32_t sum = 0;
    for (int i = 1; i < TOUCH_SAMPLES - 1; i++)
        sum += v[i];
    return (uint16_t)(sum / (TOUCH_SAMPLES - 2));
}

int touch_read_raw(uint16_t *x, uint16_t *y)
{
    // T_PEN is low while the glass is pressed on this module.
    if (gpio_read(PIN_T_PEN))
        return 0;

    int xv = read_channel(0xD0);        // X position
    int yv = read_channel(0x90);        // Y position

    // A real corner can legitimately read 0 on one axis, so only reject a
    // sample where both channels collapse onto a rail (controller missing or
    // the panel disconnected).
    if ((xv <= 0 && yv <= 0) || (xv >= 4095 && yv >= 4095))
        return 0;

    g_raw_x = (uint16_t)xv;
    g_raw_y = (uint16_t)yv;
    if (x) *x = (uint16_t)xv;
    if (y) *y = (uint16_t)yv;
    return 1;
}

void touch_diag(uint16_t *x, uint16_t *y, int *pen)
{
    if (x) *x = read_channel(0xD0);
    if (y) *y = read_channel(0x90);
    if (pen) *pen = gpio_read(PIN_T_PEN);
}

int touch_read(int *x, int *y)
{
    uint16_t rx, ry;
    if (!touch_read_raw(&rx, &ry))
        return 0;

    int px, py;
    if (g_cal_valid) {
        int64_t vx = (int64_t)g_cal_x[0] * rx +
                     (int64_t)g_cal_x[1] * ry + g_cal_x[2];
        int64_t vy = (int64_t)g_cal_y[0] * rx +
                     (int64_t)g_cal_y[1] * ry + g_cal_y[2];
        // Round to the nearest panel pixel instead of truncating; truncation
        // biases every sample by about one panel pixel (two guest pixels in a
        // 2x VGA mode).
        px = (int)((vx >= 0 ? vx + 32768 : vx - 32768) / 65536);
        py = (int)((vy >= 0 ? vy + 32768 : vy - 32768) / 65536);
    } else {
        // Built-in default until a calibration has been stored: native
        // portrait coordinates, rotated into the landscape window.
        int nx = scale_to(rx, TOUCH_X_MIN, TOUCH_X_MAX, 239);
        int ny = scale_to(ry, TOUCH_Y_MIN, TOUCH_Y_MAX, 319);
        px = 319 - ny;
        py = nx;
    }

    // Optional mirroring of the final panel coordinates. It is applied after
    // both the built-in mapping and the calibration affine, so it also covers
    // the calibrated path; leave it 0 if the calibration record already
    // encodes the physical orientation.
#if TOUCH_FLIP_X
    px = 319 - px;
#endif
#if TOUCH_FLIP_Y
    py = 239 - py;
#endif

    if (px < 0) px = 0;
    if (px > 319) px = 319;
    if (py < 0) py = 0;
    if (py > 239) py = 239;

    *x = px;
    *y = py;
    return 1;
}

void touch_last_raw(uint16_t *x, uint16_t *y)
{
    if (x) *x = g_raw_x;
    if (y) *y = g_raw_y;
}

// ---------------------------------------------------------------------------
// Calibration (five points -> affine transform)
// ---------------------------------------------------------------------------
#define CAL_POINTS 5
#define TOUCH_CAL_MAGIC 0x4C414354u     // "TCAL"
#define TOUCH_CAL_VER   1

static int g_cal_n;
static int16_t g_cal_tx[CAL_POINTS], g_cal_ty[CAL_POINTS];
static uint16_t g_cal_rx[CAL_POINTS], g_cal_ry[CAL_POINTS];

typedef struct {
    uint32_t magic;
    uint16_t ver;
    uint16_t pad;
    int32_t x[3];
    int32_t y[3];
} touch_cal_rec_t;

static const char *const g_cal_paths[2] = {
    "/STM86/TOUCH.CAL",
    "/TOUCH.CAL"
};

static int32_t to_q16(double v)
{
    return (int32_t)(v * 65536.0 + (v >= 0.0 ? 0.5 : -0.5));
}

static double det3(const double m[3][3])
{
    return m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
         - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
         + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
}

// Cramer's rule for the 3x3 normal equations of an affine least-squares fit.
static int solve3(const double m[3][3], const double r[3], double out[3])
{
    double d = det3(m);
    if (!(d > 1e6 || d < -1e6))     // singular (or NaN)
        return -1;
    for (int c = 0; c < 3; c++) {
        double t[3][3];
        for (int i = 0; i < 3; i++) {
            for (int j = 0; j < 3; j++)
                t[i][j] = (j == c) ? r[i] : m[i][j];
        }
        out[c] = det3(t) / d;
        // Also keeps the Q16 conversion below well inside int32 (screen px
        // per raw count is < 1; the offset is a few hundred at most).
        if (!(out[c] > -10000.0 && out[c] < 10000.0))
            return -1;
    }
    return 0;
}

static void touch_cal_save(void)
{
    if (!storage_is_mounted())
        return;

    touch_cal_rec_t rec;
    rec.magic = TOUCH_CAL_MAGIC;
    rec.ver = TOUCH_CAL_VER;
    rec.pad = 0;
    for (int i = 0; i < 3; i++) {
        rec.x[i] = g_cal_x[i];
        rec.y[i] = g_cal_y[i];
    }

    for (int i = 0; i < 2; i++) {
        FIL f;
        UINT bw = 0;
        if (f_open(&f, g_cal_paths[i], FA_WRITE | FA_CREATE_ALWAYS) != FR_OK)
            continue;
        if (f_write(&f, &rec, sizeof(rec), &bw) == FR_OK && bw == sizeof(rec))
            f_sync(&f);
        f_close(&f);
        return;
    }
}

void touch_cal_load(void)
{
    if (!storage_is_mounted())
        return;

    for (int i = 0; i < 2; i++) {
        FIL f;
        UINT br = 0;
        if (f_open(&f, g_cal_paths[i], FA_READ) != FR_OK)
            continue;
        touch_cal_rec_t rec;
        int ok = 0;
        if (f_read(&f, &rec, sizeof(rec), &br) == FR_OK &&
            br == sizeof(rec) && rec.magic == TOUCH_CAL_MAGIC &&
            rec.ver == TOUCH_CAL_VER) {
            memcpy(g_cal_x, rec.x, sizeof(g_cal_x));
            memcpy(g_cal_y, rec.y, sizeof(g_cal_y));
            g_cal_valid = 1;
            ok = 1;
        }
        f_close(&f);
        if (ok)
            return;
    }
}

void touch_cal_begin(void)
{
    g_cal_n = 0;
}

int touch_cal_valid(void)
{
    return g_cal_valid;
}

void touch_cal_point(int index, int tx, int ty, uint16_t rx, uint16_t ry)
{
    if (index < 0 || index >= CAL_POINTS)
        return;
    g_cal_tx[index] = (int16_t)tx;
    g_cal_ty[index] = (int16_t)ty;
    g_cal_rx[index] = rx;
    g_cal_ry[index] = ry;
    if (index + 1 > g_cal_n)
        g_cal_n = index + 1;
}

int touch_cal_finish(void)
{
    if (g_cal_n < CAL_POINTS)
        return 0;

    double Suu = 0, Svv = 0, Suv = 0, Su = 0, Sv = 0;
    double Sux = 0, Svx = 0, Sx = 0;
    double Suy = 0, Svy = 0, Sy = 0;
    for (int i = 0; i < CAL_POINTS; i++) {
        double u = g_cal_rx[i], v = g_cal_ry[i];
        double x = g_cal_tx[i], y = g_cal_ty[i];
        Suu += u * u;
        Svv += v * v;
        Suv += u * v;
        Su += u;
        Sv += v;
        Sux += u * x;
        Svx += v * x;
        Sx += x;
        Suy += u * y;
        Svy += v * y;
        Sy += y;
    }

    double m[3][3] = {
        { Suu, Suv, Su },
        { Suv, Svv, Sv },
        { Su,  Sv,  CAL_POINTS }
    };
    double rx[3] = { Sux, Svx, Sx };
    double ry[3] = { Suy, Svy, Sy };
    double cx[3], cy[3];
    if (solve3(m, rx, cx) != 0 || solve3(m, ry, cy) != 0)
        return 0;

    // Reject a fit that misses the tapped points by more than a few keys.
    int max_err = 0;
    for (int i = 0; i < CAL_POINTS; i++) {
        int ex = (int)(cx[0] * g_cal_rx[i] + cx[1] * g_cal_ry[i] + cx[2] + 0.5);
        int ey = (int)(cy[0] * g_cal_rx[i] + cy[1] * g_cal_ry[i] + cy[2] + 0.5);
        int dx = ex - g_cal_tx[i];
        int dy = ey - g_cal_ty[i];
        if (dx < 0) dx = -dx;
        if (dy < 0) dy = -dy;
        if (dx + dy > max_err)
            max_err = dx + dy;
    }
    if (max_err > 48)
        return 0;

    for (int i = 0; i < 3; i++) {
        g_cal_x[i] = to_q16(cx[i]);
        g_cal_y[i] = to_q16(cy[i]);
    }
    g_cal_valid = 1;
    touch_cal_save();
    return 1;
}
