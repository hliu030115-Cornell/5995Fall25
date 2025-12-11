// Copyright (c) 2024 Raspberry Pi (Trading) Ltd.

// Generate DVI output using the command expander and TMDS encoder in HSTX.

// This example requires an external digital video connector connected to
// GPIOs 12 through 19 (the HSTX-capable GPIOs) with appropriate
// current-limiting resistors, e.g. 270 ohms. The pinout used in this example
// matches the Pico DVI Sock board, which can be soldered onto a Pico 2:
// https://github.com/Wren6991/Pico-DVI-Sock

#include "hardware/dma.h"
#include "hardware/gpio.h"
#include "hardware/irq.h"
#include "hardware/structs/bus_ctrl.h"
#include "hardware/structs/hstx_ctrl.h"
#include "hardware/structs/hstx_fifo.h"
#include "hardware/structs/sio.h"
#include "pico/multicore.h"
#include "pico/sem.h"

// #include "mountains_640x480_rgb332.h"
// #define framebuf mountains_640x480
#include "pico/stdlib.h"
#include <string.h>
#include "hardware/clocks.h"

// ----------------------------------------------------------------------------
// DVI constants

#define TMDS_CTRL_00 0x354u
#define TMDS_CTRL_01 0x0abu
#define TMDS_CTRL_10 0x154u
#define TMDS_CTRL_11 0x2abu

#define SYNC_V0_H0 (TMDS_CTRL_00 | (TMDS_CTRL_00 << 10) | (TMDS_CTRL_00 << 20))
#define SYNC_V0_H1 (TMDS_CTRL_01 | (TMDS_CTRL_00 << 10) | (TMDS_CTRL_00 << 20))
#define SYNC_V1_H0 (TMDS_CTRL_10 | (TMDS_CTRL_00 << 10) | (TMDS_CTRL_00 << 20))
#define SYNC_V1_H1 (TMDS_CTRL_11 | (TMDS_CTRL_00 << 10) | (TMDS_CTRL_00 << 20))

#define MODE_H_SYNC_POLARITY 0
#define MODE_H_FRONT_PORCH   16
#define MODE_H_SYNC_WIDTH    96
#define MODE_H_BACK_PORCH    48
#define MODE_H_ACTIVE_PIXELS 640

#define MODE_V_SYNC_POLARITY 0
#define MODE_V_FRONT_PORCH   10
#define MODE_V_SYNC_WIDTH    2
#define MODE_V_BACK_PORCH    33
#define MODE_V_ACTIVE_LINES  480

#define MODE_H_TOTAL_PIXELS ( \
    MODE_H_FRONT_PORCH + MODE_H_SYNC_WIDTH + \
    MODE_H_BACK_PORCH  + MODE_H_ACTIVE_PIXELS \
)
#define MODE_V_TOTAL_LINES  ( \
    MODE_V_FRONT_PORCH + MODE_V_SYNC_WIDTH + \
    MODE_V_BACK_PORCH  + MODE_V_ACTIVE_LINES \
)

#define HSTX_CMD_RAW         (0x0u << 12)
#define HSTX_CMD_RAW_REPEAT  (0x1u << 12)
#define HSTX_CMD_TMDS        (0x2u << 12)
#define HSTX_CMD_TMDS_REPEAT (0x3u << 12)
#define HSTX_CMD_NOP         (0xfu << 12)

// ----------------------------------------------------------------------------

#define FRAMEBUFFER_SIZE (MODE_H_ACTIVE_PIXELS * MODE_V_ACTIVE_LINES)
static uint8_t __attribute__((section(".ext_ram_bss"))) framebuf_bytes[FRAMEBUFFER_SIZE]; 
#define framebuf ((uint8_t *)framebuf_bytes)

static uint32_t vblank_line_vsync_off[] = {
    HSTX_CMD_RAW_REPEAT | MODE_H_FRONT_PORCH,
    SYNC_V1_H1,
    HSTX_CMD_RAW_REPEAT | MODE_H_SYNC_WIDTH,
    SYNC_V1_H0,
    HSTX_CMD_RAW_REPEAT | (MODE_H_BACK_PORCH + MODE_H_ACTIVE_PIXELS),
    SYNC_V1_H1,
    HSTX_CMD_NOP
};

static uint32_t vblank_line_vsync_on[] = {
    HSTX_CMD_RAW_REPEAT | MODE_H_FRONT_PORCH,
    SYNC_V0_H1,
    HSTX_CMD_RAW_REPEAT | MODE_H_SYNC_WIDTH,
    SYNC_V0_H0,
    HSTX_CMD_RAW_REPEAT | (MODE_H_BACK_PORCH + MODE_H_ACTIVE_PIXELS),
    SYNC_V0_H1,
    HSTX_CMD_NOP
};

static uint32_t vactive_line[] = {
    HSTX_CMD_RAW_REPEAT | MODE_H_FRONT_PORCH,
    SYNC_V1_H1,
    HSTX_CMD_NOP,
    HSTX_CMD_RAW_REPEAT | MODE_H_SYNC_WIDTH,
    SYNC_V1_H0,
    HSTX_CMD_NOP,
    HSTX_CMD_RAW_REPEAT | MODE_H_BACK_PORCH,
    SYNC_V1_H1,
    HSTX_CMD_TMDS       | MODE_H_ACTIVE_PIXELS
};

// ----------------------------------------------------------------------------
// DMA logic

#define DMACH_PING 0
#define DMACH_PONG 1

// First we ping. Then we pong. Then... we ping again.
static bool dma_pong = false;

// A ping and a pong are cued up initially, so the first time we enter this
// handler it is to cue up the second ping after the first ping has completed.
// This is the third scanline overall (-> =2 because zero-based).
static uint v_scanline = 2;

// During the vertical active period, we take two IRQs per scanline: one to
// post the command list, and another to post the pixels.
static bool vactive_cmdlist_posted = false;

void __scratch_x("") dma_irq_handler() {
    // dma_pong indicates the channel that just finished, which is the one
    // we're about to reload.
    uint ch_num = dma_pong ? DMACH_PONG : DMACH_PING;
    dma_channel_hw_t *ch = &dma_hw->ch[ch_num];
    dma_hw->intr = 1u << ch_num;
    dma_pong = !dma_pong;

    if (v_scanline >= MODE_V_FRONT_PORCH && v_scanline < (MODE_V_FRONT_PORCH + MODE_V_SYNC_WIDTH)) {
        ch->read_addr = (uintptr_t)vblank_line_vsync_on;
        ch->transfer_count = count_of(vblank_line_vsync_on);
    } else if (v_scanline < MODE_V_FRONT_PORCH + MODE_V_SYNC_WIDTH + MODE_V_BACK_PORCH) {
        ch->read_addr = (uintptr_t)vblank_line_vsync_off;
        ch->transfer_count = count_of(vblank_line_vsync_off);
    } else if (!vactive_cmdlist_posted) {
        ch->read_addr = (uintptr_t)vactive_line;
        ch->transfer_count = count_of(vactive_line);
        vactive_cmdlist_posted = true;
    } else {
        ch->read_addr = (uintptr_t)&framebuf[(v_scanline - (MODE_V_TOTAL_LINES - MODE_V_ACTIVE_LINES)) * MODE_H_ACTIVE_PIXELS];
        ch->transfer_count = MODE_H_ACTIVE_PIXELS / sizeof(uint32_t);
        vactive_cmdlist_posted = false;
    }

    if (!vactive_cmdlist_posted) {
        v_scanline = (v_scanline + 1) % MODE_V_TOTAL_LINES;
    }
}

// ----------------------------------------------------------------------------
// Main program

static __force_inline uint16_t colour_rgb565(uint8_t r, uint8_t g, uint8_t b) {
    return ((uint16_t)b & 0xf8) >> 3 | ((uint16_t)g & 0xfc) << 3 | ((uint16_t)r & 0xf8) << 8;
}

static __force_inline uint8_t colour_rgb332(uint8_t r, uint8_t g, uint8_t b) {
    return (r & 0xc0) >> 6 | (g & 0xe0) >> 3 | (b & 0xe0) >> 0;
}

// --- Simple RGB332 helpers (operate on the 8-bit pixel format) ---

// Make an RGB332 pixel from 2-bit R, 3-bit G, 3-bit B
static inline uint8_t rgb332_from_bits(uint8_t r2, uint8_t g3, uint8_t b3) {
    return (uint8_t)((b3 << 5) | (g3 << 2) | (r2 & 0x3));
}

// A very lightweight "is this the lake-blue" test in RGB332:
// high blue, low green, very low red. Adjust thresholds if needed.
static inline bool is_target_blue(uint8_t p) {
    uint8_t b = (p >> 5) & 0x7;   // 3-bit blue
    uint8_t g = (p >> 2) & 0x7;   // 3-bit green
    uint8_t r =  p       & 0x3;   // 2-bit red
    return (b >= 6) && (g <= 2) && (r <= 1);
}

// Replace all "target blue" pixels in the framebuffer with solid red.
// Framebuffer is 640*480 bytes (RGB332), but HSTX/DMA read it as 32-bit words.
// We pack 4 pixels into one 32-bit word for faster scan.
// === RGB332 decode helpers: B[7:5] G[4:2] R[1:0] ===
static inline uint8_t rgb332_make(uint8_t r2, uint8_t g3, uint8_t b3) {
    return (uint8_t)((b3 << 5) | (g3 << 2) | (r2 & 0x3));
}
static inline uint8_t chB(uint8_t p) { return (p >> 5) & 0x7; }  // 0..7
static inline uint8_t chG(uint8_t p) { return (p >> 2) & 0x7; }  // 0..7
static inline uint8_t chR(uint8_t p) { return  p       & 0x3; }  // 0..3

// Most frequent "mountain-ish" literals in this asset (quick exact hits).
// You can extend this list if needed; keeping it short for speed.
static inline bool is_mountain_lut(uint8_t p) {
    switch (p) {
        case 0x2a: case 0x2e: case 0x4e: case 0x4f: case 0x53: case 0x33:
        case 0x29: case 0x4a: case 0x52:
            return true;
        default: return false;
    }
}

// Broad fallback: low blue, mid green, mid-or-better red, and not sky/lake blue.
static inline bool is_mountain_heur(uint8_t p) {
    uint8_t b = chB(p), g = chG(p), r = chR(p);
    bool low_blue   = b <= 3;          // mountains are not blue
    bool mid_green  = (g >= 2 && g <= 5);
    bool mid_red    = (r >= 1);        // avoid super-dark only
    bool not_skyish = !(b >= 5 && g <= 3); // kick out sky/lake
    return low_blue && mid_green && mid_red && not_skyish;
}

// Repaint all "mountain-ish" pixels to the given RGB332 (r2,g3,b3).
static void repaint_mountains_to(uint8_t r2, uint8_t g3, uint8_t b3) {
    const uint8_t NEW = rgb332_make(r2, g3, b3);
    const size_t n_pixels = (size_t)MODE_H_ACTIVE_PIXELS * MODE_V_ACTIVE_LINES;

    // Process 4 pixels per 32-bit word (what HSTX/DMA also pulls).
    uint32_t *w = (uint32_t*)(void*)framebuf;
    size_t n_words = n_pixels / 4;

    for (size_t i = 0; i < n_words; ++i) {
        uint32_t x = w[i];
        uint8_t p0 = (uint8_t)( x        & 0xFF);
        uint8_t p1 = (uint8_t)((x >>  8) & 0xFF);
        uint8_t p2 = (uint8_t)((x >> 16) & 0xFF);
        uint8_t p3 = (uint8_t)((x >> 24) & 0xFF);

        if (is_mountain_lut(p0) || is_mountain_heur(p0)) p0 = NEW;
        if (is_mountain_lut(p1) || is_mountain_heur(p1)) p1 = NEW;
        if (is_mountain_lut(p2) || is_mountain_heur(p2)) p2 = NEW;
        if (is_mountain_lut(p3) || is_mountain_heur(p3)) p3 = NEW;

        w[i] = (uint32_t)p0 | ((uint32_t)p1 << 8) | ((uint32_t)p2 << 16) | ((uint32_t)p3 << 24);
    }
}


// void scroll_framebuffer(void);

#define RED_PIXEL_RGB332 3

#define GREEN_PIXEL_RGB332 28

#define red_PIXEL_RGB332  224

static void draw_red_horizontal_line(int y_line) {
    if (y_line < 0 || y_line >= MODE_V_ACTIVE_LINES) {
        return;
    }
    memset((void*)framebuf, 0, FRAMEBUFFER_SIZE);
    uint8_t *line_start = (uint8_t *)(void*)framebuf + (size_t)y_line * MODE_H_ACTIVE_PIXELS;
    for (int x = 0; x < MODE_H_ACTIVE_PIXELS; ++x) {
        line_start[x] = RED_PIXEL_RGB332;
        // Sleep(100);
    }
}

static void draw_red_vertical_line(int x_line) {
    if (x_line < 0 || x_line >= MODE_H_ACTIVE_PIXELS) {
        return;
    }
    // memset((void*)framebuf, 0, FRAMEBUFFER_SIZE); 

    for (int y = 0; y < MODE_V_ACTIVE_LINES; ++y) {
        // framebuf uint8_t 
        uint8_t *pixel_addr = (uint8_t *)(void*)framebuf + (size_t)y * MODE_H_ACTIVE_PIXELS + x_line;
        *pixel_addr = GREEN_PIXEL_RGB332;
    }
}

static void draw_green_diagonal_line() {
    // memset((void*)framebuf, 0, FRAMEBUFFER_SIZE);

    int width = MODE_H_ACTIVE_PIXELS;
    int height = MODE_V_ACTIVE_LINES;

    // y = x * (height / width)
    // factor = 480 / 640 = 0.75
    for (int x = 0; x < width; ++x) {
        // y = x * 480 / 640 = x * 3 / 4

        int y = (x * height) / width; 
        if (y < height) {

            uint8_t *pixel_addr = (uint8_t *)(void*)framebuf + (size_t)y * width + x;
            *pixel_addr = red_PIXEL_RGB332;
        }
    }
}

int main(void) {
    set_sys_clock_khz(125000, true);
    clock_configure(
        clk_sys,
        CLOCKS_CLK_SYS_CTRL_SRC_VALUE_CLKSRC_CLK_SYS_AUX,
        CLOCKS_CLK_SYS_CTRL_AUXSRC_VALUE_CLKSRC_PLL_SYS,
        125000 * 1000, 
        125000 * 1000
    );

    // Configure HSTX's TMDS encoder for RGB332
    hstx_ctrl_hw->expand_tmds =
        2  << HSTX_CTRL_EXPAND_TMDS_L2_NBITS_LSB |
        0  << HSTX_CTRL_EXPAND_TMDS_L2_ROT_LSB   |
        2  << HSTX_CTRL_EXPAND_TMDS_L1_NBITS_LSB |
        29 << HSTX_CTRL_EXPAND_TMDS_L1_ROT_LSB   |
        1  << HSTX_CTRL_EXPAND_TMDS_L0_NBITS_LSB |
        26 << HSTX_CTRL_EXPAND_TMDS_L0_ROT_LSB;

    // Pixels (TMDS) come in 4 8-bit chunks. Control symbols (RAW) are an
    // entire 32-bit word.
    hstx_ctrl_hw->expand_shift =
        4 << HSTX_CTRL_EXPAND_SHIFT_ENC_N_SHIFTS_LSB |
        8 << HSTX_CTRL_EXPAND_SHIFT_ENC_SHIFT_LSB |
        1 << HSTX_CTRL_EXPAND_SHIFT_RAW_N_SHIFTS_LSB |
        0 << HSTX_CTRL_EXPAND_SHIFT_RAW_SHIFT_LSB;

    // Serial output config: clock period of 5 cycles, pop from command
    // expander every 5 cycles, shift the output shiftreg by 2 every cycle.
    hstx_ctrl_hw->csr = 0;
    hstx_ctrl_hw->csr =
        HSTX_CTRL_CSR_EXPAND_EN_BITS |
        5u << HSTX_CTRL_CSR_CLKDIV_LSB |
        5u << HSTX_CTRL_CSR_N_SHIFTS_LSB |
        2u << HSTX_CTRL_CSR_SHIFT_LSB |
        HSTX_CTRL_CSR_EN_BITS;

    // Note we are leaving the HSTX clock at the SDK default of 125 MHz; since
    // we shift out two bits per HSTX clock cycle, this gives us an output of
    // 250 Mbps, which is very close to the bit clock for 480p 60Hz (252 MHz).
    // If we want the exact rate then we'll have to reconfigure PLLs.

    // HSTX outputs 0 through 7 appear on GPIO 12 through 19.
    // Pinout on Pico DVI sock:
    //
    //   GP12 D0+  GP13 D0-
    //   GP14 CK+  GP15 CK-
    //   GP16 D2+  GP17 D2-
    //   GP18 D1+  GP19 D1-

    // Assign clock pair to two neighbouring pins:
    hstx_ctrl_hw->bit[2] = HSTX_CTRL_BIT0_CLK_BITS;
    hstx_ctrl_hw->bit[3] = HSTX_CTRL_BIT0_CLK_BITS | HSTX_CTRL_BIT0_INV_BITS;
    for (uint lane = 0; lane < 3; ++lane) {
        // For each TMDS lane, assign it to the correct GPIO pair based on the
        // desired pinout:
        static const int lane_to_output_bit[3] = {0, 6, 4};
        int bit = lane_to_output_bit[lane];
        // Output even bits during first half of each HSTX cycle, and odd bits
        // during second half. The shifter advances by two bits each cycle.
        uint32_t lane_data_sel_bits =
            (lane * 10    ) << HSTX_CTRL_BIT0_SEL_P_LSB |
            (lane * 10 + 1) << HSTX_CTRL_BIT0_SEL_N_LSB;
        // The two halves of each pair get identical data, but one pin is inverted.
        hstx_ctrl_hw->bit[bit    ] = lane_data_sel_bits;
        hstx_ctrl_hw->bit[bit + 1] = lane_data_sel_bits | HSTX_CTRL_BIT0_INV_BITS;
    }

    for (int i = 12; i <= 19; ++i) {
        gpio_set_function(i, 0); // HSTX
    }

    // Both channels are set up identically, to transfer a whole scanline and
    // then chain to the opposite channel. Each time a channel finishes, we
    // reconfigure the one that just finished, meanwhile the opposite channel
    // is already making progress.
    dma_channel_config c;
    c = dma_channel_get_default_config(DMACH_PING);
    channel_config_set_chain_to(&c, DMACH_PONG);
    channel_config_set_dreq(&c, DREQ_HSTX);
    dma_channel_configure(
        DMACH_PING,
        &c,
        &hstx_fifo_hw->fifo,
        vblank_line_vsync_off,
        count_of(vblank_line_vsync_off),
        false
    );
    c = dma_channel_get_default_config(DMACH_PONG);
    channel_config_set_chain_to(&c, DMACH_PING);
    channel_config_set_dreq(&c, DREQ_HSTX);
    dma_channel_configure(
        DMACH_PONG,
        &c,
        &hstx_fifo_hw->fifo,
        vblank_line_vsync_off,
        count_of(vblank_line_vsync_off),
        false
    );

    dma_hw->ints0 = (1u << DMACH_PING) | (1u << DMACH_PONG);
    dma_hw->inte0 = (1u << DMACH_PING) | (1u << DMACH_PONG);
    irq_set_exclusive_handler(DMA_IRQ_0, dma_irq_handler);
    irq_set_enabled(DMA_IRQ_0, true);

    bus_ctrl_hw->priority = BUSCTRL_BUS_PRIORITY_DMA_W_BITS | BUSCTRL_BUS_PRIORITY_DMA_R_BITS;
    // dma_channel_start(DMACH_PING);
    draw_red_horizontal_line(MODE_V_ACTIVE_LINES / 2); 
    draw_red_vertical_line(MODE_H_ACTIVE_PIXELS / 2);
    draw_green_diagonal_line();

    dma_channel_set_trans_count(DMACH_PING, count_of(vblank_line_vsync_off), false);
    dma_channel_set_trans_count(DMACH_PONG, count_of(vblank_line_vsync_off), false);
    
    extern void __dmb(void);
    __dmb();
    dma_channel_start(DMACH_PING);

    while (1)
        __wfi(); 
}
