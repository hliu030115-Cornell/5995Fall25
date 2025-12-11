// minimal_hstx_colorbars.c
// RP2350 HSTX + TMDS + DMA: draw simple RGB332 color bars at 640x480.

#include "hardware/dma.h"
#include "hardware/gpio.h"
#include "hardware/irq.h"
#include "hardware/structs/bus_ctrl.h"
#include "hardware/structs/hstx_ctrl.h"
#include "hardware/structs/hstx_fifo.h"
#include "pico/stdlib.h"

#define count_of(a) (sizeof(a)/sizeof((a)[0]))

// ------------------------- Video timing (640x480@60-ish) -------------------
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

#define MODE_H_TOTAL_PIXELS (MODE_H_FRONT_PORCH + MODE_H_SYNC_WIDTH + MODE_H_BACK_PORCH + MODE_H_ACTIVE_PIXELS)
#define MODE_V_TOTAL_LINES  (MODE_V_FRONT_PORCH + MODE_V_SYNC_WIDTH + MODE_V_BACK_PORCH  + MODE_V_ACTIVE_LINES)

// ------------------------- TMDS control symbols -----------------------------
#define TMDS_CTRL_00 0x354u
#define TMDS_CTRL_01 0x0abu
#define TMDS_CTRL_10 0x154u
#define TMDS_CTRL_11 0x2abu

#define SYNC_V0_H0 (TMDS_CTRL_00 | (TMDS_CTRL_00 << 10) | (TMDS_CTRL_00 << 20))
#define SYNC_V0_H1 (TMDS_CTRL_01 | (TMDS_CTRL_00 << 10) | (TMDS_CTRL_00 << 20))
#define SYNC_V1_H0 (TMDS_CTRL_10 | (TMDS_CTRL_00 << 10) | (TMDS_CTRL_00 << 20))
#define SYNC_V1_H1 (TMDS_CTRL_11 | (TMDS_CTRL_00 << 10) | (TMDS_CTRL_00 << 20))

#define HSTX_CMD_RAW         (0x0u << 12)
#define HSTX_CMD_RAW_REPEAT  (0x1u << 12)
#define HSTX_CMD_TMDS        (0x2u << 12)
#define HSTX_CMD_TMDS_REPEAT (0x3u << 12)
#define HSTX_CMD_NOP         (0xfu << 12)

// ------------------------- Command lists per scanline -----------------------
static uint32_t vblank_line_vsync_off[] = {
    HSTX_CMD_RAW_REPEAT | MODE_H_FRONT_PORCH, SYNC_V1_H1,
    HSTX_CMD_RAW_REPEAT | MODE_H_SYNC_WIDTH,  SYNC_V1_H0,
    HSTX_CMD_RAW_REPEAT | (MODE_H_BACK_PORCH + MODE_H_ACTIVE_PIXELS), SYNC_V1_H1,
    HSTX_CMD_NOP
};

static uint32_t vblank_line_vsync_on[] = {
    HSTX_CMD_RAW_REPEAT | MODE_H_FRONT_PORCH, SYNC_V0_H1,
    HSTX_CMD_RAW_REPEAT | MODE_H_SYNC_WIDTH,  SYNC_V0_H0,
    HSTX_CMD_RAW_REPEAT | (MODE_H_BACK_PORCH + MODE_H_ACTIVE_PIXELS), SYNC_V0_H1,
    HSTX_CMD_NOP
};

// Active line header; pixel stream follows in a separate DMA chunk
static uint32_t vactive_line[] = {
    HSTX_CMD_RAW_REPEAT | MODE_H_FRONT_PORCH, SYNC_V1_H1,
    HSTX_CMD_RAW_REPEAT | MODE_H_SYNC_WIDTH,  SYNC_V1_H0,
    HSTX_CMD_RAW_REPEAT | MODE_H_BACK_PORCH,  SYNC_V1_H1,
    HSTX_CMD_TMDS | MODE_H_ACTIVE_PIXELS
};

// ------------------------- Framebuffer (RGB332) -----------------------------
static __attribute__((aligned(4)))
uint8_t framebuf[MODE_V_ACTIVE_LINES * MODE_H_ACTIVE_PIXELS];

// ------------------------- DMA ping-pong state ------------------------------
#define DMACH_PING 0
#define DMACH_PONG 1
static bool dma_pong = false;
static uint v_scanline = 0;                  // start at 0 (simpler)
static bool vactive_cmdlist_posted = false;

static inline uint8_t rgb332(uint8_t r2, uint8_t g3, uint8_t b3) {
    return (uint8_t)((b3 << 5) | (g3 << 2) | (r2 & 0x3));
}

static inline void fill_color_bars(void) {
    // 8 vertical color bars across the screen
    const int bars = 8;
    const int w = MODE_H_ACTIVE_PIXELS / bars;
    uint8_t colors[8] = {
        rgb332(3,7,7), // white
        rgb332(3,0,0), // red
        rgb332(0,7,0), // green
        rgb332(0,0,7), // blue
        rgb332(3,7,0), // yellow
        rgb332(0,7,7), // cyan
        rgb332(3,0,7), // magenta
        rgb332(0,0,0)  // black
    };
    for (int y = 0; y < MODE_V_ACTIVE_LINES; ++y) {
        for (int x = 0; x < MODE_H_ACTIVE_PIXELS; ++x) {
            int i = x / w;
            if (i >= bars) i = bars - 1;
            framebuf[y * MODE_H_ACTIVE_PIXELS + x] = colors[i];
        }
    }
}

// ------------------------- DMA IRQ: schedule next chunk ---------------------
void __scratch_x("") dma_irq_handler() {
    uint ch_num = dma_pong ? DMACH_PONG : DMACH_PING;
    dma_channel_hw_t *ch = &dma_hw->ch[ch_num];

    // W1C to clear IRQ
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
        // post one active line of pixels; 4 pixels per 32-bit word
        size_t y = v_scanline - (MODE_V_TOTAL_LINES - MODE_V_ACTIVE_LINES);
        if (y >= MODE_V_ACTIVE_LINES) y = 0; // safety
        ch->read_addr = (uintptr_t)&framebuf[y * MODE_H_ACTIVE_PIXELS];
        ch->transfer_count = MODE_H_ACTIVE_PIXELS / sizeof(uint32_t);
        vactive_cmdlist_posted = false;
    }

    if (!vactive_cmdlist_posted)
        v_scanline = (v_scanline + 1) % MODE_V_TOTAL_LINES;
}

// ------------------------- Init HSTX and DMA, then draw ---------------------
int main(void) {
    stdio_init_all();

    // Configure TMDS expansion for RGB332 (1 byte per pixel)
    hstx_ctrl_hw->expand_tmds =
        2  << HSTX_CTRL_EXPAND_TMDS_L2_NBITS_LSB |
        0  << HSTX_CTRL_EXPAND_TMDS_L2_ROT_LSB   |
        2  << HSTX_CTRL_EXPAND_TMDS_L1_NBITS_LSB |
        29 << HSTX_CTRL_EXPAND_TMDS_L1_ROT_LSB   |
        1  << HSTX_CTRL_EXPAND_TMDS_L0_NBITS_LSB |
        26 << HSTX_CTRL_EXPAND_TMDS_L0_ROT_LSB;

    hstx_ctrl_hw->expand_shift =
        4 << HSTX_CTRL_EXPAND_SHIFT_ENC_N_SHIFTS_LSB |  // 4 bytes => 1 word
        8 << HSTX_CTRL_EXPAND_SHIFT_ENC_SHIFT_LSB     |
        1 << HSTX_CTRL_EXPAND_SHIFT_RAW_N_SHIFTS_LSB  |
        0 << HSTX_CTRL_EXPAND_SHIFT_RAW_SHIFT_LSB;

    // Serialiser: clkdiv=5, pop every 5 cycles, shift 2 bits/cycle
    hstx_ctrl_hw->csr = 0;
    hstx_ctrl_hw->csr =
        HSTX_CTRL_CSR_EXPAND_EN_BITS |
        5u << HSTX_CTRL_CSR_CLKDIV_LSB |
        5u << HSTX_CTRL_CSR_N_SHIFTS_LSB |
        2u << HSTX_CTRL_CSR_SHIFT_LSB |
        HSTX_CTRL_CSR_EN_BITS;

    // Lane/clock mapping to GPIO12-19
    hstx_ctrl_hw->bit[2] = HSTX_CTRL_BIT0_CLK_BITS;
    hstx_ctrl_hw->bit[3] = HSTX_CTRL_BIT0_CLK_BITS | HSTX_CTRL_BIT0_INV_BITS;
    static const int lane_to_output_bit[3] = {0, 6, 4};
    for (uint lane = 0; lane < 3; ++lane) {
        int bit = lane_to_output_bit[lane];
        uint32_t sel =
            (lane * 10    ) << HSTX_CTRL_BIT0_SEL_P_LSB |
            (lane * 10 + 1) << HSTX_CTRL_BIT0_SEL_N_LSB;
        hstx_ctrl_hw->bit[bit    ] = sel;
        hstx_ctrl_hw->bit[bit + 1] = sel | HSTX_CTRL_BIT0_INV_BITS;
    }

    // *** CRITICAL FIX: select the correct HSTX function for GPIO 12..19 ***
    for (int i = 12; i <= 19; ++i) {
        gpio_set_function(i, GPIO_FUNC_HSTX); // << was '0' before; that yields no video
    }

    // DMA PING
    dma_channel_config c0 = dma_channel_get_default_config(DMACH_PING);
    channel_config_set_chain_to(&c0, DMACH_PONG);
    channel_config_set_dreq(&c0, DREQ_HSTX);
    channel_config_set_transfer_data_size(&c0, DMA_SIZE_32);
    channel_config_set_read_increment(&c0, true);
    channel_config_set_write_increment(&c0, false);
    dma_channel_configure(
        DMACH_PING, &c0, &hstx_fifo_hw->fifo,
        vblank_line_vsync_off, count_of(vblank_line_vsync_off), false
    );

    // DMA PONG
    dma_channel_config c1 = dma_channel_get_default_config(DMACH_PONG);
    channel_config_set_chain_to(&c1, DMACH_PING);
    channel_config_set_dreq(&c1, DREQ_HSTX);
    channel_config_set_transfer_data_size(&c1, DMA_SIZE_32);
    channel_config_set_read_increment(&c1, true);
    channel_config_set_write_increment(&c1, false);
    dma_channel_configure(
        DMACH_PONG, &c1, &hstx_fifo_hw->fifo,
        vblank_line_vsync_off, count_of(vblank_line_vsync_off), false
    );

    // IRQ for both channels
    dma_hw->ints0 = (1u << DMACH_PING) | (1u << DMACH_PONG); // clear latched
    dma_hw->inte0 = (1u << DMACH_PING) | (1u << DMACH_PONG);
    irq_set_exclusive_handler(DMA_IRQ_0, dma_irq_handler);
    irq_set_enabled(DMA_IRQ_0, true);

    // Give DMA/HSTX higher bus priority
    bus_ctrl_hw->priority = BUSCTRL_BUS_PRIORITY_DMA_W_BITS | BUSCTRL_BUS_PRIORITY_DMA_R_BITS;

    // Paint visible content first
    fill_color_bars();

    // Start scanout
    dma_channel_start(DMACH_PING);

    // Keep scanning
    for (;;) { tight_loop_contents(); }
}
