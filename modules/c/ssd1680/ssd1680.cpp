#include "ssd1680.hpp"

#include <cstdlib>
#include <math.h>
#include <string.h>

#ifdef MICROPY_BUILD_TYPE
extern "C" {
#include "py/runtime.h"
}
#endif

namespace pimoroni {
  constexpr int WIDTH = 264;
  constexpr int HEIGHT = 176;
  constexpr int FULL_FRAME_EVERY = 30;

  uint32_t __attribute__((section(".uninitialized_data"))) __attribute__((aligned (4))) framebuffer[WIDTH * HEIGHT];

  uint8_t __attribute__((section(".uninitialized_data"))) backbuffer[(WIDTH * HEIGHT) / 8];
  uint8_t __attribute__((section(".uninitialized_data"))) prevbuffer[(WIDTH * HEIGHT) / 8];

  bool prev_valid = false;
  uint8_t fast_frame_count = 0;

  enum reg {
    DOC      = 0x01,  // Set Gate Driver Output
    GDVC     = 0x03,  // Gate level voltage control
    SDVC     = 0x04,  // source driving voltage control
    BTST     = 0x0C,  // booster soft start
    DSM      = 0x10,  // deep sleep mode
    DEM      = 0x11,   // data entry mode
    SWR      = 0x12,  // SW RESET
    ADUS     = 0x20,  // activate display update
    DUC1     = 0x21,  // display update control 1
    DUC2     = 0x22,  // display update control 2
    WRAM_BW  = 0x24,  // Write RAM (Black White)
    WRAM_R   = 0x26,  // Write RAM (Red) or gray in our case.
    READ_RAM = 0x27,
    WVCOM    = 0x2C,  // write VCOM reg
    WLR      = 0x32,  // write LUT register
    BWCTRL   = 0x3C,  // border waveform control
    EOPT     = 0x3F,  // option for LUT end
    READ_RAM_OPT = 0x41, // read ram option
    SRX      = 0x44,  // set RAM x start/end pos
    SRY      = 0x45,  // set RAM y start/end pos
    SRXC     = 0x4E,  // set RAM x counter
    SRYC     = 0x4F,  // set RAM y counter
  };

  void SSD1680::set_blocking(bool blocking) {
    this->blocking = blocking;
  }

  bool SSD1680::is_busy() {
    if(BUSY == PIN_UNUSED) return false;
    return gpio_get(BUSY);
  }

  void SSD1680::busy_wait() {
    while(is_busy()) {
#ifdef MICROPY_BUILD_TYPE
      mp_handle_pending(MP_HANDLE_PENDING_CALLBACKS_AND_EXCEPTIONS);
#endif
      tight_loop_contents();
    }
  }

  uint32_t *SSD1680::get_framebuffer() {
    return framebuffer;
  }

  void SSD1680::reset() {
    if(RESET == PIN_UNUSED) return;
    gpio_put(RESET, 0); sleep_ms(10);
    gpio_put(RESET, 1); sleep_ms(10);
    busy_wait();
  }

  bool SSD1680::set_update_speed(int update_speed) {
    this->update_speed = update_speed;
    return true;
  }

  void SSD1680::write_luts() {
    command(WLR, {
// High bit     R RAM  (0x26) - bit 7 of brightness, inverted: 1 = dark half, 0 = light half
// Low bit      BW RAM (0x24) - bit 6 of brightness, inverted: 1 = one step darker within that half
// Row = R*2 + BW, 1 = black (the ~ in update()):
// L0 - 00 - white
// L1 - 01 - light gray
// L2 - 10 - dark gray
// L3 - 11 - black
//        PA PB   PC PD
// 0x40 = 01 00 | 00 00
// 0xA8 = 10 10 | 10 00
// 0xAA = 10 10 | 10 10
//
// 0x65 = 01 10 | 01 01
// 00 - VSS - DCVCOM         - nothing
// 01 - VSH1 - VSH1 + DCVCOM - push toward black
// 10 - VSL - VSL + DCVCOM - push toward white
// 11 - VSH2 - unused
//
//    Group:
//    0     1     2     3     4     5     6     7     8     9     10    11
      0x40, 0x68, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, // VS L0 - white      (R0 BW0)
      0xA0, 0x65, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, // VS L1 - light gray (R0 BW1)
      0xA8, 0x65, 0x40, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, // VS L2 - dark gray  (R1 BW0)
      0xAA, 0x65, 0x50, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, // VS L3 - black      (R1 BW1)
      0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, // VS L4
    });
//    Phase:
//       TP[A] TP[B] SR[AB] TP[C] TP[D] SR[CD] RP[]
    data({0x02, 0x00, 0x00, 0x05, 0x0A, 0x00, 0x00}); // Group0
    data({0x19, 0x19, 0x00, 0x02, 0x00, 0x00, 0x00}); // Group1
    data({0x05, 0x0A, 0x00, 0x00, 0x00, 0x00, 0x00}); // Group2

    // Remaining unused LUTs and config values
    data({
      0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, // Group3
      0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, // Group4
      0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, // Group5
      0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, // Group6
      0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, // Group7
      0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, // Group8
      0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, // Group9
      0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, // Group10
      0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, // Group11
//    Config:
      0x44, 0x42, 0x22, 0x22, 0x23, 0x32, 0x00, 0x00, 0x00 // FR, XON
    });

    command(EOPT, {0x22});
    command(GDVC, {0x17});
    command(SDVC, {0x41, 0xAE, 0x32});
    command(WVCOM, {0x28});

    busy_wait();

  }

  // Fast mode: R RAM (0x26) holds the previous frame, BW RAM (0x24) the new one,
  // 1 bit per pixel with 1 = black (see the ~ in update()). Row = R*2 + BW, so each
  // row is an "old -> new" transition, all in group 0 (28 ticks total):
  //   phase A (16 ticks): changed pixels only, pushed to the new colour. Pixels
  //                       that were black for a long time ("panel memory") need
  //                       more push: a block held for 10 updates left a ghost for
  //                       5 updates with 4 ticks here, 4 with 8, 3 with 16.
  //   phase C (12 ticks): every pixel is pushed toward its target colour. For
  //                       unchanged pixels this keep-alive counters the drift from
  //                       the VCOM offset and, more importantly, clears the ghost
  //                       a moved object leaves behind: the longer it is, the
  //                       shorter the trail (2 ticks: ~7 updates, 6: ~4, 12: ~2).
  // The keep-alive comes last so every pixel ends on its own push. With this much
  // push, whites visibly brighten during the update and then relax slightly.
  // The keep-alive always pushes the same way (not DC-balanced), so don't make it
  // longer than needed; an occasional full update balances things out.
  // Possible next step: keep more per-pixel history in MCU RAM (e.g. how long a
  // pixel has been black) and give long-black pixels an extra cleanup pass; the
  // panel only has 2 bits per pixel, so it can't tell these apart by itself.
  // Direct drive, no shake: a moving object steps cleanly, no stretch/blank stages.
  // Gray pixels left by a full update are recorded as black/white, so the first
  // fast update after a full one can leave them slightly gray for a few updates.
  // Note: Pimoroni's convention is the inverse of datasheet Table 6-5 (LUT0 = black
  // there); with custom LUTs a row's colour is whatever its recipe drives.
  void SSD1680::write_luts_fast() {
    command(WLR, {
// High bit     P - R RAM  (0x26) - Previous frame, 1 = black
// Low bit      N - BW RAM (0x24) - New frame,      1 = black
//        PA PB   PC PD
// 0x0A = 00 00 | 10 10   (D is 0 ticks, so effectively VSL in C)
// 0x44 = 01 00 | 01 00
// 0x88 = 10 00 | 10 00
// 0x04 = 00 00 | 01 00
// 00 - VSS - DCVCOM         - nothing
// 01 - VSH1 - VSH1 + DCVCOM - push toward black
// 10 - VSL - VSL + DCVCOM - push toward white
// 11 - VSH2 - unused
//
//    Group:
//    0     1     2     3     4     5     6     7     8     9     10    11
      0x0A, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, // VS L0 - P0N0 - white to white: keep-alive, VSL in C
      0x44, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, // VS L1 - P0N1 - white to black: VSH1 in A+C
      0x88, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, // VS L2 - P1N0 - black to white: VSL in A+C
      0x04, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, // VS L3 - P1N1 - black to black: keep-alive, VSH1 in C
      0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, // VS L4
    });
//    Phase:
//       TP[A] TP[B] SR[AB] TP[C] TP[D] SR[CD] RP[]
    data({0x10, 0x00, 0x00, 0x0C, 0x00, 0x00, 0x00}); // Group0
    data({0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}); // Group1
    data({0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}); // Group2

    // Remaining unused LUTs and config values
    data({
      0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, // Group3
      0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, // Group4
      0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, // Group5
      0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, // Group6
      0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, // Group7
      0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, // Group8
      0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, // Group9
      0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, // Group10
      0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, // Group11
//    Config:
      0x44, 0x42, 0x22, 0x22, 0x23, 0x32, 0x00, 0x00, 0x00 // FR, XON
    });

    command(EOPT, {0x22});
    command(GDVC, {0x17});
    command(SDVC, {0x41, 0xAE, 0x32});
    command(WVCOM, {0x28});

    busy_wait();

  }

  void SSD1680::setup() {
    reset();

    command(SWR);
    busy_wait();

    command(DOC, {Y_START_L, Y_START_H, 0});
    //command(0x3A, {27}); // Dummy line period?
    //command(0x3B, {55}); // Gateline?

    // 0b100 == Swap X / Y
    // 0b010 == Y invert (ie: counts up)
    // 0b001 == X invert (ie counts up)
    command(DEM, {0b001}); // x+ y-
    command(SRX, {X_START, X_END});
    command(SRY, {Y_START_L, Y_START_H, Y_END_L, Y_END_H});
    // A[7:6]    A[5:4]  A[3]   A[2]      A[1:0]
    //  00         00     0      1         00
    // En. A[2:0] Ignr.   -    Flw. Lut    LUT0
    command(BWCTRL, {0x04});

    busy_wait();

  }

  // Read `len` bytes from a register (datasheet 6.1.2, Figure 6-2). The data pin
  // (SDA) is bidirectional, so after the command byte we bit-bang the clock and
  // read SDA as an input. The controller shifts each bit out on the falling edge
  // and it is stable 50 ns before the next rising edge, where we sample it.
  // Read mode is limited to 2.5 MHz (SCL high and low >= 180 ns, p. 42), so each
  // half clock waits 1 us (~500 kHz).
  void SSD1680::read(uint8_t reg, size_t len, uint8_t *data) {
    busy_wait();
    memset(data, 0, len);

    gpio_put(CS, 0);

    gpio_put(DC, 0); // command mode
    spi_write_blocking(spi, &reg, 1);

    if(len > 0) {
      gpio_set_function(SCK,  GPIO_FUNC_SIO);
      gpio_put(SCK, false);
      gpio_set_dir(SCK, GPIO_OUT);
      gpio_set_function(MOSI, GPIO_FUNC_SIO);
      gpio_set_dir(MOSI, GPIO_IN);
      gpio_put(DC, 1); // data mode
      sleep_us(1);

      for(auto i = 0u; i < len * 8; i++) {
        bool value = gpio_get(MOSI);  // sample just before the rising edge
        data[i / 8] |= value << (7 - (i % 8));
        gpio_put(SCK, true);
        sleep_us(1);
        gpio_put(SCK, false);         // controller shifts out the next bit
        sleep_us(1);
      }

      gpio_set_function(SCK,  GPIO_FUNC_SPI);
      gpio_set_function(MOSI, GPIO_FUNC_SPI);
    }

    gpio_put(CS, 1);
  }

  void SSD1680::command(uint8_t reg, size_t len, const uint8_t *data) {
    gpio_put(CS, 0);

    gpio_put(DC, 0); // command mode
    spi_write_blocking(spi, &reg, 1);

    if(len > 0) {
      gpio_put(DC, 1); // data mode
      spi_write_blocking(spi, (const uint8_t*)data, len);

    }

    gpio_put(CS, 1);

  }

  void SSD1680::data(size_t len, const uint8_t *data) {
    gpio_put(CS, 0);
    gpio_put(DC, 1); // data mode
    spi_write_blocking(spi, (const uint8_t*)data, len);
    gpio_put(CS, 1);
  }

  void SSD1680::data(std::initializer_list<uint8_t> values) {
    data(values.size(), (uint8_t *)values.begin());
  }

  void SSD1680::command(uint8_t reg, std::initializer_list<uint8_t> values) {
    command(reg, values.size(), (uint8_t *)values.begin());
  }

  void SSD1680::update() {
    // Wait for any previous update to finish
    busy_wait();

    bool fast_mode = update_speed == SPEED_FAST && prev_valid && fast_frame_count < FULL_FRAME_EVERY;

    // Write the LUTs (~200us)
    if(fast_mode) {
        write_luts_fast();
        fast_frame_count++;
    } else {
        write_luts();
        fast_frame_count = 0;
    }

    command(SRXC, {X_START});
    command(SRYC, {Y_START_L, Y_START_H});

    command(WRAM_R);

    memset(backbuffer, 0, sizeof(backbuffer));
    for(auto y = 0; y < HEIGHT; y++) {
      for(auto x = 0; x < WIDTH; x++) {
        uint bo_d = 7 - (y & 0b111);
        uint32_t fb_src = framebuffer[x + y * WIDTH];
        uint8_t src = ((fb_src & 0x00ff0000) >> 16) | ((fb_src & 0x0000ff00) >> 8) | ((fb_src & 0x000000ff));
        src = ~(src >> 7) & 0b1;
        backbuffer[(y + x * HEIGHT) / 8] |= (src << bo_d);
      }
    }

    if(fast_mode) {
        data(sizeof(prevbuffer), (const uint8_t*)prevbuffer);
    } else {
        data(sizeof(backbuffer), (const uint8_t*)backbuffer);
    }

    memcpy(prevbuffer, backbuffer, sizeof(backbuffer));

    command(SRXC, {X_START});
    command(SRYC, {Y_START_L, Y_START_H});

    command(WRAM_BW);
    if(!fast_mode)
    {
        memset(backbuffer, 0, sizeof(backbuffer));
        for(auto y = 0; y < HEIGHT; y++) {
          for(auto x = 0; x < WIDTH; x++) {
            uint bo_d = 7 - (y & 0b111);
            uint32_t fb_src = framebuffer[x + y * WIDTH];
            uint8_t src = ((fb_src & 0x00ff0000) >> 16) | ((fb_src & 0x0000ff00) >> 8) | ((fb_src & 0x000000ff));
            src = ~(src >> 6) & 0b1;
            backbuffer[(y + x * HEIGHT) / 8] |= (src << bo_d);
          }
        }
    }
    data(sizeof(backbuffer), (const uint8_t*)backbuffer);

    prev_valid = true;

    command(BTST);
    command(DUC2, {0xC7});

    busy_wait();

    command(ADUS);

    if(blocking) {
      busy_wait();
    }

  }
}
