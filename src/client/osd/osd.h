// libfpv - Betaflight OSD rendering (font atlas, quads, CPU raster).
// SPDX-License-Identifier: GPL-3.0-or-later OR MIT
#pragma once

#include <cstdint>
#include <vector>

#include "osd/draw_buffer.h"

namespace fpv {

class OsdRenderer {
public:
    static constexpr int kGlyphW = 12, kGlyphH = 18;
    static constexpr int kFonts = 2;  // 0 analog (default), 1 HD (bold)
    static constexpr int kAtlasW = kGlyphW * 16 * kFonts, kAtlasH = kGlyphH * 16;

    OsdRenderer();
    bool ok() const { return m_ok; }
    const std::vector<uint8_t> &atlas() const { return m_atlas; }

    // osd: row major with a stride of FPV_OSD_COLS. cols x rows: the canvas
    // the video shows, the analog chip's 30 x 16 (13 rows when Betaflight's
    // video system is NTSC) or an HD canvas (wider than 30 columns, e.g.
    // DJI's 53 x 20); ntscLines: an analog NTSC camera, whose 240 lines take
    // all 16 rows scaled to fit
    const fpv_draw_data *drawData(const uint8_t *osd, float width, float height, int style,
                                  int cols = FPV_OSD_SD_COLS, int rows = FPV_OSD_SD_ROWS, bool ntscLines = false);
    void rasterize(const uint8_t *osd, uint8_t *rgba, uint32_t width, uint32_t height, uint32_t stride, int style,
                   int cols = FPV_OSD_SD_COLS, int rows = FPV_OSD_SD_ROWS, bool ntscLines = false);

    // Viewport of the OSD grid inside a width x height target: 16:9 for the
    // HD style or an HD canvas, else 4:3.
    static void viewport(float width, float height, int style, float &x, float &y, float &w, float &h,
                         bool hdCanvas = false);
    // An HD canvas (Betaflight's vcd_video_system = HD): more columns than
    // the analog chip's 30.
    static bool hdCanvas(int cols) { return cols > FPV_OSD_SD_COLS; }

private:
    bool m_ok = false;
    std::vector<uint8_t> m_atlas;  // RGBA
    DrawBuffer m_buffer;
};

// Parses a MAX7456 .mcm font into 256 glyphs of 12x18 2-bit pixels written
// into an RGBA atlas region (16 x 16 glyphs) at column offset xOffset.
bool parseMcmFont(const char *text, size_t size, std::vector<uint8_t> &rgba, int atlasW, int xOffset);

}  // namespace fpv
