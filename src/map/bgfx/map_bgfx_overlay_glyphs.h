#ifndef MAP_BGFX_OVERLAY_GLYPHS_H
#define MAP_BGFX_OVERLAY_GLYPHS_H

#include "map/bgfx/map_bgfx_glyph_atlas.h"
#include "map/bgfx/map_bgfx_hud_canvas.h"

#include <QFont>
#include <QString>

// Text of the editor overlay (map annotations), drawn exactly like the map
// labels (map_bgfx_labels.h): glyph by glyph from a signed-distance atlas
// (MapBgfxGlyphAtlas), as one quad per glyph in `canvas`, which the surface
// draws with MapBgfxLabelGpu right after the overlay canvas and with the same
// offset. A glyph is rasterized once and then serves every text, size and
// zoom: editing a text or zooming only moves quads.
//
// Frame protocol (MapBgfxMapView):
// 1. beginFrame(): clears an atlas that ran full last frame (its generation()
//    changes: a builder that keeps an earlier canvas must rebuild it), resets
//    the per-frame creation budget and `deferred`.
// 2. The overlay builder clears `canvas` whenever it rebuilds (it keeps it
//    together with its overlay canvas when it only moves a pan-reused draw
//    list) and emits text with line().
// 3. The surface draws `canvas` and, while `deferred` is set, presents
//    further frames until every glyph exists.
//
// Pure Qt Gui (no bgfx): unit-tested without a GPU.
struct MapBgfxOverlayGlyphs
{
    // New distance fields per frame (the first frames after start only).
    static constexpr int MaximumGlyphsPerFrame = 64;
    // Text halo: the map labels' white outline, readable over imagery and
    // invisible on a light callout background.
    static constexpr quint32 HaloColor = 0xf2ffffffu;
    static constexpr double HaloPx = 1.5;

    MapBgfxHudCanvas *canvas = nullptr;
    MapBgfxGlyphAtlas *atlas = nullptr;
    int create_budget = MaximumGlyphsPerFrame;
    // A line was not emitted because a glyph is still missing: draw again.
    bool deferred = false;

    bool valid() const { return this->canvas != nullptr && this->atlas != nullptr; }

    void beginFrame()
    {
        if (this->atlas != nullptr && this->atlas->full())
            this->atlas->clear();
        this->create_budget = MaximumGlyphsPerFrame;
        this->deferred = false;
    }

    // Glyph atlas generation, 0 without an atlas: a kept canvas is valid only
    // while it is unchanged.
    quint64 generation() const
    {
        return this->atlas != nullptr ? this->atlas->generation() : 0;
    }

    // One line (no '\n') with its line box's top-left at (x, y), scaled by
    // scale (1: the font's own size), tinted tint_argb. False (and deferred
    // set) when a glyph is still missing: nothing of the line is emitted.
    bool line(const QString &text, const QFont &font, double x, double y, double scale,
              quint32 tint_argb)
    {
        if (!valid())
            return false;
        if (this->atlas->emitLine(this->canvas, text, font, x, y, scale, tint_argb,
                                  &this->create_budget))
            return true;
        this->deferred = true;
        return false;
    }
};

#endif // MAP_BGFX_OVERLAY_GLYPHS_H
