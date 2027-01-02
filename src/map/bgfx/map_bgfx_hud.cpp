#include "map/bgfx/map_bgfx_hud.h"

#include <QFontMetricsF>
#include <QLocale>
#include <QStringList>

#include <algorithm>
#include <cmath>

namespace
{
constexpr double PanelRadiusPx = 4.0;
constexpr double ButtonRadiusPx = 3.0;
constexpr double PanelSpacingPx = 8.0;
// Download panel (QWidget HUD: margins 8,5,6,5, spacing 7, busy bar 54x10,
// label minimum width 82).
constexpr double DownloadMarginLeftPx = 8.0;
constexpr double DownloadMarginRightPx = 6.0;
constexpr double DownloadMarginVerticalPx = 5.0;
constexpr double DownloadSpacingPx = 7.0;
constexpr double BusyBarWidthPx = 54.0;
constexpr double BusyBarHeightPx = 10.0;
constexpr double DownloadLabelMinimumWidthPx = 82.0;
// Buttons: text plus padding, like a compact QPushButton.
constexpr double ButtonPaddingHorizontalPx = 10.0;
constexpr double ButtonPaddingVerticalPx = 3.0;
// View switch frame (HudMarginPx 6 in map_monitor_hud_controls.cpp).
constexpr double FramePaddingPx = 6.0;
constexpr double SegmentMinimumWidthPx = 36.0;
// Fullscreen button: (TopControlBarHeight 62 - 8) / 2 = 27 px, padding 4.
// Scale label font (QWidget HUD: pixel size 11).
constexpr int ScaleLabelPixelSize = 11;
// Map credits: flush with the corner; below this width beside the controls
// they take the whole width instead.
constexpr double CreditPaddingPx = 5.0;
constexpr double CreditSpacingPx = 4.0;
constexpr double CreditMinimumWidthPx = 160.0;

// Legend combo (a compact QComboBox): text inset, arrow area on the right.
constexpr double ComboTextPaddingPx = 6.0;
constexpr double ComboArrowAreaPx = 20.0;
constexpr double ComboArrowHalfWidthPx = 4.0;
constexpr double ComboArrowHalfHeightPx = 2.0;
constexpr double ComboPaddingVerticalPx = 4.0;
// Combo list rows (QComboBox popup item view).
constexpr double ComboItemPaddingHorizontalPx = 6.0;
constexpr double ComboItemPaddingVerticalPx = 3.0;
// Scroll bar of an overflowing combo list (a slim QScrollBar): track with a
// separator line, rounded thumb inset 2 px, at least 24 px long.
constexpr double ComboScrollBarWidthPx = 12.0;
constexpr double ComboScrollThumbInsetPx = 2.0;
constexpr double ComboScrollThumbMinimumPx = 24.0;
// One wheel notch (120) scrolls QApplication::wheelScrollLines() = 3 rows.
constexpr double ComboWheelDeltaPerRow = 40.0;
constexpr double PopupFramePx = 1.0;
// Ramp (MapSymbologyRampWidget): corner radius, ticks, label spacing.
constexpr double RampRadiusPx = 4.0;
constexpr double RampTickGapPx = 2.0;
constexpr double RampTickLengthPx = 4.0;
constexpr double RampLabelGapPx = 2.0;
constexpr double SwatchRadiusPx = 4.0;
constexpr double SwatchGapPx = 4.0;
constexpr double SwatchEdgePx = 2.0;
// Palette menu (EntityMapLegendHud::showPaletteMenu()): rows with margins
// 6,3,6,3 and spacing 8, a 124 px preview button with a 112 x 16 gradient
// icon, a "Flip" button; Sequential / Diverging sections, separator, Reset.
constexpr double MenuPaddingPx = 4.0;
constexpr double MenuRowMarginHorizontalPx = 6.0;
constexpr double MenuRowMarginVerticalPx = 3.0;
constexpr double MenuRowSpacingPx = 8.0;
constexpr double MenuLabelExtraWidthPx = 8.0;
constexpr double PalettePreviewWidthPx = 124.0;
#ifdef Q_OS_WASM
// WasmPopupMenu rows are taller (touch friendly).
constexpr double PalettePreviewHeightPx = 36.0;
#else
constexpr double PalettePreviewHeightPx = 26.0;
#endif
constexpr double PaletteIconWidthPx = 112.0;
constexpr double PaletteIconHeightPx = 16.0;
constexpr double MenuSectionPaddingPx = 6.0;
constexpr double MenuSeparatorHeightPx = 7.0;
constexpr double MenuActionPaddingPx = 8.0;
// Tooltip (QToolTip): text inset, placement below-right of the pointer.
constexpr double TooltipPaddingPx = 4.0;
constexpr double TooltipOffsetXPx = 2.0;
constexpr double TooltipOffsetYPx = 20.0;
constexpr double ViewportEdgePx = 2.0;
// Globe controls (map_monitor_hud_controls.cpp): slider panel padding 3,
// column margins 2,3,2,3 and spacing 1; the vertical controls and the
// underground panel 4 px apart, the compass 8 px to the right; terrain-mesh
// progress 72 x 10 with a 52 px label.
constexpr double SliderPanelPaddingPx = 3.0;
constexpr double SliderColumnMarginPx = 3.0;
constexpr double SliderColumnSpacingPx = 1.0;
constexpr double SliderGrooveWidthPx = 4.0;
constexpr double SliderHandleWidthPx = 18.0;
constexpr double SliderHandleHeightPx = 10.0;
constexpr double UndergroundPaddingPx = 4.0;
constexpr double UndergroundSpacingPx = 2.0;
constexpr double ControlsSpacingPx = 4.0;
constexpr double CompassGapPx = 8.0;
constexpr double CompassLabelSpacingPx = 3.0;
constexpr double CompassLabelPaddingPx = 6.0;
constexpr double ViewToggleSpacingPx = 8.0;
constexpr double MeshBarWidthPx = 72.0;
constexpr double MeshLabelMinimumWidthPx = 52.0;
constexpr double MeshMarginHorizontalPx = 8.0;

// A point at angle_deg clockwise from straight up, distance radius from
// the centre (screen y down): the QPainter::rotate() of the compass.
MapBgfxHudPoint rotatedPoint(double center_x, double center_y, double x, double y, double angle_deg)
{
    const double radians = angle_deg * MapBgfxHudCanvas::Pi / 180.0;
    const double cosine = std::cos(radians);
    const double sine = std::sin(radians);
    return MapBgfxHudPoint{center_x + x * cosine - y * sine, center_y + x * sine + y * cosine};
}

// QWidget compass label: "NE  45°" from the camera yaw.
QString compassHeadingText(double yaw_deg)
{
    double heading = std::fmod(-yaw_deg, 360.0);
    if (heading < 0.0)
        heading += 360.0;
    static const char *const cardinals[8] = {
        QT_TRANSLATE_NOOP("MapBgfxHud", "N"), QT_TRANSLATE_NOOP("MapBgfxHud", "NE"),
        QT_TRANSLATE_NOOP("MapBgfxHud", "E"), QT_TRANSLATE_NOOP("MapBgfxHud", "SE"),
        QT_TRANSLATE_NOOP("MapBgfxHud", "S"), QT_TRANSLATE_NOOP("MapBgfxHud", "SW"),
        QT_TRANSLATE_NOOP("MapBgfxHud", "W"), QT_TRANSLATE_NOOP("MapBgfxHud", "NW")};
    const int sector = int(std::floor((heading + 22.5) / 45.0)) % 8;
    return QStringLiteral("%1  %2°")
        .arg(QCoreApplication::translate("MapBgfxHud", cardinals[sector]))
        .arg(qRound(heading) % 360);
}

QRgb withAlpha(QRgb color, int alpha)
{
    return qRgba(qRed(color), qGreen(color), qBlue(color), alpha);
}

QRgb lighter(QRgb color, int factor)
{
    return QColor::fromRgba(color).lighter(factor).rgba();
}

QRgb darker(QRgb color, int factor)
{
    return QColor::fromRgba(color).darker(factor).rgba();
}

double snap(double value, double ratio)
{
    return std::round(value * ratio) / ratio;
}

// Text run with its layout origin at (x, y), snapped to the physical grid.
void drawText(MapBgfxHudCanvas *canvas, MapBgfxHudTextCache *cache, double x, double y,
              const QString &text, const QFont &font, QRgb color)
{
    if (text.isEmpty())
        return;
    const double ratio = cache->devicePixelRatio();
    canvas->sprite(snap(x, ratio), snap(y, ratio), cache->text(text, font), color);
}

// Normalized Web Mercator world -> WGS84 degrees (inverse of worldFromWgs84).
void wgs84FromWorld(double world_x, double world_y, double *longitude_deg, double *latitude_deg)
{
    *longitude_deg = world_x * 360.0 - 180.0;
    *latitude_deg = std::atan(std::sinh(MapBgfx2d::Pi * (1.0 - 2.0 * world_y)))
        / MapBgfx2d::DegreesToRadians;
}

bool rampFinite(const MapBgfxHud::LegendRamp &ramp)
{
    return std::isfinite(ramp.minimum) && std::isfinite(ramp.maximum);
}

// MapSymbologyRampWidget: "uniform" when min and max are (fuzzy) equal.
bool rampUniform(const MapBgfxHud::LegendRamp &ramp)
{
    return rampFinite(ramp) && qFuzzyCompare(ramp.minimum + 1.0, ramp.maximum + 1.0);
}
}

MapBgfxHud::Palette MapBgfxHud::Palette::fromQPalette(const QPalette &palette)
{
    Palette result;
    result.panel = withAlpha(palette.color(QPalette::Window).rgb(), 220);
    result.border = palette.color(QPalette::Mid).rgb();
    result.text = palette.color(QPalette::Text).rgb();
    result.button = palette.color(QPalette::Button).rgb();
    result.button_text = palette.color(QPalette::ButtonText).rgb();
    result.disabled_text = palette.color(QPalette::Disabled, QPalette::ButtonText).rgb();
    result.highlight = palette.color(QPalette::Highlight).rgb();
    result.highlighted_text = palette.color(QPalette::HighlightedText).rgb();
    result.window = palette.color(QPalette::Window).rgb();
    result.base = palette.color(QPalette::Base).rgb();
    result.alternate_base = palette.color(QPalette::AlternateBase).rgb();
    result.tooltip = palette.color(QPalette::ToolTipBase).rgb();
    result.tooltip_text = palette.color(QPalette::ToolTipText).rgb();
    return result;
}

void MapBgfxHud::setFont(const QFont &font)
{
    this->font = font;
    this->bold_font = font;
    this->bold_font.setBold(true);
    this->scale_font = font;
    this->scale_font.setPixelSize(ScaleLabelPixelSize);
    // MapSymbologyRampWidget: tick labels 3 pt smaller (at least 6 pt), the
    // hover value bold and 1 pt larger.
    this->legend_label_font = font;
    this->legend_value_font = this->bold_font;
    if (font.pointSizeF() > 0.0)
    {
        this->legend_label_font.setPointSizeF(std::max(6.0, font.pointSizeF() - 3.0));
        this->legend_value_font.setPointSizeF(font.pointSizeF() + 1.0);
    }
    else if (font.pixelSize() > 0)
    {
        // Pixel-sized application font: 3 pt are 4 px at 96 dpi.
        this->legend_label_font.setPixelSize(std::max(8, font.pixelSize() - 4));
        this->legend_value_font.setPixelSize(font.pixelSize() + 1);
    }
}

void MapBgfxHud::setVehicleMenuImages(const QImage &sherp, const QImage &motorbike, const QImage &buggy,
                                     const QImage &desert_buggy)
{
    this->sherp_menu_image = sherp;
    this->motorbike_menu_image = motorbike;
    this->buggy_menu_image = buggy;
    this->desert_buggy_menu_image = desert_buggy;
}

void MapBgfxHud::setVehicleMenu(bool open, bool failed)
{
    if (this->vehicle_menu_open != open)
    {
        // The last frame's buttons must not answer clicks after closing or
        // before the menu has actually been drawn again.
        this->hit_boxes.clear();
        this->blocking_panels.clear();
        this->armed = Target();
        this->hovered = Target();
        this->press_consumed = false;
    }
    if (!open)
        this->open_person = this->open_animations = -1;
    this->vehicle_menu_open = open;
    this->vehicle_spawn_failed = failed;
    this->vehicle_interaction_failed = false;
    this->vehicle_entrance_preview_failed = false;
}

void MapBgfxHud::setPersonMenu(bool open, const QString &name, PersonChoice now)
{
    if (this->person_menu_open != open)
    {
        this->hit_boxes.clear();
        this->blocking_panels.clear();
        this->armed = Target();
        this->hovered = Target();
        this->press_consumed = false;
    }
    if (!open)
        this->open_animations = -1;
    this->person_menu_open = open;
    this->person_menu_name = name;
    this->person_menu_now = now;
}

void MapBgfxHud::setImages(const QImage &crosshair, const QImage &fullscreen,
                           const QImage &fullscreen_exit, const QImage &zoom_in, const QImage &zoom_out)
{
    this->crosshair_image = crosshair;
    this->fullscreen_image = fullscreen;
    this->fullscreen_exit_image = fullscreen_exit;
    this->zoom_in_image = zoom_in;
    this->zoom_out_image = zoom_out;
}

void MapBgfxHud::setGps(bool valid, double longitude_deg, double latitude_deg)
{
    this->gps_valid = valid && std::isfinite(longitude_deg) && std::isfinite(latitude_deg);
    this->gps_longitude_deg = longitude_deg;
    this->gps_latitude_deg = latitude_deg;
}

void MapBgfxHud::setDownloadActivity(int tiles_active, int tiles_queued,
                                     int terrain_active, int terrain_queued)
{
    this->tiles_active = std::max(0, tiles_active);
    this->tiles_queued = std::max(0, tiles_queued);
    this->terrain_active = std::max(0, terrain_active);
    this->terrain_queued = std::max(0, terrain_queued);
    // Fresh numbers re-enable a clicked Cancel (QWidget HUD: updatePanel()).
    this->tiles_cancel_pending = false;
    this->terrain_cancel_pending = false;
}

void MapBgfxHud::setViewMode(bool two_d, bool globe_available)
{
    this->two_d = two_d;
    this->globe_available = globe_available;
}

void MapBgfxHud::setGlobe(const Globe &globe)
{
    this->globe = globe;
    // Without the globe there is no panel to fade out.
    if (!globe.visible)
    {
        this->mesh_busy_since_s = -1.0;
        this->mesh_idle_since_s = -1.0;
        this->mesh_panel_shown = false;
    }
}

void MapBgfxHud::updateMeshPanel(double time_s)
{
    if (this->globe.visible && this->globe.mesh_active)
    {
        this->mesh_idle_since_s = -1.0;
        if (this->mesh_busy_since_s < 0.0)
            this->mesh_busy_since_s = time_s;
        if (time_s - this->mesh_busy_since_s >= MeshPanelShowDelayS)
            this->mesh_panel_shown = true;
        return;
    }
    this->mesh_busy_since_s = -1.0;
    if (!this->mesh_panel_shown)
        return;
    if (this->mesh_idle_since_s < 0.0)
        this->mesh_idle_since_s = time_s;
    if (time_s - this->mesh_idle_since_s >= MeshPanelHideDelayS)
    {
        this->mesh_panel_shown = false;
        this->mesh_idle_since_s = -1.0;
    }
}

QVector<MapBgfxHud::Command> MapBgfxHud::takeCommands()
{
    QVector<Command> commands;
    commands.swap(this->pending_commands);
    return commands;
}

void MapBgfxHud::setFullscreen(bool active)
{
    this->fullscreen_active = active;
}

void MapBgfxHud::setJoystick(const QPointF &deflection, bool active)
{
    this->joystick_deflection = deflection;
    this->joystick_active = active;
}

void MapBgfxHud::languageChanged()
{
    // The next draw resolves tr() calls again and measures the new strings.
    // Only the tooltip delay is restarted; do not discard popup selection,
    // pressed targets, navigation state or the text atlas.
    this->tooltip_since_s = -1.0;
    this->tooltip_waiting = false;
}

double MapBgfxHud::LegendRamp::valueAt(double fraction) const
{
    if (logarithmic && minimum >= 0 && maximum >= minimum)
        return std::expm1(std::log1p(minimum) + (std::log1p(maximum)-std::log1p(minimum))*fraction);
    return minimum + (maximum-minimum)*fraction;
}

void MapBgfxHud::setLegend(const Legend &legend)
{
    this->legend_content = legend;
    for (LegendGroup &group : this->legend_content.groups)
    {
        // Items and values are parallel lists; never index past either.
        const qsizetype count = std::min(group.items.size(), group.values.size());
        group.items.resize(count);
        group.values.resize(count);
        group.current = count > 0 ? std::clamp(group.current, 0, int(count) - 1) : 0;
    }
    if (!this->legend_content.visible)
    {
        closePopup();
        return;
    }
    if (this->open_combo >= 0 && this->legend_content.groups[std::size_t(this->open_combo)].items.size() < 2)
        this->open_combo = -1;
    // The palette menu belongs to a ramp: it closes when the ramp goes.
    if (this->open_palette_menu >= 0
        && !this->legend_content.groups[std::size_t(this->open_palette_menu)].ramp.visible)
    {
        this->open_palette_menu = -1;
    }
}

void MapBgfxHud::build(MapBgfxHudCanvas *canvas, MapBgfxHudTextCache *cache,
                       const FrameInputs &inputs, const Palette &palette)
{
    this->right_to_left = inputs.layout_direction == Qt::RightToLeft;
    updateMeshPanel(inputs.time_s);
    // First-run globe controls card: the timer runs while the globe shows.
    if (this->help_open && this->help_auto_close_s > 0.0 && this->globe.visible)
    {
        if (this->help_close_at_s < 0.0)
            this->help_close_at_s = inputs.time_s + this->help_auto_close_s;
        else if (inputs.time_s >= this->help_close_at_s)
        {
            this->help_open = false;
            this->help_auto_close_s = 0.0;
            this->help_close_at_s = -1.0;
        }
    }
    cache->beginFrame();
    canvas->clear();
    buildOnce(canvas, cache, inputs, palette);
    if (cache->evictedSinceFrameStart())
    {
        // The atlas was cleared mid-build: rebuild against the refilled atlas.
        cache->beginFrame();
        canvas->clear();
        buildOnce(canvas, cache, inputs, palette);
    }
}

double MapBgfxHud::buttonHeight(MapBgfxHudTextCache *cache) const
{
    return std::ceil(cache->measure(QStringLiteral("Ag"), this->font).height()
                     + 2.0 * ButtonPaddingVerticalPx);
}

double MapBgfxHud::buttonWidth(MapBgfxHudTextCache *cache, const QString &label) const
{
    return std::ceil(cache->measure(label, this->font).width() + 2.0 * ButtonPaddingHorizontalPx);
}

void MapBgfxHud::addHitBox(const MapBgfxHudRect &rect, const Target &target, bool enabled,
                           Cursor cursor, const QString &tooltip)
{
    HitBox box;
    box.rect = rect;
    box.target = target;
    box.enabled = enabled;
    box.cursor = cursor;
    box.tooltip = tooltip;
    this->hit_boxes.append(box);
}

void MapBgfxHud::drawPanel(MapBgfxHudCanvas *canvas, const MapBgfxHudRect &rect,
                           const Palette &palette)
{
    canvas->fillRoundedRect(rect, PanelRadiusPx, palette.panel);
    canvas->strokeRoundedRect(rect, PanelRadiusPx, 1.0, palette.border);
    this->blocking_panels.append(rect);
}

void MapBgfxHud::drawButton(MapBgfxHudCanvas *canvas, MapBgfxHudTextCache *cache,
                            const MapBgfxHudRect &rect, const QString &label, const Target &target,
                            bool enabled, bool checked, const Palette &palette,
                            const QString &tooltip)
{
    QRgb fill = palette.button;
    QRgb text_color = enabled ? palette.button_text : palette.disabled_text;
    if (checked)
    {
        fill = palette.highlight;
        text_color = palette.highlighted_text;
    }
    else if (enabled && this->armed == target && this->hovered == target)
    {
        fill = darker(palette.button, 112);
    }
    else if (enabled && this->hovered == target)
    {
        fill = lighter(palette.button, 106);
    }
    canvas->fillRoundedRect(rect, ButtonRadiusPx, fill);
    canvas->strokeRoundedRect(rect, ButtonRadiusPx, 1.0, palette.border);
    if (!label.isEmpty())
    {
        const QSizeF size = cache->measure(label, this->font);
        drawText(canvas, cache, rect.x + 0.5 * (rect.width - size.width()),
                 rect.y + 0.5 * (rect.height - size.height()), label, this->font, text_color);
    }
    addHitBox(rect, target, enabled, Cursor::PointingHand, tooltip);
}

double MapBgfxHud::downloadPanel(MapBgfxHudCanvas *canvas, MapBgfxHudTextCache *cache,
                                 double x, double y, const QString &title, int active,
                                 int queued, Element cancel, bool cancel_pending, double time_s,
                                 const Palette &palette)
{
    const QString label = tr("%n active", nullptr, active)
        + (queued > 0 ? tr(" · %n queued", nullptr, queued) : QString());
    const QString cancel_text = tr("Cancel");
    const QSizeF title_size = cache->measure(title, this->bold_font);
    const QSizeF label_size = cache->measure(label, this->font);
    const double label_width = std::max(DownloadLabelMinimumWidthPx, std::ceil(label_size.width()));
    const double cancel_width = buttonWidth(cache, cancel_text);
    const double content_height = std::max({title_size.height(), label_size.height(),
                                            BusyBarHeightPx, buttonHeight(cache)});
    const double width = std::ceil(DownloadMarginLeftPx + title_size.width() + DownloadSpacingPx
        + BusyBarWidthPx + DownloadSpacingPx + label_width + DownloadSpacingPx + cancel_width
        + DownloadMarginRightPx);
    if (canvas == nullptr)
        return width;

    const double height = std::ceil(content_height + 2.0 * DownloadMarginVerticalPx);
    const MapBgfxHudRect panel{x, y, width, height};
    drawPanel(canvas, panel, palette);
    const double ratio = cache->devicePixelRatio();
    const std::function<double(double, double)> item_x =
        [this, &panel](double left_to_right_x, double item_width)
    {
        return this->right_to_left
            ? panel.right() - (left_to_right_x - panel.x) - item_width : left_to_right_x;
    };

    double cursor = x + DownloadMarginLeftPx;
    drawText(canvas, cache, item_x(cursor, title_size.width()),
             y + 0.5 * (height - title_size.height()), title, this->bold_font, palette.text);
    cursor += title_size.width() + DownloadSpacingPx;

    // Indeterminate busy bar (QProgressBar range 0..0): a chunk sweeping
    // back and forth over a dim track.
    const MapBgfxHudRect track{snap(item_x(cursor, BusyBarWidthPx), ratio),
                               snap(y + 0.5 * (height - BusyBarHeightPx), ratio),
                               BusyBarWidthPx, BusyBarHeightPx};
    canvas->fillRoundedRect(track, 2.0, withAlpha(palette.border, 110));
    const double chunk_width = 0.4 * BusyBarWidthPx;
    const double phase = std::fmod(std::max(0.0, time_s) * 0.8, 2.0);
    const double travel = phase < 1.0 ? phase : 2.0 - phase;
    canvas->fillRoundedRect(MapBgfxHudRect{track.x + travel * (BusyBarWidthPx - chunk_width),
                                           track.y, chunk_width, BusyBarHeightPx},
                            2.0, palette.highlight);
    cursor += BusyBarWidthPx + DownloadSpacingPx;

    drawText(canvas, cache, item_x(cursor, label_width)
                 + (this->right_to_left ? label_width - label_size.width() : 0.0),
             y + 0.5 * (height - label_size.height()), label, this->font, palette.text);
    cursor += label_width + DownloadSpacingPx;

    const double button_height = buttonHeight(cache);
    drawButton(canvas, cache,
               MapBgfxHudRect{snap(item_x(cursor, cancel_width), ratio),
                              snap(y + 0.5 * (height - button_height), ratio),
                              cancel_width, button_height},
               cancel_text, Target{cancel, -1, -1}, !cancel_pending, false, palette);
    return width;
}

void MapBgfxHud::scaleBar(MapBgfxHudCanvas *canvas, MapBgfxHudTextCache *cache,
                          const FrameInputs &inputs, const Palette &palette)
{
    if (!inputs.two_d || !this->scale_provider || !(inputs.camera.world_pixels > 0.0))
        return;
    const double viewport_width = inputs.viewport.width();
    const double viewport_height = inputs.viewport.height();
    // Sample like MapMonitorScaleHudWidget: a horizontal line of the maximum
    // bar width through the viewport centre, from the continuous camera.
    const double maximum_bar_width = ScaleWidthPx - 2.0 * ScalePaddingPx;
    const double sample_y = std::floor(0.5 * viewport_height);
    const double sample_x = std::max(0.0, std::floor(0.5 * (viewport_width - maximum_bar_width)));
    const MapBgfx2d::Camera &camera = inputs.camera;
    const std::function<void(double, double *, double *)> to_wgs84 =
        [&camera, viewport_width, viewport_height, sample_y](double screen_x, double *longitude,
                                                             double *latitude)
    {
        const double world_x = camera.center.x + (screen_x - 0.5 * viewport_width) / camera.world_pixels;
        const double world_y = camera.center.y + (sample_y - 0.5 * viewport_height) / camera.world_pixels;
        wgs84FromWorld(world_x, world_y, longitude, latitude);
    };
    double lon0 = 0.0;
    double lat0 = 0.0;
    double lon1 = 0.0;
    double lat1 = 0.0;
    to_wgs84(sample_x, &lon0, &lat0);
    to_wgs84(sample_x + maximum_bar_width, &lon1, &lat1);
    const ScaleBar scale = this->scale_provider(lon0, lat0, lon1, lat1, maximum_bar_width);
    const double scale_x = this->right_to_left
        ? std::max(MarginPx, viewport_width - ScaleWidthPx - MarginPx) : MarginPx;
    this->bottom_controls_width = MarginPx + ScaleWidthPx;
    drawScalePanel(canvas, cache, scale_x,
                   std::max(MarginPx, viewport_height - ScaleHeightPx - MarginPx), scale, palette);
}

void MapBgfxHud::drawScalePanel(MapBgfxHudCanvas *canvas, MapBgfxHudTextCache *cache, double x, double y,
                                const ScaleBar &scale, const Palette &palette)
{
    if (!scale.valid || !(scale.width_px > 0.0))
        return;
    const double maximum_bar_width = ScaleWidthPx - 2.0 * ScalePaddingPx;
    const MapBgfxHudRect panel{x, y, ScaleWidthPx, ScaleHeightPx};
    canvas->fillRoundedRect(panel, PanelRadiusPx, palette.panel);
    canvas->strokeRoundedRect(panel, PanelRadiusPx, 1.0, palette.border);
    // Not blocking: the QWidget scale HUD is transparent for mouse events.

    const QSizeF label_size = cache->measure(scale.label, this->scale_font);
    drawText(canvas, cache, panel.x + 0.5 * (ScaleWidthPx - label_size.width()),
             panel.y + 2.0 + 0.5 * (18.0 - label_size.height()), scale.label, this->scale_font,
             palette.text);

    const double bar_width = std::clamp(std::round(scale.width_px), 1.0, maximum_bar_width);
    const double left = panel.x + std::floor(0.5 * (ScaleWidthPx - bar_width));
    const double right = left + bar_width;
    const double bottom = panel.y + ScaleHeightPx - ScalePaddingPx;
    const double top = bottom - ScaleTickHeightPx;
    canvas->line(left - 1.0, bottom, right + 1.0, bottom, 2.0, palette.text);
    canvas->line(left, top, left, bottom + 1.0, 2.0, palette.text);
    canvas->line(right, top, right, bottom + 1.0, 2.0, palette.text);
}

namespace
{
const QString HintSeparator = QStringLiteral(" \u00b7 ");

// Appends "key: what it does" unless the key is unassigned.
void addHint(QStringList &hints, const QString &hint, const QString &key)
{
    if (!key.isEmpty())
        hints.append(hint.arg(key));
}

QString keyName(const QString &key)
{
    for (const char *name : {QT_TRANSLATE_NOOP("MapBgfxHud", "Shift"), QT_TRANSLATE_NOOP("MapBgfxHud", "Ctrl"),
                             QT_TRANSLATE_NOOP("MapBgfxHud", "Space"), QT_TRANSLATE_NOOP("MapBgfxHud", "Esc")})
        if (key == QLatin1String(name))
            return QCoreApplication::translate("MapBgfxHud", name);
    return key;
}
}

void MapBgfxHud::menuCard(MapBgfxHudCanvas *canvas, MapBgfxHudTextCache *cache, const MapBgfxHudRect &card,
                          double label_height, const QString &key, const QImage &picture, const QString &label,
                          const Target &target, const Palette &palette)
{
    const bool hovered = this->hovered == target;
    const double picture_height = card.height - label_height - 6.0;
    canvas->fillRoundedRect(card, ButtonRadiusPx, hovered ? lighter(palette.button, 106) : palette.button);
    if (!picture.isNull())
    {
        QSizeF size(picture.size());
        size.scale(card.width - 6.0, picture_height - 3.0, Qt::KeepAspectRatio);
        const MapBgfxHudSprite sprite = cache->image(key, picture, size);
        canvas->sprite(card.x + (card.width - size.width()) * 0.5,
                       card.y + 3.0 + (picture_height - 3.0 - size.height()) * 0.5, sprite, 0xffffffffu);
    }
    const QString text = QFontMetricsF(this->bold_font).elidedText(label, Qt::ElideRight, std::max(1, int(card.width - 6.0)));
    const QSizeF size = cache->measure(text, this->bold_font);
    drawText(canvas, cache, card.x + (card.width - size.width()) * 0.5,
             card.y + picture_height + (label_height - size.height()) * 0.5 + 3.0, text, this->bold_font, palette.button_text);
    canvas->strokeRoundedRect(card, ButtonRadiusPx, hovered ? 2.0 : 1.0, hovered ? palette.highlight : palette.border);
    addHitBox(card, target, true, Cursor::PointingHand);
}

void MapBgfxHud::personMenu(MapBgfxHudCanvas *canvas, MapBgfxHudTextCache *cache, const FrameInputs &inputs,
                            const Palette &palette)
{
    const std::array<std::pair<PersonChoice, QString>, 5> choices{{{PersonChoice::Stand, tr("Stand here")}, {PersonChoice::Place, tr("Place")},
        {PersonChoice::Roam, tr("Move freely")}, {PersonChoice::Follow, tr("Follow me")}, {PersonChoice::Remove, tr("Remove")}}};
    const double button_height = buttonHeight(cache) + 6.0;
    const QString name = personName(this->person_menu_name);
    const QSizeF title_size = cache->measure(name, this->bold_font);
    double button_width = std::ceil(title_size.width());
    for (const std::pair<PersonChoice, QString> &choice : choices)
        button_width = std::max(button_width, buttonWidth(cache, choice.second) + 24.0);
    button_width = std::max(button_width, animationButtonWidth(cache));
    const double animations_height = animationButtons(nullptr, cache, 0.0, 0.0, button_width, true, palette);
    const double title_height = std::ceil(title_size.height()) + ControlsSpacingPx;
    const double width = button_width + 2.0 * FramePaddingPx;
    const double height = title_height + 2.0 * FramePaddingPx + double(choices.size()) * button_height + double(choices.size() - 1) * ControlsSpacingPx
        + (animations_height > 0.0 ? 2.0 * ControlsSpacingPx + animations_height : 0.0);
    const MapBgfxHudRect panel{std::floor(0.5 * (inputs.viewport.width() - width)),
                               std::max(MarginPx, std::floor(0.5 * (inputs.viewport.height() - height))), width, height};
    drawPanel(canvas, panel, palette);
    drawText(canvas, cache, panel.x + 0.5 * (width - title_size.width()), panel.y + FramePaddingPx,
             name, this->bold_font, palette.text);
    double y = panel.y + FramePaddingPx + title_height;
    for (const std::pair<PersonChoice, QString> &choice : choices)
    {
        drawButton(canvas, cache, MapBgfxHudRect{panel.x + FramePaddingPx, y, button_width, button_height}, choice.second,
                   Target{Element::PersonChoice, -1, int(choice.first)}, true,
                   choice.first == this->person_menu_now && choice.first != PersonChoice::Remove, palette);
        y += button_height + ControlsSpacingPx;
    }
    if (animations_height > 0.0)
        animationButtons(canvas, cache, panel.x + FramePaddingPx, y + ControlsSpacingPx, button_width, true, palette);
    animationPopup(canvas, cache, inputs, palette);
}

QString MapBgfxHud::animationGroupName(const QString &name)
{
    return name == QStringLiteral("Dances") ? tr("Dances") : name == QStringLiteral("Gestures") ? tr("Gestures")
        : name == QStringLiteral("Poses") ? tr("Poses") : name;
}

bool MapBgfxHud::animationPlaying() const
{
    return std::any_of(this->animations.begin(), this->animations.end(), [](const AnimationGroup &group) { return group.playing >= 0; });
}

double MapBgfxHud::animationButtonWidth(MapBgfxHudTextCache *cache) const
{
    double width = 0.0;
    for (const AnimationGroup &group : this->animations)
        width = std::max(width, buttonWidth(cache, animationGroupName(group.name) + QStringLiteral(" \u25be")) + 24.0);
    return this->animations.isEmpty() ? 0.0 : std::max(width, buttonWidth(cache, tr("Stop animation")) + 24.0);
}

void MapBgfxHud::setEyeHeight(double fraction, const QString &value, const QString &widest)
{
    this->eye_height_fraction = std::clamp(fraction, 0.0, 1.0);
    this->eye_height_value = value;
    this->eye_height_widest = widest;
}

double MapBgfxHud::eyeHeightFraction(double x) const
{
    const MapBgfxHudRect &track = this->eye_height_track;
    const double travel = track.width - SliderHandleHeightPx;
    if (!(travel > 0.0))
        return 0.0;
    const double along = std::clamp((x - track.x - 0.5 * SliderHandleHeightPx) / travel, 0.0, 1.0);
    return this->right_to_left ? 1.0 - along : along;
}

void MapBgfxHud::frameRatePanel(MapBgfxHudCanvas *canvas, MapBgfxHudTextCache *cache, const FrameInputs &inputs, const Palette &palette)
{
    if (!this->frame_rate_shown || !this->frame_rate)
        return;
    const QLocale locale;
    const std::function<QString(double, double)> times = [&locale](double average_ms, double slowest_ms)
    {
        return tr("%1 ms, slowest %2 ms").arg(locale.toString(average_ms, 'f', 1), locale.toString(slowest_ms, 'f', 1));
    };
    const QString rate = tr("%1 frames/s").arg(locale.toString(qRound(this->frame_rate->frames_per_second)));
    const QString detail = times(this->frame_rate->average_ms, this->frame_rate->slowest_ms);
    const QSizeF rate_size = cache->measure(rate, this->bold_font), detail_size = cache->measure(detail, this->font);
    // As wide as longer numbers need: the panel must not twitch with them.
    const double width = std::ceil(std::max({rate_size.width(), detail_size.width(), cache->measure(times(888.8, 888.8), this->font).width()})
                                   + 2.0 * FramePaddingPx);
    const double height = std::ceil(rate_size.height() + detail_size.height() + 2.0 * FramePaddingPx + 3.0);
    // The bottom right: title and menu are at the top, the small map at the left.
    const MapBgfxHudRect panel{std::floor(inputs.viewport.width() - MarginPx - width),
                               std::floor(inputs.viewport.height() - MarginPx - height), width, height};
    canvas->fillRoundedRect(panel, PanelRadiusPx, palette.panel);
    canvas->strokeRoundedRect(panel, PanelRadiusPx, 1.0, palette.border);
    drawText(canvas, cache, panel.x + 0.5 * (width - rate_size.width()), panel.y + FramePaddingPx, rate, this->bold_font, palette.text);
    drawText(canvas, cache, panel.x + 0.5 * (width - detail_size.width()), panel.y + FramePaddingPx + rate_size.height() + 3.0,
             detail, this->font, palette.text);
}

double MapBgfxHud::viewSection(MapBgfxHudCanvas *canvas, MapBgfxHudTextCache *cache, double x, double y, double width,
                               const Palette &palette)
{
    struct Button
    {
        QString label;
        Element element;
        bool checked;
        QString tooltip;
        double width;
    };
    Button buttons[] = {
        {tr("Panini projection"), Element::PaniniToggle, this->panini_projection, tr("A wider view without stretched edges"), 0.0},
        {tr("Smooth terrain (experimental)"), Element::SmoothTerrainToggle, this->smooth_terrain,
         tr("Rounds the terrain around you between the measured heights.\nIt adds no real detail; feet and wheels follow it"), 0.0},
        {tr("Frame rate"), Element::FrameRateToggle, this->frame_rate_shown,
         tr("Shows how many pictures per second are drawn and how long they take"), 0.0}};
    const QString heading = tr("View"), label = tr("Eye height");
    const QSizeF heading_size = cache->measure(heading, this->bold_font);
    const double top = std::ceil(heading_size.height()) + 4.0, row = buttonHeight(cache), gap = 16.0;
    // As many buttons in a line as fit.
    struct Line
    {
        int first = 0;
        int count = 0;
        double width = 0.0;
    };
    QVector<Line> lines{Line()};
    for (int i = 0; i < int(std::size(buttons)); ++i)
    {
        buttons[i].width = std::min(width, buttonWidth(cache, buttons[i].label) + 16.0);
        if (lines.back().count > 0 && lines.back().width + ControlsSpacingPx + buttons[i].width > width)
            lines.append(Line{i, 0, 0.0});
        lines.back().width += buttons[i].width + (lines.back().count > 0 ? ControlsSpacingPx : 0.0);
        ++lines.back().count;
    }
    // Then name, slider and value; the slider takes what is left beside the last
    // buttons, up to a handy length, and where that is too little it goes below them.
    const bool slider = !this->eye_height_value.isEmpty();
    const QSizeF label_size = cache->measure(label, this->font), value_size = cache->measure(this->eye_height_value, this->font);
    const double value_width = std::max(value_size.width(), cache->measure(this->eye_height_widest, this->font).width());
    const double slider_width = label_size.width() + 8.0 + 8.0 + value_width;
    constexpr double ShortestTrackPx = 100.0, LongestTrackPx = 220.0;
    const bool below = slider && lines.back().width + gap + slider_width + ShortestTrackPx > width;
    const double rows = double(lines.size()) + (below ? 1.0 : 0.0);
    const double total = top + rows * row + (rows - 1.0) * ControlsSpacingPx;
    if (canvas == nullptr)
        return total;
    drawText(canvas, cache, x + 0.5 * (width - heading_size.width()), y, heading, this->bold_font, palette.text);
    y += top;
    double fixed = 0.0, track_width = 0.0, start = 0.0;
    const std::function<double(double, double)> place = [this, &start, &fixed, &track_width](double from, double wide)
    {
        return this->right_to_left ? start + fixed + track_width - from - wide : start + from;
    };
    for (int i = 0; i < int(lines.size()); ++i)
    {
        const Line &line = lines.at(i);
        const bool beside = slider && !below && i + 1 == int(lines.size());
        fixed = line.width + (beside ? gap + slider_width : 0.0);
        track_width = beside ? std::clamp(width - fixed, 40.0, LongestTrackPx) : 0.0;
        start = std::floor(x + 0.5 * (width - fixed - track_width));
        double from = 0.0;
        for (int k = line.first; k < line.first + line.count; ++k)
        {
            const Button &button = buttons[k];
            drawButton(canvas, cache, MapBgfxHudRect{place(from, button.width), y, button.width, row}, button.label,
                       Target{button.element, -1, 0}, true, button.checked, palette, button.tooltip);
            from += button.width + ControlsSpacingPx;
        }
        if (i + 1 < int(lines.size()))
            y += row + ControlsSpacingPx;
    }
    if (!slider)
        return total;
    double from = lines.back().width + gap;
    if (below)
    {
        y += row + ControlsSpacingPx;
        from = 0.0;
        fixed = slider_width;
        track_width = std::clamp(width - fixed, 40.0, LongestTrackPx);
        start = std::floor(x + 0.5 * (width - fixed - track_width));
    }
    drawText(canvas, cache, place(from, label_size.width()), y + 0.5 * (row - label_size.height()), label, this->font, palette.text);
    from += label_size.width() + 8.0;
    const MapBgfxHudRect track{place(from, track_width), y, track_width, row};
    this->eye_height_track = track;
    const double middle = std::round(y + 0.5 * row);
    canvas->fillRoundedRect(MapBgfxHudRect{track.x + 0.5 * SliderHandleHeightPx, middle - 0.5 * SliderGrooveWidthPx,
                                           track_width - SliderHandleHeightPx, SliderGrooveWidthPx}, 2.0, withAlpha(palette.border, 160));
    const Target target{Element::EyeHeightSlider, -1, 0};
    const double along = this->right_to_left ? 1.0 - this->eye_height_fraction : this->eye_height_fraction;
    const double handle_height = std::min(row, SliderHandleWidthPx);
    const MapBgfxHudRect handle{track.x + along * (track_width - SliderHandleHeightPx), middle - 0.5 * handle_height,
                                SliderHandleHeightPx, handle_height};
    canvas->fillRoundedRect(handle, ButtonRadiusPx, this->armed == target ? palette.highlight
        : this->hovered == target ? lighter(palette.button, 106) : palette.button);
    canvas->strokeRoundedRect(handle, ButtonRadiusPx, 1.0, palette.border);
    addHitBox(track, target, true, Cursor::Arrow, tr("Height of the eyes above the ground. The player character grows with it.\nRight click: back to the usual height"));
    from += track_width + 8.0;
    drawText(canvas, cache, place(from, value_size.width()), y + 0.5 * (row - value_size.height()), this->eye_height_value,
             this->font, palette.text);
    return total;
}

double MapBgfxHud::animationButtons(MapBgfxHudCanvas *canvas, MapBgfxHudTextCache *cache, double x, double y, double width, bool stacked,
                                    const Palette &palette)
{
    if (this->animations.isEmpty())
        return 0.0;
    const QString heading = stacked ? tr("Animations") : tr("Animations of the player character");
    const QSizeF heading_size = cache->measure(heading, this->bold_font);
    if (canvas != nullptr)
        drawText(canvas, cache, x + 0.5 * (width - heading_size.width()), y, heading, this->bold_font, palette.text);
    const double button_height = buttonHeight(cache) + (stacked ? 6.0 : 0.0);
    const int count = int(this->animations.size()) + (animationPlaying() ? 1 : 0);
    const double button_width = stacked ? width : std::min(width, animationButtonWidth(cache));
    const int per_row = stacked ? 1 : std::clamp(int((width + ControlsSpacingPx) / (button_width + ControlsSpacingPx)), 1, count);
    const int rows = (count + per_row - 1) / per_row;
    const double top = y + std::ceil(heading_size.height()) + 4.0;
    for (int i = 0; canvas != nullptr && i < count; ++i)
    {
        const int row = i / per_row, in_row = std::min(per_row, count - row * per_row);
        const int column = this->right_to_left ? in_row - 1 - i % per_row : i % per_row;
        const double row_width = in_row * button_width + (in_row - 1) * ControlsSpacingPx;
        const MapBgfxHudRect rect{std::floor(x + 0.5 * (width - row_width) + column * (button_width + ControlsSpacingPx)),
                                  top + row * (button_height + ControlsSpacingPx), button_width, button_height};
        if (i == int(this->animations.size()))
            drawButton(canvas, cache, rect, tr("Stop animation"), Target{Element::AnimationStop, -1, 0}, true, false, palette);
        else
            drawButton(canvas, cache, rect, animationGroupName(this->animations.at(i).name) + QStringLiteral(" \u25be"),
                       Target{Element::AnimationGroup, -1, i}, true, this->animations.at(i).playing >= 0 || this->open_animations == i, palette);
    }
    return top - y + rows * button_height + (rows - 1) * ControlsSpacingPx;
}

void MapBgfxHud::animationPopup(MapBgfxHudCanvas *canvas, MapBgfxHudTextCache *cache, const FrameInputs &inputs,
                                const Palette &palette)
{
    if (this->open_animations >= int(this->animations.size()))
        this->open_animations = -1;
    if (this->open_animations < 0)
        return;
    const AnimationGroup &group = this->animations.at(this->open_animations);
    const int count = std::min(int(group.animations.size()), AnimationsPerGroup);
    if (count == 0)
        return;
    const double button_height = buttonHeight(cache) + 6.0;
    double button_width = 0.0;
    for (const QString &title : group.animations)
        button_width = std::max(button_width, buttonWidth(cache, title) + 16.0);
    // As many columns as it takes, a few more entries than are comfortable in one.
    constexpr int Comfortable = 10;
    const int fitting = std::max(1, int((inputs.viewport.height() - 2.0 * (MarginPx + FramePaddingPx) + ControlsSpacingPx) / (button_height + ControlsSpacingPx)));
    const int rows_most = std::min(fitting, Comfortable), columns = (count + rows_most - 1) / rows_most, rows = (count + columns - 1) / columns;
    const double outer_width = columns * button_width + (columns - 1) * ControlsSpacingPx + 2.0 * FramePaddingPx;
    const double outer_height = rows * button_height + (rows - 1) * ControlsSpacingPx + 2.0 * FramePaddingPx;
    const MapBgfxHudRect menu{
        std::floor(std::clamp(this->open_animations_at.x() - (this->right_to_left ? outer_width : 0.0), 0.0,
                              std::max(0.0, double(inputs.viewport.width()) - outer_width))),
        std::floor(std::clamp(this->open_animations_at.y(), 0.0, std::max(0.0, double(inputs.viewport.height()) - outer_height))),
        outer_width, outer_height};
    canvas->fillRoundedRect(menu, ButtonRadiusPx, palette.window);
    canvas->strokeRoundedRect(menu, ButtonRadiusPx, PopupFramePx, palette.border);
    addHitBox(menu, Target{Element::Popup, this->open_animations, PopupAnimations}, true, Cursor::Arrow);
    for (int i = 0; i < count; ++i)
    {
        const int column = this->right_to_left ? columns - 1 - i / rows : i / rows;
        drawButton(canvas, cache, MapBgfxHudRect{menu.x + FramePaddingPx + column * (button_width + ControlsSpacingPx),
                       menu.y + FramePaddingPx + (i % rows) * (button_height + ControlsSpacingPx), button_width, button_height},
                   group.animations.at(i), Target{Element::Animation, -1, this->open_animations * AnimationsPerGroup + i}, true,
                   i == group.playing, palette);
    }
}

void MapBgfxHud::personPopup(MapBgfxHudCanvas *canvas, MapBgfxHudTextCache *cache, const FrameInputs &inputs,
                             const Palette &palette)
{
    if (this->open_person < 0 || this->open_person >= int(this->people.size()))
        return;
    const Person &person = this->people.at(this->open_person);
    const QString label = person.player ? tr("Is the player character") : tr("Set as player character");
    const double button_height = buttonHeight(cache) + 6.0;
    double width = buttonWidth(cache, label) + 16.0;
    for (const QString &variant : person.variants)
        width = std::max(width, buttonWidth(cache, variant) + 16.0);
    for (const QString &option : person.options)
        width = std::max(width, buttonWidth(cache, option) + 16.0);
    // Groups somewhat apart: one of several, each on its own, and something else.
    constexpr double Apart = 2.0 * ControlsSpacingPx;
    const double height = double(person.variants.size() + person.options.size()) * (button_height + ControlsSpacingPx)
        + (person.variants.isEmpty() ? 0.0 : Apart) + (person.options.isEmpty() ? 0.0 : Apart) + button_height;
    const double outer_width = width + 2.0 * FramePaddingPx, outer_height = height + 2.0 * FramePaddingPx;
    const MapBgfxHudRect menu{
        std::floor(std::clamp(this->open_person_at.x() - (this->right_to_left ? outer_width : 0.0), 0.0,
                              std::max(0.0, double(inputs.viewport.width()) - outer_width))),
        std::floor(std::clamp(this->open_person_at.y(), 0.0, std::max(0.0, double(inputs.viewport.height()) - outer_height))),
        outer_width, outer_height};
    canvas->fillRoundedRect(menu, ButtonRadiusPx, palette.window);
    canvas->strokeRoundedRect(menu, ButtonRadiusPx, PopupFramePx, palette.border);
    addHitBox(menu, Target{Element::Popup, this->open_person, PopupPersonMenu}, true, Cursor::Arrow);
    double y = menu.y + FramePaddingPx;
    for (int i = 0; i < int(person.variants.size()); ++i, y += button_height + ControlsSpacingPx)
        drawButton(canvas, cache, MapBgfxHudRect{menu.x + FramePaddingPx, y, width, button_height}, person.variants.at(i),
                   Target{Element::PersonVariant, -1, i}, true, i == person.variant, palette);
    y += person.variants.isEmpty() ? 0.0 : Apart;
    for (int i = 0; i < int(person.options.size()); ++i, y += button_height + ControlsSpacingPx)
        drawButton(canvas, cache, MapBgfxHudRect{menu.x + FramePaddingPx, y, width, button_height}, person.options.at(i),
                   Target{Element::PersonOption, -1, i}, true, !(person.options_off & (1u << i)), palette);
    y += person.options.isEmpty() ? 0.0 : Apart;
    drawButton(canvas, cache, MapBgfxHudRect{menu.x + FramePaddingPx, y, width, button_height}, label,
               Target{Element::PlayerFigure, -1, this->open_person}, !person.player, false, palette);
}

QString MapBgfxHud::personName(const QString &name)
{
    return name.isEmpty() ? tr("Explorer") : name;
}

QString MapBgfxHud::walkingTitle() const
{
    const WalkingKeys &keys = this->walking_keys;
    if (this->vehicle_menu_open && !this->driving_active && !this->boarding_stage)
        return tr("Vehicles");
    if (this->placing)
        return QStringList{tr("Left click: put down"), tr("Mouse wheel: turn"), tr("%1: cancel").arg(keyName(QStringLiteral("Esc")))}.join(HintSeparator);
    QString title;
    QStringList hints;
    if (this->fallen)
    {
        title = tr("Fallen over");
        if (this->may_rise)
            hints.append(tr("Any movement key: get up"));
    }
    else if (this->boarding_stage)
    {
        title = MapGlobeBoarding::isExitStage(*this->boarding_stage) ? tr("Exiting SHERP") : tr("Boarding SHERP");
        hints.append(tr("Left click: cancel"));
    }
    else
    {
        title = !this->driving_active ? tr("Walking") : this->motorcycle_active ? tr("Riding motorbike")
            : this->buggy_active ? tr("Driving buggy") : tr("Driving SHERP");
        addHint(hints, tr("%1: camera"), keyName(keys.camera));
        if (!this->chase_camera)
            hints.append(tr("Caps Lock: own body"));
        addHint(hints, tr("%1: map"), keyName(keys.map));
        if (this->driving_active)
            hints.append(tr("Left click: get out"));
        else
        {
            addHint(hints, tr("%1: vehicles and people"), keyName(keys.menu));
            if (this->interaction != Interaction::None)
                hints.append(this->interaction == Interaction::Person ? tr("Left click: talk")
                             : this->interaction == Interaction::LyingVehicle ? tr("Left click: pick up") : tr("Left click: get in"));
        }
    }
    addHint(hints, tr("%1: return to map"), keyName(keys.leave));
    return title + QStringLiteral(" \u2014 ") + hints.join(HintSeparator);
}

QString MapBgfxHud::walkingHints() const
{
    const WalkingKeys &keys = this->walking_keys;
    if (this->boarding_stage)
    {
        using Stage = MapGlobeBoarding::Stage;
        switch (*this->boarding_stage)
        {
        case Stage::Align: return tr("Approaching entrance");
        case Stage::Open:
        case Stage::ExitOpen: return tr("Opening entrance");
        case Stage::LeaveSeat: return tr("Leaving the driver's seat");
        case Stage::Descend: return tr("Climbing down");
        case Stage::Climb: return tr("Climbing into cabin");
        case Stage::Traverse: return tr("Walking through cabin");
        case Stage::Seat: return tr("Taking the driver's seat");
        case Stage::Close:
        case Stage::Complete: return tr("Closing entrance");
        }
    }
    if (this->driving_active && this->vehicle_interaction_failed)
        return this->motorcycle_active ? tr("Dismount unavailable — slow down and clear space on either side")
            : this->buggy_active ? tr("Exit unavailable — slow down and clear space on either side")
            : tr("Exit unavailable — slow down and clear space at the front or rear");
    if (this->placing && this->placing_failed)
        return tr("Could not be placed here");
    QStringList hints;
    if (this->vehicle_menu_open && !this->driving_active)
    {
        if (this->vehicle_entrance_preview_failed)
            hints.append(tr("Entrance test unavailable — approach a stopped SHERP"));
        else if (this->vehicle_spawn_failed)
            hints.append(tr("Could not be placed here"));
        else
            addHint(hints, tr("%1: test entrance"), keyName(keys.entrance));
        if (!this->people.isEmpty())
            hints.append(tr("Right click on a person: player character"));
        addHint(hints, tr("%1: close"), keys.menu.isEmpty() ? keyName(QStringLiteral("Esc"))
            : keyName(keys.menu) + QStringLiteral(" / ") + keyName(QStringLiteral("Esc")));
        return hints.join(HintSeparator);
    }
    if (!this->driving_active && this->vehicle_interaction_failed)
        return tr("Cannot board or exit — approach a SHERP entrance or the side of a motorbike or buggy");

    QStringList move_keys;
    for (const QString &key : {keys.forward, keys.left, keys.backward, keys.right})
        if (!key.isEmpty())
            move_keys.append(key);
    const QString move = move_keys.isEmpty()
        ? tr("Arrow keys") : tr("%1 or arrows").arg(move_keys.join(QStringLiteral(" / ")));
#ifdef Q_OS_WASM
    const QString look = tr("Left drag: look");
#else
    const QString look = tr("Mouse: look");
#endif
    const QString zoom = tr("Right button: zoom");
    if (this->driving_active)
    {
        addHint(hints, this->motorcycle_active ? tr("%1: ride") : tr("%1: drive"), move);
        if (this->motorcycle_active)
            hints << tr("Forward: throttle") << tr("Backward: brake, then walk back");
        addHint(hints, tr("%1: faster"), keyName(keys.run));
        addHint(hints, tr("%1: handbrake"), keyName(keys.jump));
        hints << look << zoom;
        if (!this->motorcycle_active)
            hints << tr("Release keys: coast");
        return hints.join(HintSeparator);
    }
    hints << look << zoom;
    addHint(hints, tr("%1: move"), move);
    addHint(hints, tr("%1: run"), keyName(keys.run));
    addHint(hints, tr("%1: crouch"), keyName(keys.crouch));
    addHint(hints, tr("%1: all fours"), keyName(keys.all_fours));
    addHint(hints, tr("%1: prone"), keyName(keys.prone));
    addHint(hints, tr("%1: jump"), keyName(keys.jump));
    return hints.join(HintSeparator);
}

void MapBgfxHud::buildOnce(MapBgfxHudCanvas *canvas, MapBgfxHudTextCache *cache,
                           const FrameInputs &inputs, const Palette &palette)
{
    this->hit_boxes.clear();
    this->blocking_panels.clear();
    this->credits_height = 0.0;
    this->bottom_controls_width = 0.0;
    canvas->setWhiteTexel(cache->whiteU(), cache->whiteV());
    const double viewport_width = inputs.viewport.width();
    const double viewport_height = inputs.viewport.height();
    const double ratio = cache->devicePixelRatio();

    // Crosshair (MapRenderHudWidget: :/icon/crosshair.png, 60x60 keep aspect).
    const bool interaction_shown = this->walking_active && this->interaction != Interaction::None && !this->interaction_image.isNull()
        && !walkingMenuOpen() && !this->driving_active && !this->boarding_stage && !this->placing;
    if (interaction_shown)
    {
        QSizeF size = QSizeF(this->interaction_image.size());
        size.scale(CrosshairExtentPx, CrosshairExtentPx, Qt::KeepAspectRatio);
        size = QSizeF(std::round(size.width()), std::round(size.height()));
        // Seen from behind, the player himself is in the middle: below him.
        const double middle = this->chase_camera ? 0.8 : 0.5;
        canvas->sprite(std::floor(0.5 * (viewport_width - size.width())),
                       std::floor(middle * viewport_height - 0.5 * size.height()),
                       cache->image(QStringLiteral("interaction"), this->interaction_image, size), 0xffffffffu);
    }
    else if (!this->crosshair_image.isNull() && !walkingMenuOpen()
        && !(this->walking_active && (this->chase_camera || this->placing)))
    {
        QSizeF size = QSizeF(this->crosshair_image.size());
        size.scale(CrosshairExtentPx, CrosshairExtentPx, Qt::KeepAspectRatio);
        size = QSizeF(std::round(size.width()), std::round(size.height()));
        const MapBgfxHudSprite crosshair =
            cache->image(QStringLiteral("crosshair"), this->crosshair_image, size);
        canvas->sprite(std::floor(0.5 * (viewport_width - size.width())),
                       std::floor(0.5 * (viewport_height - size.height())), crosshair,
                       0xffffffffu);
    }

    if (this->figure_loading)
        progressNotice(canvas, cache, inputs, palette, tr("Loading the figure"), {}, *this->figure_loading, NoticePlace::Bottom);
    if (this->walking_active)
    {
        // Walking hides the ordinary map controls. The menus are the only
        // interactive HUD while the walking pointer is released.
        frameRatePanel(canvas, cache, inputs, palette);
        if (this->person_menu_open)
        {
            personMenu(canvas, cache, inputs, palette);
            return;
        }
        const QString title = walkingTitle();
        const QString detail = walkingHints();
        const bool menu = this->vehicle_menu_open && !this->driving_active && !this->boarding_stage;
        const double gap = 8.0;
        constexpr int card_count = 4;
        // Limit texture-atlas cost on high-DPI displays. All cards use
        // the same 6:5 frame, with source image aspect ratios preserved.
        const double max_card_width = std::min({240.0, 400.0 / std::max(1.0, ratio),
            (viewport_width - 2.0 * MarginPx - 2.0 * FramePaddingPx - (card_count - 1.0) * gap) / card_count,
            (viewport_height - 105.0) * (this->people.isEmpty() ? 1.2 : 0.62)});
        const double card_width = menu ? std::max(0.0, std::floor(max_card_width)) : 0.0;
        const double image_height = std::floor(card_width * 5.0 / 6.0);
        const double card_label_height = std::ceil(cache->measure(tr("Motorbike"), this->bold_font).height() + 8.0);
        const double card_height = image_height + card_label_height + 6.0;
        const bool cards_visible = menu && card_width >= 28.0;
        const int available = std::max(1, int(viewport_width - 2.0 * MarginPx - 2.0 * FramePaddingPx));
        const QString visible_title = QFontMetricsF(this->bold_font).elidedText(title, Qt::ElideRight, available);
        const QString visible_detail = QFontMetricsF(this->font).elidedText(detail, Qt::ElideRight, available);
        const QSizeF title_size = cache->measure(visible_title, this->bold_font);
        const QSizeF detail_size = cache->measure(visible_detail, this->font);
        const double width = std::ceil(std::max({title_size.width(), detail_size.width(),
            cards_visible ? card_count * card_width + (card_count - 1.0) * gap : 0.0}) + 2.0 * FramePaddingPx);
        const double header_height = std::ceil(title_size.height() + detail_size.height() + 2.0 * FramePaddingPx + 3.0);
        const double footer_height = cards_visible && this->anything_placed ? buttonHeight(cache) + gap : 0.0;
        const double view_room = cards_visible
            ? viewSection(nullptr, cache, 0.0, 0.0, width - 2.0 * FramePaddingPx, palette) + gap : 0.0;
        const double animation_height = cards_visible
            ? animationButtons(nullptr, cache, 0.0, 0.0, width - 2.0 * FramePaddingPx, false, palette) : 0.0;
        const double animation_room = animation_height > 0.0 ? animation_height + gap : 0.0;
        // People below: upright pictures, all of them in two rows at most.
        const double heading_height = title_size.height() + 4.0;
        const int people_count = int(this->people.size());
        // Who comes in several outfits has a button for that below the card.
        const bool any_choice = std::any_of(this->people.begin(), this->people.end(), [](const Person &one) { return !one.variants.isEmpty() || !one.options.isEmpty(); });
        const double choice_height = any_choice ? buttonHeight(cache) + 3.0 : 0.0;
        double person_width = 0.0;
        int people_per_row = 1, people_rows = 0;
        if (cards_visible && people_count > 0)
        {
            const double inner = width - 2.0 * FramePaddingPx;
            const double room = viewport_height - 2.0 * MarginPx - header_height - card_height - heading_height - footer_height - view_room - animation_room - 3.0 * gap;
            for (int rows = 1; rows <= 2; ++rows)
            {
                const int per_row = (people_count + rows - 1) / rows;
                const double fitting = std::floor(std::min({0.62 * card_width, (inner - (per_row - 1.0) * gap) / per_row,
                    ((room - (rows - 1.0) * gap) / rows - card_label_height - 6.0 - choice_height) * 0.75}));
                if (fitting > person_width)
                {
                    person_width = fitting;
                    people_per_row = per_row;
                    people_rows = rows;
                }
            }
            if (person_width < 28.0)
                people_rows = 0;
        }
        const double person_height = std::floor(person_width * 4.0 / 3.0) + card_label_height + 6.0 + choice_height;
        const double height = header_height + (cards_visible ? card_height + gap : 0.0)
            + (people_rows > 0 ? heading_height + people_rows * (person_height + gap) : 0.0) + animation_room + view_room + footer_height;
        const MapBgfxHudRect panel{std::floor((viewport_width - width) * 0.5), MarginPx, width, height};
        canvas->fillRoundedRect(panel, PanelRadiusPx, palette.panel);
        canvas->strokeRoundedRect(panel, PanelRadiusPx, 1.0, palette.border);
        drawText(canvas, cache, panel.x + (width - title_size.width()) * 0.5, panel.y + FramePaddingPx,
                 visible_title, this->bold_font, palette.text);
        drawText(canvas, cache, panel.x + (width - detail_size.width()) * 0.5,
                 panel.y + FramePaddingPx + title_size.height() + 3.0, visible_detail, this->font, palette.text);
        if (menu)
            this->blocking_panels.append(panel);
        if (cards_visible)
        {
            const double x0 = panel.x + (width - card_count * card_width - (card_count - 1.0) * gap) * 0.5;
            const double y = panel.y + header_height;
            const QString labels[card_count] = {tr("SHERP"), tr("Motorbike"), tr("Buggy"), tr("Desert buggy")};
            const QString keys[card_count] = {QStringLiteral("vehicle-sherp"), QStringLiteral("vehicle-motorbike"),
                QStringLiteral("vehicle-buggy"), QStringLiteral("vehicle-desert-buggy")};
            const QImage *const images[card_count] = {&this->sherp_menu_image, &this->motorbike_menu_image,
                &this->buggy_menu_image, &this->desert_buggy_menu_image};
            const MapGlobeVehicleKind kinds[card_count] = {MapGlobeVehicleKind::Sherp, MapGlobeVehicleKind::Motorbike,
                MapGlobeVehicleKind::Buggy, MapGlobeVehicleKind::DesertBuggy};
            for (int i = 0; i < card_count; ++i)
            {
                const int column = this->right_to_left ? card_count - 1 - i : i;
                const MapBgfxHudRect card{x0 + column * (card_width + gap), y, card_width, card_height};
                const Target target{Element::VehicleSpawn, -1, static_cast<int>(kinds[i])};
                menuCard(canvas, cache, card, card_label_height, keys[i], *images[i], labels[i], target, palette);
            }
            if (footer_height > 0.0)
            {
                const QString remove = tr("Remove all vehicles and people");
                const double button_width = std::min(width - 2.0 * FramePaddingPx, buttonWidth(cache, remove) + 16.0);
                drawButton(canvas, cache, MapBgfxHudRect{std::floor(panel.x + 0.5 * (width - button_width)),
                               panel.y + height - footer_height, button_width, footer_height - gap},
                           remove, Target{Element::RemovePlaced, -1, 0}, true, false, palette);
            }
            viewSection(canvas, cache, panel.x + FramePaddingPx, panel.y + height - footer_height - view_room,
                        width - 2.0 * FramePaddingPx, palette);
            if (animation_room > 0.0)
                animationButtons(canvas, cache, panel.x + FramePaddingPx, panel.y + height - footer_height - view_room - animation_room,
                                 width - 2.0 * FramePaddingPx, false, palette);
            if (people_rows > 0)
            {
                double row_y = y + card_height + gap;
                const QString heading = tr("People");
                const QSizeF heading_size = cache->measure(heading, this->bold_font);
                drawText(canvas, cache, panel.x + (width - heading_size.width()) * 0.5, row_y, heading, this->bold_font, palette.text);
                row_y += heading_height;
                for (int i = 0; i < people_count; ++i)
                {
                    const int row = i / people_per_row;
                    const int in_row = std::min(people_per_row, people_count - row * people_per_row);
                    const int place = i % people_per_row;
                    const int column = this->right_to_left ? in_row - 1 - place : place;
                    const double row_width = in_row * person_width + (in_row - 1.0) * gap;
                    const MapBgfxHudRect card{std::floor(panel.x + (width - row_width) * 0.5 + column * (person_width + gap)),
                                              row_y + row * (person_height + gap), person_width, person_height - choice_height};
                    const Person &person = this->people.at(i);
                    menuCard(canvas, cache, card, card_label_height, QStringLiteral("person-") + person.key,
                             person.picture, personName(person.name), Target{Element::PersonSpawn, -1, i}, palette);
                    if (person.variants.isEmpty() && person.options.isEmpty())
                        continue;
                    const QString arrow = QStringLiteral(" \u25be");
                    const double room = card.width - 8.0 - cache->measure(arrow, this->font).width();
                    drawButton(canvas, cache, MapBgfxHudRect{card.x, card.y + card.height + 3.0, card.width, choice_height - 3.0},
                               QFontMetricsF(this->font).elidedText(person.variants.value(person.variant, tr("Outfit")), Qt::ElideRight, std::max(1.0, room)) + arrow,
                               Target{Element::PersonVariants, -1, i}, true, this->open_person == i, palette, tr("Outfit"));
                }
                personPopup(canvas, cache, inputs, palette);
            }
            animationPopup(canvas, cache, inputs, palette);
        }
        return;
    }

    // GPS position: red dot with a black outline (MapRenderHudWidget), at the
    // continuous camera's projection.
    if (inputs.two_d && this->gps_valid && inputs.camera.world_pixels > 0.0)
    {
        const MapBgfx2d::ScreenPoint gps = MapBgfx2d::screenFromWorld(
            inputs.camera, MapBgfx2d::worldFromWgs84(this->gps_longitude_deg,
                                                     this->gps_latitude_deg));
        canvas->fillCircle(gps.x, gps.y, GpsRadiusPx, qRgb(255, 0, 0));
        canvas->strokeCircle(gps.x, gps.y, GpsRadiusPx + 0.5, 1.0, qRgb(0, 0, 0));
    }

    scaleBar(canvas, cache, inputs, palette);

    // Download activity, top centre: one panel per busy source.
    {
        const bool tiles_busy = this->tiles_active > 0 || this->tiles_queued > 0;
        const bool terrain_busy = this->terrain_active > 0 || this->terrain_queued > 0;
        const double tiles_width = tiles_busy
            ? downloadPanel(nullptr, cache, 0.0, 0.0, tr("Map tiles"),
                            this->tiles_active, this->tiles_queued, Element::CancelMapTiles,
                            this->tiles_cancel_pending, inputs.time_s, palette)
            : 0.0;
        const double terrain_width = terrain_busy
            ? downloadPanel(nullptr, cache, 0.0, 0.0, tr("Terrain"),
                            this->terrain_active, this->terrain_queued, Element::CancelTerrain,
                            this->terrain_cancel_pending, inputs.time_s, palette)
            : 0.0;
        // Terrain meshes being built (globe): third panel of the row, only
        // for sustained work (updateMeshPanel()); in the hide delay it shows
        // the last numbers (completed = total once the work is done).
        const bool mesh_busy = this->globe.visible && this->mesh_panel_shown;
        const double mesh_width = mesh_busy
            ? meshPanel(nullptr, cache, 0.0, 0.0, inputs.time_s, palette) : 0.0;
        const int panels = int(tiles_busy) + int(terrain_busy) + int(mesh_busy);
        const double total = tiles_width + terrain_width + mesh_width
            + double(std::max(0, panels - 1)) * PanelSpacingPx;
        double x = std::max(MarginPx, std::floor(0.5 * (viewport_width - total)));
        if (tiles_busy)
        {
            downloadPanel(canvas, cache, x, MarginPx, tr("Map tiles"),
                          this->tiles_active, this->tiles_queued, Element::CancelMapTiles,
                          this->tiles_cancel_pending, inputs.time_s, palette);
            x += tiles_width + PanelSpacingPx;
        }
        if (terrain_busy)
        {
            downloadPanel(canvas, cache, x, MarginPx, tr("Terrain"),
                          this->terrain_active, this->terrain_queued, Element::CancelTerrain,
                          this->terrain_cancel_pending, inputs.time_s, palette);
            x += terrain_width + PanelSpacingPx;
        }
        if (mesh_busy)
            meshPanel(canvas, cache, x, MarginPx, inputs.time_s, palette);
    }

    // Top left, one panel: the fullscreen button, always (every map, every
    // platform), then the 2D / 3D switch where the map has one (3D stays
    // disabled until the bgfx globe exists) and, on the globe, the
    // "wireframe", "map" and "hillshade" toggles.
    {
        const double segment_height = buttonHeight(cache);
        const QString label_2d = QStringLiteral("2D");
        const QString label_3d = QStringLiteral("3D");
        const QString label_wireframe = tr("wireframe");
        const QString label_map = tr("map");
        const QString label_hillshade = tr("hillshade");
        const double width_2d = std::max(SegmentMinimumWidthPx, buttonWidth(cache, label_2d));
        const double width_3d = std::max(SegmentMinimumWidthPx, buttonWidth(cache, label_3d));
        const bool toggles = this->view_switch_visible && this->globe.visible;
        const bool walk_button = this->walking_available && toggles;
        const QString label_walk = tr("Walk");
        const double width_walk = walk_button ? buttonWidth(cache, label_walk) : 0.0;
        // "?" (globe controls card) wherever the globe is shown, the map
        // editor included (it has no view switch).
        const bool help_button = this->globe.visible;
        const double width_wireframe = toggles ? buttonWidth(cache, label_wireframe) : 0.0;
        const double width_map = toggles ? buttonWidth(cache, label_map) : 0.0;
        const double width_hillshade = toggles ? buttonWidth(cache, label_hillshade) : 0.0;
        double content_width = segment_height;
        if (this->view_switch_visible)
            content_width += ViewToggleSpacingPx + width_2d + width_3d;
        if (walk_button)
            content_width += ViewToggleSpacingPx + width_walk;
        if (toggles)
            content_width += ViewToggleSpacingPx + width_wireframe + ControlsSpacingPx + width_map
                + ControlsSpacingPx + width_hillshade;
        if (help_button)
            content_width += ViewToggleSpacingPx + segment_height;
        const double frame_width = 2.0 * FramePaddingPx + content_width;
        const double frame_x = this->right_to_left
            ? std::max(MarginPx, viewport_width - MarginPx - frame_width) : MarginPx;
        const MapBgfxHudRect frame{frame_x, MarginPx, frame_width,
                                   2.0 * FramePaddingPx + segment_height};
        drawPanel(canvas, frame, palette);
        double x = frame.x + FramePaddingPx;
        const double y = frame.y + FramePaddingPx;
        // Preserve the semantic order from the right edge in RTL, and use
        // the same mirrored rectangle for drawing and mouse hit testing.
        const std::function<MapBgfxHudRect(double, double)> button_rect =
            [this, &frame, y, segment_height](double logical_x, double width)
        {
            const double draw_x = this->right_to_left
                ? frame.right() - (logical_x - frame.x) - width : logical_x;
            return MapBgfxHudRect{draw_x, y, width, segment_height};
        };

        // Fullscreen: a square button with the icon.
        const MapBgfxHudRect fullscreen_button = button_rect(x, segment_height);
        drawButton(canvas, cache, fullscreen_button, QString(), Target{Element::Fullscreen, -1, -1}, true,
                   false, palette,
                   this->fullscreen_active ? tr("Leave the map fullscreen")
                                           : tr("Show the map fullscreen"));
        const QImage &icon = this->fullscreen_active ? this->fullscreen_exit_image : this->fullscreen_image;
        if (!icon.isNull())
        {
            const double icon_extent = std::floor(segment_height - 4.0);
            const MapBgfxHudSprite sprite = cache->image(
                this->fullscreen_active ? QStringLiteral("fullscreen-exit") : QStringLiteral("fullscreen"),
                icon, QSizeF(icon_extent, icon_extent));
            canvas->sprite(snap(fullscreen_button.x + 0.5 * (segment_height - icon_extent), ratio),
                           snap(y + 0.5 * (segment_height - icon_extent), ratio), sprite, 0xffffffffu);
        }
        x += segment_height;

        if (this->view_switch_visible)
        {
            x += ViewToggleSpacingPx;
            drawButton(canvas, cache, button_rect(x, width_2d), label_2d,
                       Target{Element::ViewMode2d, -1, -1}, true, this->two_d, palette);
            x += width_2d;
            drawButton(canvas, cache, button_rect(x, width_3d), label_3d,
                       Target{Element::ViewMode3d, -1, -1}, this->globe_available, !this->two_d, palette);
            x += width_3d;
        }
        if (walk_button)
        {
            x += ViewToggleSpacingPx;
            drawButton(canvas, cache, button_rect(x, width_walk), label_walk,
                       Target{Element::EnterWalkingMode, -1, -1}, true, false, palette,
                       tr("Walk on the terrain at the crosshair. Esc returns to the map."));
            x += width_walk;
        }
        if (toggles)
        {
            x += ViewToggleSpacingPx;
            drawButton(canvas, cache, button_rect(x, width_wireframe), label_wireframe,
                       Target{Element::GlobeWireframe, -1, -1}, true, this->globe.wireframe, palette,
                       tr("Draw the 3D globe terrain mesh as a wireframe."));
            x += width_wireframe + ControlsSpacingPx;
            drawButton(canvas, cache, button_rect(x, width_map), label_map,
                       Target{Element::GlobeMapTiles, -1, -1}, true, this->globe.map_tiles, palette,
                       tr("Draw map tiles as textures on the 3D globe surface."));
            x += width_map + ControlsSpacingPx;
            drawButton(canvas, cache, button_rect(x, width_hillshade), label_hillshade,
                       Target{Element::GlobeHillshade, -1, -1}, true, this->globe.hillshade, palette,
                       tr("Shade the 3D terrain relief, lit from the north-west."));
            x += width_hillshade;
        }
        if (help_button)
        {
            x += ViewToggleSpacingPx;
            drawButton(canvas, cache, button_rect(x, segment_height), QStringLiteral("?"),
                       Target{Element::GlobeHelp, -1, -1}, true, this->help_open, palette,
                       this->help_open ? QString() : tr("Mouse and keyboard controls of the 3D map"));
        }
        if (help_button && this->help_open)
            globeHelpCard(canvas, cache, inputs, frame, palette);
    }

    // Pan joystick, top right, the zoom buttons under it.
    joystick(canvas, inputs, palette);
    zoomButtons(canvas, cache, inputs, palette);

    // Globe camera controls, compass and scale, bottom left (slice 5).
    globeControls(canvas, cache, inputs, palette);

    // Map credits, in the bottom right corner below everything else there.
    creditLine(canvas, cache, inputs, palette);

    // The running camera gesture's hint, bottom centre.
    gestureHint(canvas, cache, inputs, palette);

    // Map legend, bottom right (slice 6b), then its popups and the tooltip
    // on top of everything.
    legendPanel(canvas, cache, inputs, palette);
    comboPopup(canvas, cache, inputs, palette);
    paletteMenu(canvas, cache, inputs, palette);
    if (!inputs.benchmark_title.isEmpty())
        progressNotice(canvas, cache, inputs, palette, inputs.benchmark_title, inputs.benchmark_detail, inputs.benchmark_progress, NoticePlace::Top);
    tooltipBox(canvas, cache, inputs, palette);
}

void MapBgfxHud::progressNotice(MapBgfxHudCanvas *canvas, MapBgfxHudTextCache *cache, const FrameInputs &inputs, const Palette &palette,
                                const QString &heading, const QString &line, double progress, NoticePlace place)
{
    const double available = inputs.viewport.width() - 2.0 * MarginPx - 2.0 * FramePaddingPx;
    if (available < 1.0)
        return;
    const int max_text_width = int(std::floor(available));
    const QString title = QFontMetricsF(this->bold_font).elidedText(
        heading, Qt::ElideRight, max_text_width);
    const QString detail = QFontMetricsF(this->font).elidedText(
        line, Qt::ElideRight, max_text_width);
    const QSizeF title_size = cache->measure(title, this->bold_font);
    const QSizeF detail_size = cache->measure(detail, this->font);
    const bool has_progress = progress >= 0.0;
    const double content_width = std::min(available,
        std::max({title_size.width(), detail_size.width(), has_progress ? 220.0 : 0.0}));
    const double width = std::ceil(content_width + 2.0 * FramePaddingPx);
    const double height = std::ceil(2.0 * FramePaddingPx + title_size.height()
        + (detail.isEmpty() ? 0.0 : detail_size.height() + 3.0)
        + (has_progress ? BusyBarHeightPx + 5.0 : 0.0));
    // Reserve the existing top row for map controls and download activity.
    // At the bottom it stays above what lies along that edge.
    const double top = place == NoticePlace::Bottom ? std::floor(inputs.viewport.height() * 0.88 - height)
        : MarginPx + buttonHeight(cache)
            + 2.0 * std::max(FramePaddingPx, DownloadMarginVerticalPx) + PanelSpacingPx;
    const MapBgfxHudRect panel{std::floor((inputs.viewport.width() - width) * 0.5),
                               top, width, height};
    // Informational only; do not create hit boxes or steal navigation input.
    canvas->fillRoundedRect(panel, PanelRadiusPx, palette.panel);
    canvas->strokeRoundedRect(panel, PanelRadiusPx, 1.0, palette.border);
    double y = panel.y + FramePaddingPx;
    drawText(canvas, cache, panel.x + (width - title_size.width()) * 0.5, y,
             title, this->bold_font, palette.text);
    y += title_size.height();
    if (!detail.isEmpty())
    {
        y += 3.0;
        drawText(canvas, cache, panel.x + (width - detail_size.width()) * 0.5, y,
                 detail, this->font, palette.text);
        y += detail_size.height();
    }
    if (has_progress)
    {
        const MapBgfxHudRect track{panel.x + FramePaddingPx, y + 5.0,
                                   content_width, BusyBarHeightPx};
        canvas->fillRoundedRect(track, 2.0, withAlpha(palette.border, 110));
        const double fill = track.width * std::clamp(progress, 0.0, 1.0);
        if (fill > 0.0)
            canvas->fillRoundedRect({track.x, track.y, fill, track.height}, 2.0, palette.highlight);
    }
}

void MapBgfxHud::showGlobeHelpFor(double seconds)
{
    this->help_open = true;
    this->help_auto_close_s = std::max(0.0, seconds);
    this->help_close_at_s = -1.0;
}

void MapBgfxHud::globeHelpCard(MapBgfxHudCanvas *canvas, MapBgfxHudTextCache *cache,
                               const FrameInputs &inputs, const MapBgfxHudRect &anchor,
                               const Palette &palette)
{
    // Rows: input (bold) | what it does. Keys come from the user's settings
    // (setNavigationKeys()); a missing key drops its row.
    const NavigationKeys &keys = this->navigation_keys;
    QStringList pan_keys;
    for (const QString &key : {keys.pan_up, keys.pan_left, keys.pan_down, keys.pan_right})
    {
        if (!key.isEmpty())
            pan_keys.append(key);
    }
    QStringList zoom_keys;
    for (const QString &key : {keys.zoom_in, keys.zoom_out})
    {
        if (!key.isEmpty())
            zoom_keys.append(key);
    }
    struct Row
    {
        QString input;
        QString action;
    };
    QVector<Row> rows;
    rows.append(Row{tr("Left drag"), tr("Pan the map")});
    rows.append(Row{tr("Mouse wheel"), tr("Zoom to the crosshair")});
    if (!keys.orbit_modifier.isEmpty())
        rows.append(Row{tr("Hold %1, move mouse").arg(keys.orbit_modifier),
                        tr("Orbit around the terrain at the crosshair")});
    rows.append(Row{tr("Middle drag"), tr("Orbit around the terrain at the crosshair")});
    if (!keys.look_modifier.isEmpty())
        rows.append(Row{tr("Hold %1, move mouse").arg(keys.look_modifier),
                        tr("Look around from the camera")});
    if (!pan_keys.isEmpty())
    {
        rows.append(Row{pan_keys.join(QStringLiteral(" ")), tr("Pan")});
        rows.append(Row{tr("Shift + pan keys"), tr("Pan faster")});
    }
    if (!zoom_keys.isEmpty())
        rows.append(Row{zoom_keys.join(QStringLiteral(" / ")), tr("Zoom")});
    const QString title = tr("3D map controls");
    const QString footer = tr("Keys: Settings > Keyboard Shortcuts");

    const double line_height = cache->measure(QStringLiteral("Ag"), this->font).height();
    const double row_spacing = 2.0;
    const double column_gap = 12.0;
    double input_width = 0.0;
    double action_width = 0.0;
    for (const Row &row : rows)
    {
        input_width = std::max(input_width, cache->measure(row.input, this->bold_font).width());
        action_width = std::max(action_width, cache->measure(row.action, this->font).width());
    }
    const double content_width = std::max(
        {input_width + column_gap + action_width,
         cache->measure(title, this->bold_font).width(),
         cache->measure(footer, this->font).width()});
    const double width = std::ceil(content_width + 2.0 * FramePaddingPx);
    const double height = std::ceil(2.0 * FramePaddingPx + line_height + 2.0 * row_spacing
                                    + double(rows.size()) * (line_height + row_spacing)
                                    + row_spacing + line_height);
    const double viewport_width = inputs.viewport.width();
    const double x = this->right_to_left
        ? std::max(MarginPx, anchor.right() - width)
        : std::min(anchor.x, std::max(MarginPx, viewport_width - MarginPx - width));
    const MapBgfxHudRect card{x, anchor.y + anchor.height + PanelSpacingPx, width, height};
    drawPanel(canvas, card, palette);

    // RTL: columns from the right edge.
    const std::function<double(double, double)> text_x =
        [this, &card](double offset, double text_width)
    {
        return this->right_to_left ? card.right() - FramePaddingPx - offset - text_width
                                   : card.x + FramePaddingPx + offset;
    };
    double y = card.y + FramePaddingPx;
    drawText(canvas, cache, text_x(0.0, cache->measure(title, this->bold_font).width()), y, title,
             this->bold_font, palette.text);
    y += line_height + 2.0 * row_spacing;
    for (const Row &row : rows)
    {
        drawText(canvas, cache, text_x(0.0, cache->measure(row.input, this->bold_font).width()), y,
                 row.input, this->bold_font, palette.text);
        drawText(canvas, cache,
                 text_x(input_width + column_gap, cache->measure(row.action, this->font).width()), y,
                 row.action, this->font, palette.text);
        y += line_height + row_spacing;
    }
    y += row_spacing;
    drawText(canvas, cache, text_x(0.0, cache->measure(footer, this->font).width()), y, footer,
             this->font, palette.disabled_text);
}

double MapBgfxHud::bottomMargin() const
{
    return this->credits_height > 0.0 ? std::max(MarginPx, this->credits_height + CreditSpacingPx) : MarginPx;
}

void MapBgfxHud::creditLine(MapBgfxHudCanvas *canvas, MapBgfxHudTextCache *cache,
                            const FrameInputs &inputs, const Palette &palette)
{
    if (this->credits.isEmpty() || this->fullscreen_active)
        return;
    const double viewport_width = inputs.viewport.width();
    double available = viewport_width - this->bottom_controls_width - CreditSpacingPx;
    if (available < CreditMinimumWidthPx)
        available = viewport_width;
    available -= 2.0 * CreditPaddingPx;
    if (!(available > 0.0))
        return;

    struct Part { int credit = 0; double x = 0.0; QString text; QSizeF size; };
    struct Line { QVector<Part> parts; double width = 0.0; };
    const QString separator = QStringLiteral("  |  ");
    const double separator_width = std::ceil(cache->measure(separator, this->scale_font).width());
    QVector<Line> lines(1);
    double line_height = 0.0;
    double width = 0.0;
    for (int index = 0; index < int(this->credits.size()); ++index)
    {
        Part part;
        part.credit = index;
        part.text = QFontMetricsF(this->scale_font).elidedText(this->credits.at(index).text, Qt::ElideRight, available);
        part.size = cache->measure(part.text, this->scale_font);
        if (!lines.last().parts.isEmpty() && lines.last().width + separator_width + part.size.width() > available)
            lines.append(Line());
        Line &line = lines.last();
        part.x = line.parts.isEmpty() ? 0.0 : line.width + separator_width;
        line.width = part.x + std::ceil(part.size.width());
        line.parts.append(part);
        line_height = std::max(line_height, std::ceil(part.size.height()));
        width = std::max(width, line.width);
    }

    const double box_width = width + 2.0 * CreditPaddingPx;
    const double box_height = line_height * double(lines.size()) + 2.0;
    const MapBgfxHudRect box{this->right_to_left ? 0.0 : viewport_width - box_width,
                             inputs.viewport.height() - box_height, box_width, box_height};
    canvas->fillRect(box, palette.panel);
    this->blocking_panels.append(box);
    this->credits_height = box_height;
    for (int row = 0; row < int(lines.size()); ++row)
    {
        const Line &line = lines.at(row);
        const double y = box.y + 1.0 + double(row) * line_height;
        const double left = this->right_to_left ? box.x + CreditPaddingPx : box.right() - CreditPaddingPx - line.width;
        for (const Part &part : line.parts)
        {
            const MapCredit &credit = this->credits.at(part.credit);
            const Target target{Element::MapCredit, -1, part.credit};
            const double x = left + part.x;
            if (part.x > 0.0)
                drawText(canvas, cache, x - separator_width, y, separator, this->scale_font, palette.text);
            drawText(canvas, cache, x, y, part.text, this->scale_font, palette.text);
            if (this->hovered == target)
                canvas->line(x, y + line_height - 1.0, x + part.size.width(), y + line_height - 1.0, 1.0, palette.text);
            const QString hint = tr("Click to open the terms of use in the browser.");
            addHitBox(MapBgfxHudRect{x, y, part.size.width(), line_height}, target, !credit.url.isEmpty(),
                      Cursor::PointingHand, credit.notice.isEmpty() ? hint : credit.notice + QLatin1Char('\n') + hint);
        }
    }
}

void MapBgfxHud::gestureHint(MapBgfxHudCanvas *canvas, MapBgfxHudTextCache *cache,
                             const FrameInputs &inputs, const Palette &palette)
{
    if (!this->globe.visible || this->navigation_gesture == NavigationGesture::None)
        return;
    QString text;
    switch (this->navigation_gesture)
    {
        case NavigationGesture::Orbit:
            text = this->navigation_keys.orbit_modifier.isEmpty()
                ? tr("Orbiting around the terrain at the crosshair")
                : tr("Orbiting around the terrain at the crosshair. Release %1 to stop.")
                      .arg(this->navigation_keys.orbit_modifier);
            break;
        case NavigationGesture::OrbitMiddle:
            text = tr("Orbiting around the terrain at the crosshair. Release the middle mouse button to stop.");
            break;
        case NavigationGesture::Look:
            text = this->navigation_keys.look_modifier.isEmpty()
                ? tr("Looking around from the camera")
                : tr("Looking around from the camera. Release %1 to stop.")
                      .arg(this->navigation_keys.look_modifier);
            break;
        case NavigationGesture::None:
            return;
    }
    const QSizeF size = cache->measure(text, this->font);
    const double width = std::ceil(size.width() + 2.0 * FramePaddingPx);
    const double height = std::ceil(size.height() + 2.0 * FramePaddingPx);
    const double x = std::max(MarginPx, std::floor(0.5 * (inputs.viewport.width() - width)));
    // Above the bottom row of controls' baseline, clear of the edge.
    const double y = std::max(MarginPx, inputs.viewport.height() - bottomMargin() - height);
    const MapBgfxHudRect hint{x, y, width, height};
    // Informational: not a blocking panel (the pointer is captured anyway).
    canvas->fillRoundedRect(hint, PanelRadiusPx, palette.panel);
    canvas->strokeRoundedRect(hint, PanelRadiusPx, 1.0, palette.border);
    drawText(canvas, cache, hint.x + FramePaddingPx, hint.y + FramePaddingPx, text, this->font,
             palette.text);
}

// --- Globe (slice 5) ------------------------------------------------------------

double MapBgfxHud::meshPanel(MapBgfxHudCanvas *canvas, MapBgfxHudTextCache *cache, double x, double y,
                             double time_s, const Palette &palette)
{
    // MapMonitorDownloadActivityHudWidget's terrain-mesh panel: a determinate
    // bar "completed / total", indeterminate "building…" while the total is
    // not known yet.
    const QString title = tr("Terrain mesh");
    const int completed = std::max(0, this->globe.mesh_completed);
    const int total = std::max(completed, this->globe.mesh_total);
    const QString label = total > 0 ? QStringLiteral("%1 / %2").arg(completed).arg(total)
                                    : tr("building…");
    const QSizeF title_size = cache->measure(title, this->bold_font);
    const QSizeF label_size = cache->measure(label, this->font);
    const double label_width = std::max(MeshLabelMinimumWidthPx, std::ceil(label_size.width()));
    const double width = std::ceil(MeshMarginHorizontalPx + title_size.width() + DownloadSpacingPx
                                   + MeshBarWidthPx + DownloadSpacingPx + label_width + MeshMarginHorizontalPx);
    if (canvas == nullptr)
        return width;
    const double content_height = std::max({title_size.height(), label_size.height(), BusyBarHeightPx});
    const double height = std::ceil(content_height + 2.0 * DownloadMarginVerticalPx);
    const MapBgfxHudRect panel{x, y, width, height};
    drawPanel(canvas, panel, palette);
    const double ratio = cache->devicePixelRatio();
    const std::function<double(double, double)> item_x =
        [this, &panel](double left_to_right_x, double item_width)
    {
        return this->right_to_left
            ? panel.right() - (left_to_right_x - panel.x) - item_width : left_to_right_x;
    };
    double cursor = x + MeshMarginHorizontalPx;
    drawText(canvas, cache, item_x(cursor, title_size.width()),
             y + 0.5 * (height - title_size.height()), title, this->bold_font, palette.text);
    cursor += title_size.width() + DownloadSpacingPx;
    const MapBgfxHudRect track{snap(item_x(cursor, MeshBarWidthPx), ratio),
                               snap(y + 0.5 * (height - BusyBarHeightPx), ratio),
                               MeshBarWidthPx, BusyBarHeightPx};
    canvas->fillRoundedRect(track, 2.0, withAlpha(palette.border, 110));
    if (total > 0)
    {
        const double fraction = double(completed) / double(total);
        if (fraction > 0.0)
            canvas->fillRoundedRect(MapBgfxHudRect{track.x, track.y, MeshBarWidthPx * fraction, BusyBarHeightPx},
                                    2.0, palette.highlight);
    }
    else
    {
        const double chunk_width = 0.4 * MeshBarWidthPx;
        const double phase = std::fmod(std::max(0.0, time_s) * 0.8, 2.0);
        const double travel = phase < 1.0 ? phase : 2.0 - phase;
        canvas->fillRoundedRect(MapBgfxHudRect{track.x + travel * (MeshBarWidthPx - chunk_width), track.y,
                                               chunk_width, BusyBarHeightPx},
                                2.0, palette.highlight);
    }
    cursor += MeshBarWidthPx + DownloadSpacingPx;
    drawText(canvas, cache, item_x(cursor, label_width)
                 + (this->right_to_left ? label_width - label_size.width() : 0.0),
             y + 0.5 * (height - label_size.height()), label, this->font, palette.text);
    return width;
}

double MapBgfxHud::sliderFraction(int index, double y) const
{
    const MapBgfxHudRect &track = this->slider_tracks[std::size_t(index)];
    const double travel = track.height - SliderHandleHeightPx;
    if (!(travel > 0.0))
        return 0.0;
    // The handle's centre follows the pointer; top = 1.
    return std::clamp((track.bottom() - 0.5 * SliderHandleHeightPx - y) / travel, 0.0, 1.0);
}

void MapBgfxHud::drawSlider(MapBgfxHudCanvas *canvas, MapBgfxHudTextCache *cache, const MapBgfxHudRect &column,
                            int index, const Palette &palette)
{
    const GlobeSliderState &slider = this->globe.sliders[std::size_t(index)];
    const double label_height = std::ceil(cache->measure(QStringLiteral("Ag"), this->font).height());
    const std::function<void(const QString &, double)> centered_label =
        [this, canvas, cache, &column, &palette](const QString &text, double top)
    {
        const QSizeF size = cache->measure(text, this->font);
        drawText(canvas, cache, column.x + 0.5 * (column.width - size.width()), top, text, this->font,
                 palette.text);
    };
    double y = column.y + SliderColumnMarginPx;
    centered_label(slider.maximum_label, y);
    y += label_height + SliderColumnSpacingPx;
    const MapBgfxHudRect track{column.x, y, column.width, SliderHeightPx};
    this->slider_tracks[std::size_t(index)] = track;
    const double center_x = std::round(column.x + 0.5 * column.width);
    // Groove (QSlider vertical) and the handle at the value.
    canvas->fillRoundedRect(MapBgfxHudRect{center_x - 0.5 * SliderGrooveWidthPx, y + 0.5 * SliderHandleHeightPx,
                                           SliderGrooveWidthPx, SliderHeightPx - SliderHandleHeightPx},
                            2.0, withAlpha(palette.border, 160));
    const double fraction = std::clamp(slider.fraction, 0.0, 1.0);
    const double handle_y = y + (1.0 - fraction) * (SliderHeightPx - SliderHandleHeightPx);
    const Target target{Element::GlobeSlider, -1, index};
    QRgb handle_fill = palette.button;
    if (this->armed == target)
        handle_fill = palette.highlight;
    else if (this->hovered == target)
        handle_fill = lighter(palette.button, 106);
    const MapBgfxHudRect handle{center_x - 0.5 * SliderHandleWidthPx, handle_y, SliderHandleWidthPx,
                                SliderHandleHeightPx};
    canvas->fillRoundedRect(handle, ButtonRadiusPx, handle_fill);
    canvas->strokeRoundedRect(handle, ButtonRadiusPx, 1.0, palette.border);
    addHitBox(track, target, true, Cursor::Arrow, slider.tooltip);
    y += SliderHeightPx + SliderColumnSpacingPx;
    centered_label(slider.minimum_label, y);
    y += label_height + SliderColumnSpacingPx;
    centered_label(slider.value_label, y);
}

void MapBgfxHud::drawCompass(MapBgfxHudCanvas *canvas, MapBgfxHudTextCache *cache, double x, double y,
                             const Palette &palette)
{
    // MapCompassWidget's dial: face, ring, 24 ticks, N/E/S/W, needles (all
    // turned by the yaw), centre dot and the fixed heading marker on top.
    const MapBgfxHudRect dial{x, y, CompassDiameterPx, CompassDiameterPx};
    this->compass_rect = dial;
    this->blocking_panels.append(dial);
    const double inset = 2.5;
    const double radius = 0.5 * CompassDiameterPx - inset;
    const double cx = x + 0.5 * CompassDiameterPx;
    const double cy = y + 0.5 * CompassDiameterPx;
    const Target target{Element::Compass, -1, -1};
    canvas->fillCircle(cx, cy + 1.5, radius, qRgba(0, 0, 0, 85));
    QRgb face = withAlpha(palette.base, 245);
    if (this->armed == target)
        face = withAlpha(darker(palette.base, 106), 245);
    else if (this->hovered == target)
        face = withAlpha(lighter(palette.base, 103), 245);
    canvas->fillCircle(cx, cy, radius, face);
    canvas->strokeCircle(cx, cy, radius, 1.2, palette.border);
    const double ring_radius = radius - 5.0;
    canvas->strokeCircle(cx, cy, ring_radius, 1.0, withAlpha(palette.border, 130));

    const double yaw = this->globe.yaw_deg;
    const double tick_outer = ring_radius - 1.5;
    for (int tick = 0; tick < 24; ++tick)
    {
        const bool major = tick % 6 == 0;
        const bool medium = !major && tick % 3 == 0;
        const double length = major ? 7.0 : (medium ? 5.0 : 3.0);
        const double angle = yaw + 15.0 * double(tick);
        const MapBgfxHudPoint outer = rotatedPoint(cx, cy, 0.0, -tick_outer, angle);
        const MapBgfxHudPoint inner = rotatedPoint(cx, cy, 0.0, -tick_outer + length, angle);
        canvas->line(outer.x, outer.y, inner.x, inner.y, major ? 1.5 : 1.0, major ? palette.text : palette.border);
    }
    // Cardinal letters at their turned positions, upright.
    const QFont &letter_font = this->bold_font;
    struct Letter
    {
        const char *text;
        double x;
        double y;
        bool accent;
    };
    const Letter letters[4] = {{QT_TRANSLATE_NOOP("MapBgfxHud", "N"), 0.0, -radius + 17.0, true},
                    {QT_TRANSLATE_NOOP("MapBgfxHud", "E"), radius - 15.0, 0.0, false},
                    {QT_TRANSLATE_NOOP("MapBgfxHud", "S"), 0.0, radius - 18.0, false},
                    {QT_TRANSLATE_NOOP("MapBgfxHud", "W"), -radius + 15.0, 0.0, false}};
    for (const Letter &letter : letters)
    {
        const QString text = QCoreApplication::translate("MapBgfxHud", letter.text);
        const QSizeF size = cache->measure(text, letter_font);
        const MapBgfxHudPoint at = rotatedPoint(cx, cy, letter.x, letter.y, yaw);
        drawText(canvas, cache, at.x - 0.5 * size.width(), at.y - 0.5 * size.height(), text, letter_font,
                 letter.accent ? palette.highlight : palette.text);
    }
    canvas->fillTriangle(rotatedPoint(cx, cy, 0.0, -radius + 27.0, yaw), rotatedPoint(cx, cy, -5.0, 4.0, yaw),
                         rotatedPoint(cx, cy, 5.0, 4.0, yaw), palette.highlight);
    canvas->fillTriangle(rotatedPoint(cx, cy, 0.0, radius - 19.0, yaw), rotatedPoint(cx, cy, -4.0, -4.0, yaw),
                         rotatedPoint(cx, cy, 4.0, -4.0, yaw), palette.border);
    canvas->fillCircle(cx, cy, 3.5, palette.window);
    canvas->strokeCircle(cx, cy, 3.5, 1.0, palette.text);
    const double top = cy - radius;
    canvas->fillTriangle(MapBgfxHudPoint{cx, top + 1.0}, MapBgfxHudPoint{cx - 4.0, top + 7.0},
                         MapBgfxHudPoint{cx + 4.0, top + 7.0}, palette.text);
    addHitBox(dial, target, true, Cursor::PointingHand,
              tr("Compass\nClick: animate back to north\nDrag or mouse wheel: rotate map"));
}

void MapBgfxHud::joystick(MapBgfxHudCanvas *canvas, const FrameInputs &inputs, const Palette &palette)
{
    // A ring with an arrow towards each side and the knob inside, shown at
    // the deflection the map reports while a drag runs (setJoystick()).
    const double x = this->right_to_left ? MarginPx
        : std::max(MarginPx, inputs.viewport.width() - MarginPx - JoystickDiameterPx);
    const double y = MarginPx;
    const MapBgfxHudRect rect{x, y, JoystickDiameterPx, JoystickDiameterPx};
    this->joystick_rect = rect;
    this->blocking_panels.append(rect);
    const Target target{Element::Joystick, -1, -1};
    const double radius = 0.5 * JoystickDiameterPx - 2.5;
    const double cx = x + 0.5 * JoystickDiameterPx;
    const double cy = y + 0.5 * JoystickDiameterPx;
    canvas->fillCircle(cx, cy + 1.5, radius, qRgba(0, 0, 0, 85));
    canvas->fillCircle(cx, cy, radius, palette.panel);
    canvas->strokeCircle(cx, cy, radius, 1.2, palette.border);

    // Arrows glow (highlight colour) towards where the view moves: the
    // knob's lean while dragged, the held keyboard pan keys.
    const double deflection_x = this->joystick_active ? this->joystick_deflection.x() : 0.0;
    const double deflection_y = this->joystick_active ? this->joystick_deflection.y() : 0.0;
    const double key_x = this->keyboard_pan_direction.x();
    const double key_y = this->keyboard_pan_direction.y();
    struct Arrow
    {
        double direction_x;
        double direction_y;
        double lean;
    };
    const Arrow arrows[4] = {{0.0, -1.0, std::max(-deflection_y, -key_y)},
                             {1.0, 0.0, std::max(deflection_x, key_x)},
                             {0.0, 1.0, std::max(deflection_y, key_y)},
                             {-1.0, 0.0, std::max(-deflection_x, -key_x)}};
    for (const Arrow &arrow : arrows)
    {
        const double tip = radius - 4.0;
        const double base = radius - 11.0;
        const double half_width = 6.0;
        const MapBgfxHudPoint a{cx + arrow.direction_x * tip, cy + arrow.direction_y * tip};
        const MapBgfxHudPoint b{cx + arrow.direction_x * base - arrow.direction_y * half_width,
                                cy + arrow.direction_y * base + arrow.direction_x * half_width};
        const MapBgfxHudPoint c{cx + arrow.direction_x * base + arrow.direction_y * half_width,
                                cy + arrow.direction_y * base - arrow.direction_x * half_width};
        canvas->fillTriangle(a, b, c, arrow.lean > 0.3 ? palette.highlight : palette.border);
    }

    // Knob.
    const double knob_radius = 0.5 * JoystickKnobDiameterPx;
    const double knob_x = cx + deflection_x * JoystickKnobTravelPx;
    const double knob_y = cy + deflection_y * JoystickKnobTravelPx;
    QRgb knob = palette.button;
    if (this->joystick_active)
        knob = darker(palette.button, 112);
    else if (this->hovered == target)
        knob = lighter(palette.button, 106);
    canvas->fillCircle(knob_x, knob_y + 1.0, knob_radius, qRgba(0, 0, 0, 70));
    canvas->fillCircle(knob_x, knob_y, knob_radius, knob);
    canvas->strokeCircle(knob_x, knob_y, knob_radius, 1.2,
                         this->joystick_active ? palette.highlight : palette.border);
    canvas->strokeCircle(knob_x, knob_y, knob_radius - 5.0, 1.0, withAlpha(palette.border, 110));

    // The configured pan keys under the description; the arrow keys always
    // pan too, Shift makes either faster.
    const std::function<QString(const QString &, const QString &, const QString &)> key_line =
        [](const QString &name, const QString &configured, const QString &arrow)
    {
        return configured.isEmpty() ? QStringLiteral("\n%1: %2").arg(name, arrow)
                                    : QStringLiteral("\n%1: %2, %3").arg(name, configured, arrow);
    };
    const NavigationKeys &keys = this->navigation_keys;
    addHitBox(rect, target, true, Cursor::PointingHand,
              tr("Pan joystick\nPress and push the mouse: the map pans in that direction,\n"
                 "faster the further you push. Release to stop. Mouse wheel: zoom.\n\nKeys:")
                  + key_line(tr("Up"), keys.pan_up, QStringLiteral("\u2191"))
                  + key_line(tr("Down"), keys.pan_down, QStringLiteral("\u2193"))
                  + key_line(tr("Left"), keys.pan_left, QStringLiteral("\u2190"))
                  + key_line(tr("Right"), keys.pan_right, QStringLiteral("\u2192"))
                  + tr("\nFaster: hold Shift"));
}

void MapBgfxHud::zoomButtons(MapBgfxHudCanvas *canvas, MapBgfxHudTextCache *cache, const FrameInputs &inputs,
                             const Palette &palette)
{
    // One panel centred under the joystick: zoom in on top, zoom out below
    // (the icons of the former sidebar buttons).
    const double ratio = cache->devicePixelRatio();
    const double width = ZoomButtonExtentPx + 2.0 * FramePaddingPx;
    const double joystick_x = this->right_to_left ? MarginPx
        : std::max(MarginPx, inputs.viewport.width() - MarginPx - JoystickDiameterPx);
    const MapBgfxHudRect frame{std::floor(joystick_x + 0.5 * (JoystickDiameterPx - width)),
                               MarginPx + JoystickDiameterPx + PanelSpacingPx, width,
                               2.0 * ZoomButtonExtentPx + ControlsSpacingPx + 2.0 * FramePaddingPx};
    this->zoom_rect = frame;
    drawPanel(canvas, frame, palette);
    struct ZoomButton
    {
        Element element;
        const QImage *image;
        const char *key;
        QString tooltip;
    };
    const ZoomButton buttons[2] = {{Element::ZoomIn, &this->zoom_in_image, "zoom-in", tr("Zoom in")},
                                   {Element::ZoomOut, &this->zoom_out_image, "zoom-out", tr("Zoom out")}};
    // The configured key under the description.
    const QString keys[2] = {this->navigation_keys.zoom_in, this->navigation_keys.zoom_out};
    int index = 0;
    double y = frame.y + FramePaddingPx;
    for (const ZoomButton &button : buttons)
    {
        const MapBgfxHudRect rect{frame.x + FramePaddingPx, y, ZoomButtonExtentPx, ZoomButtonExtentPx};
        const QString &key = keys[index++];
        drawButton(canvas, cache, rect, QString(), Target{button.element, -1, -1}, true, false, palette,
                   button.tooltip
                       + tr("\nMouse wheel over the joystick or here: zoom\n\nKey: %1")
                             .arg(key.isEmpty() ? tr("none") : key));
        if (!button.image->isNull())
        {
            const double icon_extent = ZoomButtonExtentPx - 6.0;
            const MapBgfxHudSprite sprite = cache->image(QString::fromLatin1(button.key), *button.image,
                                                         QSizeF(icon_extent, icon_extent));
            canvas->sprite(snap(rect.x + 3.0, ratio), snap(rect.y + 3.0, ratio), sprite, 0xffffffffu);
        }
        y += ZoomButtonExtentPx + ControlsSpacingPx;
    }
}

void MapBgfxHud::globeControls(MapBgfxHudCanvas *canvas, MapBgfxHudTextCache *cache,
                               const FrameInputs &inputs, const Palette &palette)
{
    this->compass_rect = MapBgfxHudRect();
    if (!this->globe.visible)
        return;
    const double viewport_width = inputs.viewport.width();
    const double viewport_height = inputs.viewport.height();
    const double label_height = std::ceil(cache->measure(QStringLiteral("Ag"), this->font).height());

    // Camera sliders (MapMonitorVerticalControlsHudWidget), bottom left.
    const double column_height = 2.0 * SliderColumnMarginPx + 3.0 * label_height + SliderHeightPx
        + 3.0 * SliderColumnSpacingPx;
    const double sliders_width = 2.0 * SliderPanelPaddingPx
        + double(GlobeSliderCount) * SliderColumnWidthPx;
    const double sliders_x = this->right_to_left
        ? std::max(MarginPx, viewport_width - MarginPx - sliders_width) : MarginPx;
    const MapBgfxHudRect sliders{sliders_x,
                                 std::max(MarginPx, viewport_height - MarginPx - column_height
                                                        - 2.0 * SliderPanelPaddingPx),
                                 sliders_width,
                                 column_height + 2.0 * SliderPanelPaddingPx};
    drawPanel(canvas, sliders, palette);
    for (int index = 0; index < GlobeSliderCount; ++index)
    {
        drawSlider(canvas, cache,
                   MapBgfxHudRect{sliders.x + SliderPanelPaddingPx
                                      + double(this->right_to_left ? GlobeSliderCount - 1 - index : index)
                                            * SliderColumnWidthPx,
                                  sliders.y + SliderPanelPaddingPx, SliderColumnWidthPx, column_height},
                   index, palette);
    }

    // Underground mode (MapMonitorUndergroundHudWidget's combo as three
    // buttons), bottom aligned to its right.
    const QString underground_labels[3] = {tr("X-Ray"), tr("Hide"), tr("Solid")};
    const QString underground_tooltip = tr(
        "Underground network display\n"
        "X-Ray: show actual underground pipe sections with a distinct pattern.\n"
        "Hide: let terrain hide the network normally.\n"
        "Solid: show the network through terrain without an underground pattern.");
    double button_width = 0.0;
    for (const QString &label : underground_labels)
        button_width = std::max(button_width, buttonWidth(cache, label));
    const double button_height = buttonHeight(cache);
    const double underground_height = 2.0 * UndergroundPaddingPx + 3.0 * button_height + 2.0 * UndergroundSpacingPx;
    const double underground_width = button_width + 2.0 * UndergroundPaddingPx;
    const double underground_x = this->right_to_left
        ? sliders.x - ControlsSpacingPx - underground_width
        : sliders.right() + ControlsSpacingPx;
    const MapBgfxHudRect underground{underground_x,
                                     std::max(MarginPx, viewport_height - MarginPx - underground_height),
                                     underground_width, underground_height};
    drawPanel(canvas, underground, palette);
    for (int mode = 0; mode < 3; ++mode)
    {
        drawButton(canvas, cache,
                   MapBgfxHudRect{underground.x + UndergroundPaddingPx,
                                  underground.y + UndergroundPaddingPx
                                      + double(mode) * (button_height + UndergroundSpacingPx),
                                  button_width, button_height},
                   underground_labels[mode], Target{Element::GlobeUnderground, -1, mode}, true,
                   this->globe.underground_mode == mode, palette, underground_tooltip);
    }

    // Compass with its heading label, 8 px to the right.
    const QString heading = compassHeadingText(this->globe.yaw_deg);
    const QSizeF heading_size = cache->measure(heading, this->font);
    const double label_panel_width = std::max(CompassDiameterPx,
                                              std::ceil(heading_size.width() + 2.0 * CompassLabelPaddingPx));
    const double label_panel_height = std::ceil(label_height + 2.0 * DownloadMarginVerticalPx);
    const double compass_block_height = CompassDiameterPx + CompassLabelSpacingPx + label_panel_height;
    const double compass_x = this->right_to_left
        ? underground.x - CompassGapPx - label_panel_width
        : underground.right() + CompassGapPx;
    const double compass_y = std::max(MarginPx, viewport_height - MarginPx - compass_block_height);
    drawCompass(canvas, cache, compass_x + 0.5 * (label_panel_width - CompassDiameterPx), compass_y, palette);
    const MapBgfxHudRect heading_panel{compass_x, compass_y + CompassDiameterPx + CompassLabelSpacingPx,
                                       label_panel_width, label_panel_height};
    drawPanel(canvas, heading_panel, palette);
    drawText(canvas, cache, heading_panel.x + 0.5 * (heading_panel.width - heading_size.width()),
             heading_panel.y + 0.5 * (heading_panel.height - heading_size.height()), heading, this->font,
             palette.text);

    // Globe scale: right of the compass, above the controls when the
    // viewport is too narrow (positionDesktopHudWidgets()).
    double scale_x = this->right_to_left
        ? compass_x - CompassGapPx - ScaleWidthPx
        : compass_x + label_panel_width + CompassGapPx;
    double scale_y = std::max(MarginPx, viewport_height - ScaleHeightPx - MarginPx);
    if (scale_x < MarginPx || scale_x + ScaleWidthPx > viewport_width - MarginPx)
    {
        scale_x = this->right_to_left
            ? std::max(MarginPx, viewport_width - ScaleWidthPx - MarginPx) : MarginPx;
        scale_y = std::max(MarginPx, std::min({sliders.y, underground.y, compass_y}) - ScaleHeightPx - CompassGapPx);
        this->bottom_controls_width = this->right_to_left ? viewport_width - compass_x : heading_panel.right();
    }
    else
    {
        this->bottom_controls_width = this->right_to_left ? viewport_width - scale_x : scale_x + ScaleWidthPx;
    }
    drawScalePanel(canvas, cache, scale_x, scale_y, this->globe.scale, palette);
}

// --- Legend ---------------------------------------------------------------------

QString MapBgfxHud::formatLegendValue(double value)
{
    // MapSymbologyRampWidget::formatValue().
    if (!std::isfinite(value))
        return QStringLiteral("—");

    const QLocale locale;
    const double absolute_value = std::abs(value);
    if (absolute_value == 0.0)
        return locale.toString(0.0, 'f', 2);

    const int decimal_exponent = static_cast<int>(std::floor(std::log10(absolute_value)));
    if (decimal_exponent >= 3 || decimal_exponent <= -3)
        return locale.toString(value, 'e', 2);

    const int decimal_places = std::max(0, 2 - decimal_exponent);
    const double decimal_factor = std::pow(10.0, decimal_places);
    const double rounded_value = std::round(value * decimal_factor) / decimal_factor;
    if (std::abs(rounded_value) >= 1000.0)
        return locale.toString(value, 'e', 2);

    return locale.toString(value, 'f', decimal_places);
}

QRgb MapBgfxHud::rampColor(const LegendRamp &ramp, double fraction)
{
    // networkSymbologyInterpolatedRampColor() on stops that already carry
    // the flip.
    if (ramp.colors.isEmpty())
        return qRgb(128, 128, 128);
    const int count = int(ramp.colors.size());
    const double scaled = std::clamp(fraction, 0.0, 1.0) * double(count - 1);
    const int left_index = std::min(count - 1, int(std::floor(scaled)));
    const int right_index = std::min(count - 1, left_index + 1);
    const double ratio = scaled - double(left_index);
    const QRgb interpolated = MapBgfxHudCanvas::interpolateArgb(
        ramp.colors.at(left_index), ramp.colors.at(right_index), ratio);
    return qRgb(qRed(interpolated), qGreen(interpolated), qBlue(interpolated));
}

QString MapBgfxHud::rampTooltip(const LegendRamp &ramp) const
{
    // MapSymbologyRampWidget::updateToolTip().
    QString palette_name;
    for (const LegendPaletteChoice &choice : this->legend_content.palettes)
    {
        if (choice.value == ramp.palette)
            palette_name = choice.name;
    }
    const QString unit_suffix = ramp.unit.isEmpty()
        ? QString()
        : QStringLiteral(" %1").arg(ramp.unit);
    const QString palette_text = ramp.flipped
        ? tr("%1 · flipped").arg(palette_name)
        : palette_name;
    if (!rampFinite(ramp))
        return tr("Colors: %1\nClick to choose colors").arg(palette_text)
            + (ramp.note.isEmpty() ? QString() : QStringLiteral("\n") + ramp.note);
    return tr("Minimum: %1%3\nMaximum: %2%3\nColors: %4\nClick to choose colors")
        .arg(formatLegendValue(ramp.minimum), formatLegendValue(ramp.maximum), unit_suffix,
             palette_text) + (ramp.note.isEmpty() ? QString() : QStringLiteral("\n") + ramp.note);
}

double MapBgfxHud::comboHeight(MapBgfxHudTextCache *cache) const
{
    return std::ceil(cache->measure(QStringLiteral("Ag"), this->font).height()
                     + 2.0 * ComboPaddingVerticalPx);
}

double MapBgfxHud::comboItemHeight(MapBgfxHudTextCache *cache) const
{
    return std::ceil(cache->measure(QStringLiteral("Ag"), this->font).height()
                     + 2.0 * ComboItemPaddingVerticalPx);
}

void MapBgfxHud::legendPanel(MapBgfxHudCanvas *canvas, MapBgfxHudTextCache *cache,
                             const FrameInputs &inputs, const Palette &palette)
{
    this->legend_rect = MapBgfxHudRect();
    this->legend_combo_rects.fill(MapBgfxHudRect());
    this->legend_ramp_rects.fill(MapBgfxHudRect());
    if (!this->legend_content.visible)
        return;

    const double viewport_width = inputs.viewport.width();
    const double viewport_height = inputs.viewport.height();
    // Fixed width like the QWidget HUD; narrower only when the map is.
    const double width = std::min(LegendWidthPx, viewport_width - 2.0 * MarginPx);
    if (width < 2.0 * LegendPaddingPx + 2.0 * ComboArrowAreaPx)
        return;
    const double combo_height = comboHeight(cache);
    double content_height = 0.0;
    int rows = 0;
    for (const LegendGroup &group : this->legend_content.groups)
    {
        if (group.items.isEmpty()) continue;
        content_height += combo_height;
        ++rows;
        if (group.ramp.visible)
        {
            content_height += LegendRampRowHeightPx;
            ++rows;
        }
    }
    if (rows == 0) return;
    const double height = 2.0 * LegendPaddingPx + content_height
        + LegendSpacingPx * double(std::max(0, rows - 1));
    // Bottom right (positionDesktopHudWidgets()).
    const MapBgfxHudRect panel{this->right_to_left ? MarginPx
                                   : std::max(MarginPx, viewport_width - width - MarginPx),
                               std::max(MarginPx, viewport_height - height - bottomMargin()),
                               width, height};
    drawPanel(canvas, panel, palette);
    this->legend_rect = panel;

    const double inner_x = panel.x + LegendPaddingPx;
    const double inner_width = width - 2.0 * LegendPaddingPx;
    double y = panel.y + LegendPaddingPx;
    bool first = true;
    for (int group = 0; group < LegendGroupCount; ++group)
    {
        if (this->legend_content.groups[std::size_t(group)].items.isEmpty()) continue;
        if (!first)
            y += LegendSpacingPx;
        first = false;
        const MapBgfxHudRect combo{inner_x, y, inner_width, combo_height};
        this->legend_combo_rects[std::size_t(group)] = combo;
        drawCombo(canvas, cache, combo, group, palette);
        y += combo_height;
        if (this->legend_content.groups[std::size_t(group)].ramp.visible)
        {
            y += LegendSpacingPx;
            drawRampRow(canvas, cache, MapBgfxHudRect{inner_x, y, inner_width,
                                                      LegendRampRowHeightPx},
                        group, palette);
            y += LegendRampRowHeightPx;
        }
    }
    drawHoverSwatch(canvas, cache, palette);
}

void MapBgfxHud::drawCombo(MapBgfxHudCanvas *canvas, MapBgfxHudTextCache *cache,
                           const MapBgfxHudRect &rect, int group, const Palette &palette)
{
    const LegendGroup &content = this->legend_content.groups[std::size_t(group)];
    const Target target{Element::LegendCombo, group, -1};
    const bool open = this->open_combo == group;
    QRgb fill = palette.button;
    if (open)
        fill = darker(palette.button, 106);
    else if (this->hovered == target)
        fill = lighter(palette.button, 106);
    canvas->fillRoundedRect(rect, ButtonRadiusPx, fill);
    canvas->strokeRoundedRect(rect, ButtonRadiusPx, 1.0, open ? palette.highlight : palette.border);

    // Current item, elided like QComboBox's label.
    const QString text = content.items.value(content.current);
    const double available = rect.width - ComboTextPaddingPx - ComboArrowAreaPx;
    const QString shown = QFontMetricsF(this->font).elidedText(
        text, this->right_to_left ? Qt::ElideLeft : Qt::ElideRight, available);
    const QSizeF size = cache->measure(shown, this->font);
    const double text_x = this->right_to_left
        ? rect.right() - ComboTextPaddingPx - size.width() : rect.x + ComboTextPaddingPx;
    drawText(canvas, cache, text_x, rect.y + 0.5 * (rect.height - size.height()),
             shown, this->font, palette.button_text);

    if (content.items.size() == 1) return;
    // Drop-down arrow.
    const double center_x = this->right_to_left
        ? rect.x + 0.5 * ComboArrowAreaPx : rect.right() - 0.5 * ComboArrowAreaPx;
    const double center_y = rect.y + 0.5 * rect.height;
    canvas->fillTriangle(MapBgfxHudPoint{center_x - ComboArrowHalfWidthPx, center_y - ComboArrowHalfHeightPx},
                         MapBgfxHudPoint{center_x + ComboArrowHalfWidthPx, center_y - ComboArrowHalfHeightPx},
                         MapBgfxHudPoint{center_x, center_y + ComboArrowHalfHeightPx},
                         palette.button_text);
    addHitBox(rect, target, true, Cursor::PointingHand);
}

void MapBgfxHud::drawRampRow(MapBgfxHudCanvas *canvas, MapBgfxHudTextCache *cache,
                             const MapBgfxHudRect &row, int group, const Palette &palette)
{
    const LegendRamp &ramp = this->legend_content.groups[std::size_t(group)].ramp;
    const MapBgfxHudRect bar{row.x + LegendRampInsetXPx, row.y + LegendRampInsetYPx,
                             row.width - 2.0 * LegendRampInsetXPx, LegendRampHeightPx};
    this->legend_ramp_rects[std::size_t(group)] = bar;
    const bool finite = rampFinite(ramp);
    const bool uniform = rampUniform(ramp);
    const QString tooltip = rampTooltip(ramp);
    // The whole row carries the widget's tooltip; the bar is the click
    // target for the palette menu (cross cursor only with finite values).
    addHitBox(row, Target{Element::LegendRampRow, group, -1}, true, Cursor::Arrow, tooltip);
    addHitBox(bar, Target{Element::LegendRamp, group, -1}, true,
              finite ? Cursor::Cross : Cursor::Arrow, tooltip);

    if (!finite)
    {
        if (ramp.colors.size() >= 2)
            canvas->fillHorizontalGradient(bar, RampRadiusPx, ramp.colors);
        else
            canvas->fillRoundedRect(bar, RampRadiusPx, palette.alternate_base);
        canvas->strokeRoundedRect(bar, RampRadiusPx, 1.0, palette.border);
        const QString text = tr("No finite values");
        const QSizeF size = cache->measure(text, this->font);
        drawText(canvas, cache, row.x + 0.5 * (row.width - size.width()),
                 bar.bottom() + RampTickGapPx + RampTickLengthPx + RampLabelGapPx, text, this->font, palette.text);
        return;
    }

    if (uniform || ramp.colors.size() < 2)
        canvas->fillRoundedRect(bar, RampRadiusPx, rampColor(ramp, 0.5));
    else
        canvas->fillHorizontalGradient(bar, RampRadiusPx, ramp.colors);
    canvas->strokeRoundedRect(bar, RampRadiusPx, 1.0, palette.border);
    drawRampLabels(canvas, cache, row, bar, ramp, uniform, palette);
}

int MapBgfxHud::rampLabelCount(MapBgfxHudTextCache *cache, const LegendRamp &ramp,
                               double ramp_width) const
{
    // MapSymbologyRampWidget::labelCountForWidth(): 7, 5 or 3 labels,
    // whichever is the densest set that does not collide.
    if (!rampFinite(ramp) || rampUniform(ramp))
        return 7;

    const double minimum_gap = std::max(6.0, cache->measure(QStringLiteral("  "),
                                                            this->legend_label_font).width());
    const std::array<int, 3> label_counts = {{7, 5, 3}};
    for (const int label_count : label_counts)
    {
        double previous_right = -minimum_gap;
        bool fits = true;
        for (int index = 0; index < label_count; ++index)
        {
            const double fraction = double(index) / double(label_count - 1);
            const double value = ramp.valueAt(fraction);
            const double text_width =
                cache->measure(formatLegendValue(value), this->legend_label_font).width() + 2.0;
            const double label_center_x = ramp_width * fraction;
            double label_left = label_center_x - text_width * 0.5;
            double label_right = label_center_x + text_width * 0.5;
            if (index == 0)
            {
                label_left = 0.0;
                label_right = text_width;
            }
            else if (index + 1 == label_count)
            {
                label_left = ramp_width - text_width;
                label_right = ramp_width;
            }
            if (label_left < 0.0 || label_right > ramp_width
                || (index > 0 && label_left - previous_right < minimum_gap))
            {
                fits = false;
                break;
            }
            previous_right = label_right;
        }
        if (fits)
            return label_count;
    }
    return 3;
}

void MapBgfxHud::drawRampLabels(MapBgfxHudCanvas *canvas, MapBgfxHudTextCache *cache,
                                const MapBgfxHudRect &row, const MapBgfxHudRect &ramp,
                                const LegendRamp &content, bool uniform, const Palette &palette)
{
    Q_UNUSED(row)
    // MapSymbologyRampWidget::drawTicksAndLabels(): 1 px ticks 2 px below
    // the ramp, labels 2 px below the ticks; first label left aligned, last
    // right aligned, the others centred on their tick.
    const double tick_top = ramp.bottom() + RampTickGapPx;
    const double tick_bottom = tick_top + RampTickLengthPx;
    const int label_count = rampLabelCount(cache, content, ramp.width);
    for (int index = 0; index < label_count; ++index)
    {
        const double fraction = double(index) / double(label_count - 1);
        const double x = ramp.x + ramp.width * fraction;
        canvas->line(x, tick_top, x, tick_bottom, 1.0, palette.text);
    }

    const double label_top = tick_bottom + RampLabelGapPx;
    if (uniform)
    {
        const QString text = tr("%1 · uniform").arg(formatLegendValue(content.minimum));
        const QSizeF size = cache->measure(text, this->legend_label_font);
        drawText(canvas, cache, ramp.x + 0.5 * (ramp.width - size.width()), label_top, text,
                 this->legend_label_font, palette.text);
        return;
    }

    for (int index = 0; index < label_count; ++index)
    {
        const double fraction = double(index) / double(label_count - 1);
        const double value = content.valueAt(fraction);
        const QString text = formatLegendValue(value);
        const double advance = cache->measure(text, this->legend_label_font).width();
        double x = ramp.x + ramp.width * fraction - 0.5 * advance;
        if (index == 0)
            x = ramp.x;
        else if (index + 1 == label_count)
            x = ramp.right() - advance;
        drawText(canvas, cache, x, label_top, text, this->legend_label_font, palette.text);
    }
}

void MapBgfxHud::drawHoverSwatch(MapBgfxHudCanvas *canvas, MapBgfxHudTextCache *cache,
                                 const Palette &palette)
{
    // MapSymbologyHoverSwatch: while the pointer is over a finite ramp (and
    // nothing is pressed or popped up), a 96 x 52 chip above the pointer
    // with the colour and value at that position. It stays inside the
    // legend (the QWidget swatch is a child of the legend widget).
    if (this->hovered.element != Element::LegendRamp || popupOpen()
        || this->armed.element != Element::None || !this->pointer_inside)
    {
        return;
    }
    const int group = this->hovered.group;
    if (group < 0 || group >= LegendGroupCount)
        return;
    const LegendRamp &ramp = this->legend_content.groups[std::size_t(group)].ramp;
    const MapBgfxHudRect &bar = this->legend_ramp_rects[std::size_t(group)];
    if (!ramp.visible || !rampFinite(ramp) || !bar.contains(this->pointer_x, this->pointer_y))
        return;

    const bool uniform = rampUniform(ramp);
    const double fraction = std::clamp((this->pointer_x - bar.x) / bar.width, 0.0, 1.0);
    const double anchor_x = std::round(bar.x + bar.width * fraction);
    const double anchor_y = std::round(bar.y);
    const MapBgfxHudRect &legend = this->legend_rect;
    double x = anchor_x - std::floor(0.5 * LegendSwatchWidthPx);
    double y = anchor_y - LegendSwatchHeightPx - SwatchGapPx;
    x = std::clamp(x, legend.x + SwatchEdgePx,
                   std::max(legend.x + SwatchEdgePx,
                            legend.right() - LegendSwatchWidthPx - SwatchEdgePx));
    if (y < legend.y + SwatchEdgePx)
        y = anchor_y + std::round(bar.height) + SwatchGapPx;
    const MapBgfxHudRect swatch{x, y, LegendSwatchWidthPx, LegendSwatchHeightPx};

    const double value = uniform
        ? ramp.minimum
        : ramp.valueAt(fraction);
    canvas->fillRoundedRect(swatch, SwatchRadiusPx, rampColor(ramp, uniform ? 0.5 : fraction));
    canvas->strokeRoundedRect(swatch, SwatchRadiusPx, 1.0, palette.border);
    const QString text = formatLegendValue(value);
    const QSizeF size = cache->measure(text, this->legend_value_font);
    const double text_x = swatch.x + 0.5 * (swatch.width - size.width());
    const double text_y = swatch.y + 0.5 * (swatch.height - size.height());
    // Dark shadow 1 px down-right, then white: readable on any ramp colour.
    drawText(canvas, cache, text_x + 1.0, text_y + 1.0, text, this->legend_value_font,
             qRgba(0, 0, 0, 180));
    drawText(canvas, cache, text_x, text_y, text, this->legend_value_font, qRgb(255, 255, 255));
}

void MapBgfxHud::comboPopup(MapBgfxHudCanvas *canvas, MapBgfxHudTextCache *cache,
                            const FrameInputs &inputs, const Palette &palette)
{
    this->combo_list_rect = MapBgfxHudRect();
    this->combo_visible_rows = 0;
    if (this->open_combo < 0 || this->open_combo >= LegendGroupCount)
        return;
    const LegendGroup &content = this->legend_content.groups[std::size_t(this->open_combo)];
    const MapBgfxHudRect &combo = this->legend_combo_rects[std::size_t(this->open_combo)];
    const int count = int(content.items.size());
    if (count == 0 || !(combo.width > 0.0))
        return;

    // Drop-down below the combo, or above when it only fits there, tall
    // enough for every entry. Only when neither side has room for all of
    // them does the list take the larger side and scroll (with a scroll
    // bar).
    const double viewport_width = inputs.viewport.width();
    const double viewport_height = inputs.viewport.height();
    const double item_height = comboItemHeight(cache);
    int rows = count;
    double list_height = double(rows) * item_height + 2.0 * PopupFramePx;
    const double space_below = viewport_height - ViewportEdgePx - combo.bottom();
    const double space_above = combo.y - ViewportEdgePx;
    bool below = true;
    if (list_height > space_below)
    {
        if (list_height <= space_above)
        {
            below = false;
        }
        else
        {
            below = space_below >= space_above;
            const double space = std::max(space_below, space_above);
            rows = std::clamp(int(std::floor((space - 2.0 * PopupFramePx) / item_height)), 1, rows);
            list_height = double(rows) * item_height + 2.0 * PopupFramePx;
        }
    }
    const double x = std::max(ViewportEdgePx,
                              std::min(combo.x, viewport_width - ViewportEdgePx - combo.width));
    const MapBgfxHudRect list{x, below ? combo.bottom() : combo.y - list_height, combo.width,
                              list_height};
    this->combo_list_rect = list;
    this->combo_visible_rows = rows;
    if (this->combo_center_pending)
    {
        // Opened just now: the current entry in the middle where possible.
        this->combo_scroll = content.current - rows / 2;
        this->combo_center_pending = false;
    }
    this->combo_scroll = std::clamp(this->combo_scroll, 0, count - rows);

    canvas->fillRect(list, palette.base);
    canvas->strokeRoundedRect(list, 0.0, PopupFramePx, palette.border);
    addHitBox(list, Target{Element::Popup, this->open_combo, PopupComboList}, true, Cursor::Arrow);

    const bool scrollable = count > rows;
    const double scroll_width = scrollable ? ComboScrollBarWidthPx : 0.0;
    const bool hovering_item = this->hovered.element == Element::LegendComboItem;
    for (int row = 0; row < rows; ++row)
    {
        const int index = this->combo_scroll + row;
        const MapBgfxHudRect item{list.x + PopupFramePx
                                      + (this->right_to_left ? scroll_width : 0.0),
                                  list.y + PopupFramePx + double(row) * item_height,
                                  list.width - 2.0 * PopupFramePx - scroll_width, item_height};
        const Target target{Element::LegendComboItem, this->open_combo, index};
        // The hovered row, or the current one while nothing is hovered.
        const bool highlighted = hovering_item ? this->hovered == target : index == content.current;
        if (highlighted)
            canvas->fillRect(item, palette.highlight);
        const QString shown = QFontMetricsF(this->font).elidedText(
            content.items.at(index), this->right_to_left ? Qt::ElideLeft : Qt::ElideRight,
            item.width - 2.0 * ComboItemPaddingHorizontalPx);
        const QSizeF size = cache->measure(shown, this->font);
        const double text_x = this->right_to_left
            ? item.right() - ComboItemPaddingHorizontalPx - size.width()
            : item.x + ComboItemPaddingHorizontalPx;
        drawText(canvas, cache, text_x,
                 item.y + 0.5 * (item.height - size.height()), shown, this->font,
                 highlighted ? palette.highlighted_text : palette.text);
        addHitBox(item, target, true, Cursor::PointingHand);
    }

    this->combo_track_rect = MapBgfxHudRect();
    this->combo_thumb_rect = MapBgfxHudRect();
    if (scrollable)
    {
        // Track (separated from the rows by a line) and a thumb whose length
        // is the visible share of the list, readable on light and dark
        // palettes: text colour at low alpha, stronger on hover, highlight
        // while dragged.
        const MapBgfxHudRect track{this->right_to_left ? list.x + PopupFramePx
                                        : list.right() - PopupFramePx - scroll_width,
                                   list.y + PopupFramePx, scroll_width,
                                   list.height - 2.0 * PopupFramePx};
        canvas->fillRect(track, withAlpha(palette.text, 22));
        const double separator_x = this->right_to_left ? track.right() - 0.5
                                                      : track.x + 0.5;
        canvas->line(separator_x, track.y, separator_x, track.bottom(), 1.0,
                     withAlpha(palette.border, 160));
        const double inner_height = track.height - 2.0 * ComboScrollThumbInsetPx;
        const double thumb_height = std::min(inner_height, std::max(ComboScrollThumbMinimumPx,
            inner_height * double(rows) / double(count)));
        const double thumb_y = track.y + ComboScrollThumbInsetPx
            + (inner_height - thumb_height) * double(this->combo_scroll) / double(count - rows);
        const MapBgfxHudRect thumb{track.x + ComboScrollThumbInsetPx + 0.5, thumb_y,
                                   track.width - 2.0 * ComboScrollThumbInsetPx - 0.5,
                                   thumb_height};
        this->combo_track_rect = track;
        this->combo_thumb_rect = thumb;
        const Target target{Element::LegendComboScroll, this->open_combo, -1};
        QRgb thumb_color = withAlpha(palette.text, 95);
        if (this->armed == target)
            thumb_color = palette.highlight;
        else if (this->hovered == target && this->pointer_inside
                 && thumb.contains(this->pointer_x, this->pointer_y))
            thumb_color = withAlpha(palette.text, 150);
        canvas->fillRoundedRect(thumb, 0.5 * thumb.width, thumb_color);
        addHitBox(track, target, true, Cursor::Arrow);
    }
}

void MapBgfxHud::paletteMenu(MapBgfxHudCanvas *canvas, MapBgfxHudTextCache *cache,
                             const FrameInputs &inputs, const Palette &palette)
{
    if (this->open_palette_menu < 0 || this->open_palette_menu >= LegendGroupCount)
        return;
    const int group = this->open_palette_menu;
    const LegendRamp &ramp = this->legend_content.groups[std::size_t(group)].ramp;
    const MapBgfxHudRect &bar = this->legend_ramp_rects[std::size_t(group)];
    const QVector<LegendPaletteChoice> &choices = this->legend_content.palettes;
    if (!(bar.width > 0.0) || choices.isEmpty())
        return;

    const double viewport_width = inputs.viewport.width();
    const double viewport_height = inputs.viewport.height();
    const double text_height = cache->measure(QStringLiteral("Ag"), this->font).height();
    double label_width = 0.0;
    int sections = 0;
    for (qsizetype index = 0; index < choices.size(); ++index)
    {
        label_width = std::max(label_width, cache->measure(choices.at(index).name, this->font).width());
        if (index == 0 || choices.at(index).diverging != choices.at(index - 1).diverging)
            ++sections;
    }
    label_width = std::ceil(label_width + MenuLabelExtraWidthPx);
    const QString flip_text = tr("Flip");
    const double flip_width = buttonWidth(cache, flip_text);
    const double row_height = PalettePreviewHeightPx + 2.0 * MenuRowMarginVerticalPx;
    const double section_height = std::ceil(text_height + MenuSectionPaddingPx);
    const double action_height = std::ceil(text_height + MenuActionPaddingPx);
    const double width = 2.0 * MenuPaddingPx + 2.0 * MenuRowMarginHorizontalPx + label_width
        + MenuRowSpacingPx + PalettePreviewWidthPx + MenuRowSpacingPx + flip_width;
    const double height = 2.0 * MenuPaddingPx + double(sections) * section_height
        + double(choices.size()) * row_height + MenuSeparatorHeightPx + action_height;

    // QMenu::popup() at the ramp widget's left edge, 4 px below the ramp;
    // above the ramp when it does not fit below; always inside the map.
    const double anchor_x = this->right_to_left
        ? bar.right() + LegendRampInsetXPx - width : bar.x - LegendRampInsetXPx;
    double x = std::min(anchor_x, viewport_width - ViewportEdgePx - width);
    x = std::max(ViewportEdgePx, x);
    double y = bar.bottom() + SwatchGapPx;
    if (y + height > viewport_height - ViewportEdgePx)
        y = bar.y - SwatchGapPx - height;
    y = std::max(ViewportEdgePx, std::min(y, viewport_height - ViewportEdgePx - height));
    const MapBgfxHudRect menu{x, y, width, height};
    canvas->fillRoundedRect(menu, 2.0, palette.window);
    canvas->strokeRoundedRect(menu, 2.0, 1.0, palette.border);
    addHitBox(menu, Target{Element::Popup, group, PopupPaletteMenu}, true, Cursor::Arrow);

    const double row_left = menu.x + MenuPaddingPx + MenuRowMarginHorizontalPx;
    const double row_right = menu.right() - MenuPaddingPx - MenuRowMarginHorizontalPx;
    double cursor_y = menu.y + MenuPaddingPx;
    for (qsizetype index = 0; index < choices.size(); ++index)
    {
        const LegendPaletteChoice &choice = choices.at(index);
        if (index == 0 || choice.diverging != choices.at(index - 1).diverging)
        {
            // Section header: title, then a rule to the right edge.
            const QString title = choice.diverging ? tr("Diverging") : tr("Sequential");
            const QSizeF title_size = cache->measure(title, this->font);
            const double title_x = this->right_to_left
                ? row_right - title_size.width() : row_left;
            drawText(canvas, cache, title_x,
                     cursor_y + 0.5 * (section_height - title_size.height()),
                     title, this->font, palette.disabled_text);
            const double rule_y = std::floor(cursor_y + 0.5 * section_height) + 0.5;
            const double rule_left = this->right_to_left ? row_left
                : row_left + title_size.width() + MenuRowSpacingPx;
            const double rule_right = this->right_to_left
                ? title_x - MenuRowSpacingPx : row_right;
            if (rule_left < rule_right)
                canvas->line(rule_left, rule_y, rule_right, rule_y, 1.0, palette.border);
            cursor_y += section_height;
        }

        const QSizeF name_size = cache->measure(choice.name, this->font);
        const double name_x = this->right_to_left
            ? row_right - name_size.width() : row_left;
        drawText(canvas, cache, name_x, cursor_y + 0.5 * (row_height - name_size.height()),
                 choice.name, this->font, palette.text);

        const bool selected = ramp.palette == choice.value;
        const double button_y = cursor_y + MenuRowMarginVerticalPx;
        const MapBgfxHudRect flip{this->right_to_left ? row_left : row_right - flip_width,
                                  button_y, flip_width, PalettePreviewHeightPx};
        const MapBgfxHudRect preview{this->right_to_left
                                         ? flip.right() + MenuRowSpacingPx
                                         : flip.x - MenuRowSpacingPx - PalettePreviewWidthPx,
                                     button_y, PalettePreviewWidthPx, PalettePreviewHeightPx};
        drawButton(canvas, cache, preview, QString(),
                   Target{Element::LegendPalette, group, int(index)}, true, selected, palette,
                   tr("Use %1 colors").arg(choice.name));
        // palettePreviewIcon(): the gradient with a translucent dark frame.
        const MapBgfxHudRect icon{preview.x + std::floor(0.5 * (preview.width - PaletteIconWidthPx)),
                                  preview.y + std::floor(0.5 * (preview.height - PaletteIconHeightPx)),
                                  PaletteIconWidthPx, PaletteIconHeightPx};
        canvas->fillHorizontalGradient(icon, 0.0, choice.colors);
        canvas->strokeRoundedRect(icon, 0.0, 1.0, qRgba(0, 0, 0, 120));
        drawButton(canvas, cache, flip, flip_text,
                   Target{Element::LegendPaletteFlip, group, int(index)}, true,
                   selected && ramp.flipped, palette, tr("Flip color direction"));
        cursor_y += row_height;
    }

    // Separator, then the Reset action (QMenu action row).
    const double separator_y = std::floor(cursor_y + 0.5 * MenuSeparatorHeightPx) + 0.5;
    canvas->line(menu.x + MenuPaddingPx, separator_y, menu.right() - MenuPaddingPx, separator_y,
                 1.0, palette.border);
    cursor_y += MenuSeparatorHeightPx;
    const MapBgfxHudRect reset{menu.x + MenuPaddingPx, cursor_y,
                               menu.width - 2.0 * MenuPaddingPx, action_height};
    const Target reset_target{Element::LegendPaletteReset, group, -1};
    const bool reset_hovered = this->hovered == reset_target;
    if (reset_hovered)
        canvas->fillRect(reset, palette.highlight);
    const QString reset_text = tr("Reset");
    const QSizeF reset_size = cache->measure(reset_text, this->font);
    const double reset_x = this->right_to_left
        ? row_right - reset_size.width() : row_left;
    drawText(canvas, cache, reset_x, reset.y + 0.5 * (reset.height - reset_size.height()),
             reset_text, this->font, reset_hovered ? palette.highlighted_text : palette.text);
    addHitBox(reset, reset_target, true, Cursor::PointingHand);
}

void MapBgfxHud::tooltipBox(MapBgfxHudCanvas *canvas, MapBgfxHudTextCache *cache,
                            const FrameInputs &inputs, const Palette &palette)
{
    this->tooltip_waiting = false;
    if (!this->pointer_inside || this->tooltip_suppressed
        || this->armed.element != Element::None)
    {
        return;
    }
    const HitBox *box = hitBoxAt(this->pointer_x, this->pointer_y);
    if (box == nullptr || box->target != this->hovered || box->tooltip.isEmpty())
        return;
    // QToolTip's wake-up delay, measured in frame time from the first frame
    // that saw this target under a resting pointer.
    if (this->tooltip_since_s < 0.0)
        this->tooltip_since_s = inputs.time_s;
    if (inputs.time_s - this->tooltip_since_s < TooltipDelayS)
    {
        this->tooltip_waiting = true;
        return;
    }

    const double viewport_width = inputs.viewport.width();
    const double viewport_height = inputs.viewport.height();
    const double max_text_width = std::max(1.0, viewport_width
        - 2.0 * (ViewportEdgePx + TooltipPaddingPx));
    const QFontMetricsF metrics(this->font);
    QStringList lines = box->tooltip.split(QLatin1Char('\n'));
    const double line_height = cache->measure(QStringLiteral("Ag"), this->font).height();
    double text_width = 0.0;
    for (QString &line : lines)
    {
        // Elide exceptionally long lines instead of painting outside the
        // native map surface. Keep separate lines and their hitbox unchanged.
        if (metrics.horizontalAdvance(line) > max_text_width)
            line = metrics.elidedText(line,
                this->right_to_left ? Qt::ElideLeft : Qt::ElideRight, max_text_width);
        text_width = std::max(text_width, cache->measure(line, this->font).width());
    }
    const double width = std::ceil(text_width + 2.0 * TooltipPaddingPx);
    const double height = std::ceil(double(lines.size()) * line_height + 2.0 * TooltipPaddingPx);
    double x = this->right_to_left ? this->pointer_x - TooltipOffsetXPx - width
                                    : this->pointer_x + TooltipOffsetXPx;
    double y = this->pointer_y + TooltipOffsetYPx;
    x = std::clamp(x, ViewportEdgePx,
                   std::max(ViewportEdgePx, viewport_width - ViewportEdgePx - width));
    if (y + height > viewport_height - ViewportEdgePx)
        y = std::max(ViewportEdgePx, this->pointer_y - height - SwatchGapPx);
    const MapBgfxHudRect tip{std::round(x), std::round(y), width, height};
    canvas->fillRect(tip, palette.tooltip);
    canvas->strokeRoundedRect(tip, 0.0, 1.0, palette.border);
    double line_y = tip.y + TooltipPaddingPx;
    for (const QString &line : lines)
    {
        const double text_x = this->right_to_left
            ? tip.right() - TooltipPaddingPx - cache->measure(line, this->font).width()
            : tip.x + TooltipPaddingPx;
        drawText(canvas, cache, text_x, line_y, line, this->font, palette.tooltip_text);
        line_y += line_height;
    }
}

// --- Input ------------------------------------------------------------------------

bool MapBgfxHud::hitBoxLive(const HitBox &box) const
{
    // Hit boxes come from the last build. A popup closed since then (click
    // on an entry, Escape, press outside) must not answer input before the
    // next frame, or a quick second click would land on a vanished entry.
    switch (box.target.element)
    {
        case Element::PersonChoice:
            return this->walking_active && this->person_menu_open;
        case Element::AnimationGroup:
        case Element::AnimationStop:
            return this->walking_active && walkingMenuOpen() && !this->driving_active && !this->boarding_stage;
        case Element::Animation:
            return this->walking_active && walkingMenuOpen() && this->open_animations == box.target.index / AnimationsPerGroup;
        case Element::VehicleSpawn:
        case Element::PersonSpawn:
        case Element::RemovePlaced:
        case Element::PaniniToggle:
        case Element::SmoothTerrainToggle:
        case Element::FrameRateToggle:
        case Element::EyeHeightSlider:
            return this->walking_active && this->vehicle_menu_open && !this->driving_active && !this->boarding_stage;
        case Element::PersonVariants:
            return this->walking_active && this->vehicle_menu_open && !this->driving_active && !this->boarding_stage;
        case Element::PersonVariant:
        case Element::PersonOption:
            return this->walking_active && this->vehicle_menu_open && this->open_person >= 0;
        case Element::PlayerFigure:
            return this->walking_active && this->vehicle_menu_open && this->open_person == box.target.index;
        case Element::LegendComboItem:
        case Element::LegendComboScroll:
            return this->open_combo == box.target.group;
        case Element::LegendPalette:
        case Element::LegendPaletteFlip:
        case Element::LegendPaletteReset:
            return this->open_palette_menu == box.target.group;
        case Element::Popup:
            return box.target.index == PopupPersonMenu ? this->open_person == box.target.group
                : box.target.index == PopupAnimations ? this->open_animations == box.target.group
                : box.target.index == PopupComboList ? this->open_combo == box.target.group
                                                      : this->open_palette_menu == box.target.group;
        default:
            return true;
    }
}

const MapBgfxHud::HitBox *MapBgfxHud::hitBoxAt(double x, double y) const
{
    // Topmost first: popups are added last.
    for (qsizetype index = this->hit_boxes.size() - 1; index >= 0; --index)
    {
        const HitBox &box = this->hit_boxes.at(index);
        if (box.enabled && box.rect.contains(x, y) && hitBoxLive(box))
            return &box;
    }
    return nullptr;
}

MapBgfxHud::Target MapBgfxHud::targetAt(double x, double y) const
{
    const HitBox *box = hitBoxAt(x, y);
    return box != nullptr ? box->target : Target();
}

bool MapBgfxHud::blocksInput(double x, double y) const
{
    for (const MapBgfxHudRect &panel : this->blocking_panels)
    {
        if (panel.contains(x, y))
            return true;
    }
    // Open popups block too, but only while they are still open (their
    // boxes are from the last build, see hitBoxLive()).
    for (const HitBox &box : this->hit_boxes)
    {
        if (box.target.element == Element::Popup && box.rect.contains(x, y) && hitBoxLive(box))
            return true;
    }
    return false;
}

MapBgfxHud::Cursor MapBgfxHud::cursor() const
{
    if (!this->pointer_inside || this->armed.element == Element::LegendComboScroll)
        return Cursor::Arrow;
    const HitBox *box = hitBoxAt(this->pointer_x, this->pointer_y);
    if (box == nullptr || box->target != this->hovered)
        return Cursor::Arrow;
    return box->cursor;
}

bool MapBgfxHud::isPopupElement(Element element)
{
    switch (element)
    {
        case Element::LegendComboItem:
        case Element::LegendComboScroll:
        case Element::LegendPalette:
        case Element::LegendPaletteFlip:
        case Element::LegendPaletteReset:
        case Element::PlayerFigure:
        case Element::PersonVariant:
        case Element::PersonOption:
        case Element::Animation:
        case Element::Popup:
            return true;
        default:
            return false;
    }
}

bool MapBgfxHud::isClickable(Element element)
{
    switch (element)
    {
        case Element::CancelMapTiles:
        case Element::CancelTerrain:
        case Element::ViewMode2d:
        case Element::ViewMode3d:
        case Element::EnterWalkingMode:
        case Element::VehicleSpawn:
        case Element::PersonSpawn:
        case Element::PersonVariant:
        case Element::PersonOption:
        case Element::PlayerFigure:
        case Element::RemovePlaced:
        case Element::PaniniToggle:
        case Element::SmoothTerrainToggle:
        case Element::FrameRateToggle:
        case Element::PersonChoice:
        case Element::Animation:
        case Element::AnimationStop:
        case Element::Fullscreen:
        case Element::ZoomIn:
        case Element::ZoomOut:
        case Element::LegendComboItem:
        case Element::LegendPalette:
        case Element::LegendPaletteFlip:
        case Element::LegendPaletteReset:
        case Element::GlobeWireframe:
        case Element::GlobeMapTiles:
        case Element::GlobeHillshade:
        case Element::GlobeUnderground:
        case Element::GlobeHelp:
        case Element::MapCredit:
            return true;
        default:
            return false;
    }
}

MapBgfxHud::Action MapBgfxHud::actionFor(Element element)
{
    switch (element)
    {
        case Element::CancelMapTiles:
            return Action::CancelMapTiles;
        case Element::CancelTerrain:
            return Action::CancelTerrain;
        case Element::ViewMode2d:
            return Action::ViewMode2d;
        case Element::ViewMode3d:
            return Action::ViewMode3d;
        case Element::EnterWalkingMode:
            return Action::EnterWalkingMode;
        case Element::VehicleSpawn:
            return Action::SpawnVehicle;
        case Element::PersonSpawn:
            return Action::SpawnPerson;
        case Element::PersonVariant:
            return Action::SetPersonVariant;
        case Element::PersonOption:
            return Action::TogglePersonOption;
        case Element::PlayerFigure:
            return Action::SetPlayerFigure;
        case Element::RemovePlaced:
            return Action::RemovePlaced;
        case Element::PaniniToggle:
            return Action::TogglePanini;
        case Element::SmoothTerrainToggle:
            return Action::ToggleSmoothTerrain;
        case Element::FrameRateToggle:
            return Action::ToggleFrameRate;
        case Element::PersonChoice:
            return Action::ChoosePerson;
        case Element::Animation:
        case Element::AnimationStop:
            return Action::PlayAnimation;
        case Element::Fullscreen:
            return Action::ToggleFullscreen;
        case Element::ZoomIn:
            return Action::ZoomIn;
        case Element::ZoomOut:
            return Action::ZoomOut;
        case Element::LegendComboItem:
            return Action::LegendVisual;
        case Element::LegendPalette:
        case Element::LegendPaletteFlip:
        case Element::LegendPaletteReset:
            return Action::LegendPalette;
        case Element::GlobeWireframe:
            return Action::ToggleWireframe;
        case Element::GlobeMapTiles:
            return Action::ToggleMapTiles;
        case Element::GlobeHillshade:
            return Action::ToggleHillshade;
        case Element::GlobeUnderground:
            return Action::UndergroundMode;
        case Element::MapCredit:
            return Action::OpenMapCredit;
        default:
            break;
    }
    return Action::None;
}

MapBgfxHud::Command MapBgfxHud::commandFor(const Target &target)
{
    Command command;
    command.action = actionFor(target.element);
    command.group = target.group;
    if (target.group < 0 || target.group >= LegendGroupCount)
    {
        // Not a legend element (6a buttons, globe buttons): the action and
        // the underground mode.
        command.group = -1;
        if (target.element == Element::GlobeUnderground || target.element == Element::VehicleSpawn
            || target.element == Element::PersonSpawn || target.element == Element::PersonChoice || target.element == Element::PlayerFigure)
            command.value = target.index;
        if (target.element == Element::PersonVariant || target.element == Element::PersonOption)
        {
            command.group = this->open_person;
            command.value = target.index;
        }
        if (target.element == Element::Animation)
        {
            command.group = target.index / AnimationsPerGroup;
            command.value = target.index % AnimationsPerGroup;
        }
        if (target.element == Element::AnimationStop)
            command.value = -1;
        if (target.element == Element::MapCredit && target.index >= 0 && target.index < int(this->credits.size()))
            command.url = this->credits.at(target.index).url;
        return command;
    }
    LegendGroup &group = this->legend_content.groups[std::size_t(target.group)];
    const QVector<LegendPaletteChoice> &choices = this->legend_content.palettes;
    switch (target.element)
    {
        case Element::LegendComboItem:
            if (target.index < 0 || target.index >= int(group.values.size()))
                return Command();
            // Shown at once; the application pushes the new range next.
            group.current = target.index;
            command.value = group.values.at(target.index);
            break;
        case Element::LegendPalette:
            if (target.index < 0 || target.index >= int(choices.size()))
                return Command();
            command.value = choices.at(target.index).value;
            command.flipped = false;
            break;
        case Element::LegendPaletteFlip:
            if (target.index < 0 || target.index >= int(choices.size()))
                return Command();
            command.value = choices.at(target.index).value;
            // Flip toggles the active palette; on another palette it selects
            // that palette flipped (QWidget menu).
            command.flipped = group.ramp.palette == command.value ? !group.ramp.flipped : true;
            break;
        case Element::LegendPaletteReset:
            command.value = group.ramp.default_palette;
            command.flipped = group.ramp.default_flipped;
            break;
        default:
            return Command();
    }
    if (command.action == Action::LegendPalette)
    {
        group.ramp.palette = command.value;
        group.ramp.flipped = command.flipped;
    }
    closePopup();
    return command;
}

void MapBgfxHud::openCombo(int group)
{
    this->open_palette_menu = -1;
    this->open_combo = group;
    // The current entry is centred once the build knows the row count.
    this->combo_scroll = 0;
    this->combo_center_pending = true;
    this->combo_wheel_remainder = 0.0;
}

void MapBgfxHud::openPaletteMenu(int group)
{
    this->open_combo = -1;
    this->open_palette_menu = group;
}

bool MapBgfxHud::closePopup()
{
    if (!popupOpen())
        return false;
    this->open_combo = -1;
    this->open_palette_menu = -1;
    this->open_person = this->open_animations = -1;
    this->combo_wheel_remainder = 0.0;
    if (isPopupElement(this->armed.element))
        this->armed = Target();
    return true;
}

void MapBgfxHud::dragComboThumbTo(double y)
{
    if (this->open_combo < 0 || this->combo_visible_rows <= 0)
        return;
    const int count = int(this->legend_content.groups[std::size_t(this->open_combo)].items.size());
    const int maximum = count - this->combo_visible_rows;
    const MapBgfxHudRect &track = this->combo_track_rect;
    const double travel = track.height - 2.0 * ComboScrollThumbInsetPx
        - this->combo_thumb_rect.height;
    if (maximum <= 0 || !(travel > 0.0))
        return;
    // The grabbed point of the thumb follows the pointer (QScrollBar).
    const double thumb_top = y - this->combo_thumb_grab;
    const double fraction = std::clamp(
        (thumb_top - track.y - ComboScrollThumbInsetPx) / travel, 0.0, 1.0);
    this->combo_scroll = std::clamp(int(std::lround(fraction * double(maximum))), 0, maximum);
}

void MapBgfxHud::pageComboTowards(double y)
{
    if (this->open_combo < 0 || this->combo_visible_rows <= 0)
        return;
    const int count = int(this->legend_content.groups[std::size_t(this->open_combo)].items.size());
    const int maximum = std::max(0, count - this->combo_visible_rows);
    // One page minus one row of overlap, like a QAbstractItemView.
    const int page = std::max(1, this->combo_visible_rows - 1);
    const int direction = y < this->combo_thumb_rect.y ? -1 : 1;
    this->combo_scroll = std::clamp(this->combo_scroll + direction * page, 0, maximum);
}

void MapBgfxHud::clearHover()
{
    this->hovered = Target();
    this->pointer_inside = false;
    this->tooltip_since_s = -1.0;
}

bool MapBgfxHud::mousePress(double x, double y)
{
    const Target target = targetAt(x, y);
    this->pointer_x = x;
    this->pointer_y = y;
    this->pointer_inside = true;
    this->hovered = target;
    this->armed = Target();
    // A press dismisses the tooltip until the pointer reaches another target.
    this->tooltip_suppressed = true;
    if (popupOpen() && !isPopupElement(target.element))
    {
        // Qt popups: a press outside closes the popup and is swallowed. A
        // press on the combo that owns the open list just closes it.
        closePopup();
        this->press_consumed = true;
        return true;
    }
    switch (target.element)
    {
        case Element::LegendCombo:
            // QComboBox opens its list on press.
            openCombo(target.group);
            this->press_consumed = true;
            return true;
        case Element::LegendRamp:
            // MapSymbologyRampWidget opens the palette menu on press.
            openPaletteMenu(target.group);
            this->press_consumed = true;
            return true;
        case Element::AnimationGroup:
            this->open_animations = target.index;
            this->open_animations_at = QPointF(x, y);
            this->press_consumed = true;
            return true;
        case Element::PersonVariants:
            this->open_person = target.index;
            this->open_person_at = QPointF(x, y);
            this->press_consumed = true;
            return true;
        case Element::EyeHeightSlider:
        {
            this->armed = target;
            Command command;
            command.action = Action::EyeHeight;
            command.number = eyeHeightFraction(x);
            command.phase = Phase::Begin;
            this->pending_commands.append(command);
            this->press_consumed = true;
            return true;
        }
        case Element::GlobeSlider:
        {
            // Dragged from the press on: the value follows the pointer.
            this->armed = target;
            Command command;
            command.action = Action::GlobeSlider;
            command.group = target.index;
            command.number = sliderFraction(target.index, y);
            command.phase = Phase::Begin;
            this->pending_commands.append(command);
            this->press_consumed = true;
            return true;
        }
        case Element::Joystick:
        {
            // The press starts the map's captured joystick drag
            // (MapWidget); moves and the release are not held here.
            Command command;
            command.action = Action::JoystickDrag;
            command.phase = Phase::Begin;
            command.position = QPointF(x, y);
            this->pending_commands.append(command);
            this->press_consumed = false;
            return true;
        }
        case Element::Compass:
        {
            this->armed = target;
            this->compass_last_x = x;
            this->compass_last_y = y;
            this->compass_drag_distance = 0.0;
            Command command;
            command.action = Action::CompassDrag;
            command.phase = Phase::Begin;
            this->pending_commands.append(command);
            this->press_consumed = true;
            return true;
        }
        case Element::LegendComboScroll:
            if (this->combo_thumb_rect.contains(x, y))
            {
                // Grab the thumb where it was pressed; moves drag it.
                this->armed = target;
                this->combo_thumb_grab = y - this->combo_thumb_rect.y;
            }
            else
            {
                // Track outside the thumb: page towards the click.
                pageComboTowards(y);
            }
            this->press_consumed = true;
            return true;
        default:
            break;
    }
    if (isClickable(target.element))
        this->armed = target;
    this->press_consumed = this->armed.element != Element::None || blocksInput(x, y);
    return this->press_consumed;
}

MapBgfxHud::Action MapBgfxHud::mouseRelease(double x, double y, bool *consumed, Command *command)
{
    const bool was_consumed = this->press_consumed;
    const Target armed_target = this->armed;
    this->press_consumed = false;
    this->armed = Target();
    if (consumed != nullptr)
        *consumed = was_consumed;
    if (command != nullptr)
        *command = Command();
    // Continuous interactions end wherever the button is released.
    if (armed_target.element == Element::EyeHeightSlider)
    {
        Command end;
        end.action = Action::EyeHeight;
        end.number = eyeHeightFraction(x);
        end.phase = Phase::End;
        this->pending_commands.append(end);
        return Action::None;
    }
    if (armed_target.element == Element::GlobeSlider)
    {
        Command end;
        end.action = Action::GlobeSlider;
        end.group = armed_target.index;
        end.number = sliderFraction(armed_target.index, y);
        end.phase = Phase::End;
        this->pending_commands.append(end);
        return Action::None;
    }
    if (armed_target.element == Element::Compass)
    {
        Command end;
        end.action = Action::CompassDrag;
        end.phase = Phase::End;
        // A press that hardly moved is a click: turn north.
        end.value = this->compass_drag_distance < CompassDragThresholdPx ? 1 : 0;
        this->pending_commands.append(end);
        return Action::None;
    }
    if (armed_target.element == Element::None
        || armed_target.element == Element::LegendComboScroll
        || targetAt(x, y) != armed_target)
    {
        return Action::None;
    }
    // "?" is HUD-internal: toggles the globe controls card (no command).
    if (armed_target.element == Element::GlobeHelp)
    {
        this->help_open = !this->help_open;
        this->help_auto_close_s = 0.0;
        this->help_close_at_s = -1.0;
        // The tooltip would cover the card; the next target shows its own.
        this->tooltip_suppressed = true;
        return Action::None;
    }
    // A clicked Cancel stays disabled until fresh activity numbers arrive.
    if (armed_target.element == Element::CancelMapTiles)
        this->tiles_cancel_pending = true;
    if (armed_target.element == Element::CancelTerrain)
        this->terrain_cancel_pending = true;
    Command result = commandFor(armed_target);
    if (armed_target.element == Element::PlayerFigure || armed_target.element == Element::Animation)
        closePopup();
    if (result.action == Action::EnterWalkingMode)
        result.position = QPointF(x, y);
    if (command != nullptr)
        *command = result;
    return result.action;
}

bool MapBgfxHud::mouseMove(double x, double y, bool *over_button)
{
    this->pointer_x = x;
    this->pointer_y = y;
    this->pointer_inside = true;
    if (this->armed.element == Element::LegendComboScroll)
        dragComboThumbTo(y);
    if (this->armed.element == Element::EyeHeightSlider)
    {
        Command command;
        command.action = Action::EyeHeight;
        command.number = eyeHeightFraction(x);
        command.phase = Phase::Move;
        this->pending_commands.append(command);
    }
    else if (this->armed.element == Element::GlobeSlider)
    {
        Command command;
        command.action = Action::GlobeSlider;
        command.group = this->armed.index;
        command.number = sliderFraction(this->armed.index, y);
        command.phase = Phase::Move;
        this->pending_commands.append(command);
    }
    else if (this->armed.element == Element::Compass)
    {
        // Horizontal pointer motion turns the camera (MapCompassWidget).
        const double dx = x - this->compass_last_x;
        const double dy = y - this->compass_last_y;
        this->compass_drag_distance += std::abs(dx) + std::abs(dy);
        this->compass_last_x = x;
        this->compass_last_y = y;
        if (dx != 0.0)
        {
            Command command;
            command.action = Action::CompassDrag;
            command.number = dx;
            command.phase = Phase::Move;
            this->pending_commands.append(command);
        }
    }
    const Target target = targetAt(x, y);
    if (target != this->hovered)
    {
        this->hovered = target;
        this->tooltip_since_s = -1.0;
        this->tooltip_suppressed = false;
    }
    if (over_button != nullptr)
        *over_button = cursor() == Cursor::PointingHand;
    return this->press_consumed;
}

bool MapBgfxHud::mousePressRight(double x, double y)
{
    const Target target = targetAt(x, y);
    if (target.element == Element::GlobeSlider && !popupOpen())
    {
        // QWidget HUD: right click animates the slider back to its default.
        Command command;
        command.action = Action::GlobeSliderReset;
        command.group = target.index;
        this->pending_commands.append(command);
        return true;
    }
    if (target.element == Element::EyeHeightSlider && !popupOpen())
    {
        Command command;
        command.action = Action::EyeHeightReset;
        this->pending_commands.append(command);
        return true;
    }
    if (target.element == Element::PersonSpawn)
    {
        closePopup();
        this->open_person = target.index;
        this->open_person_at = QPointF(x, y);
        this->armed = Target();
        return true;
    }
    if ((this->open_person >= 0 || this->open_animations >= 0) && !isPopupElement(target.element))
    {
        closePopup();
        return true;
    }
    return blocksInput(x, y);
}

bool MapBgfxHud::mouseWheel(double x, double y, double angle_delta_y)
{
    if (this->globe.visible && this->compass_rect.contains(x, y) && !popupOpen())
    {
        Command command;
        command.action = Action::CompassWheel;
        command.number = angle_delta_y / 120.0;
        this->pending_commands.append(command);
        return true;
    }
    if (this->open_combo >= 0 && this->combo_list_rect.contains(x, y))
    {
        const int count = int(this->legend_content.groups[std::size_t(this->open_combo)].items.size());
        const int maximum = std::max(0, count - this->combo_visible_rows);
        // Fine-grained (touchpad) deltas add up to whole rows.
        this->combo_wheel_remainder += angle_delta_y;
        const int rows = int(this->combo_wheel_remainder / ComboWheelDeltaPerRow);
        this->combo_wheel_remainder -= double(rows) * ComboWheelDeltaPerRow;
        this->combo_scroll = std::clamp(this->combo_scroll - rows, 0, maximum);
        return true;
    }
    // Over the joystick and the zoom buttons the map zooms
    // (wheelZoomsAtCrosshair()); over any other HUD panel the map underneath
    // must not zoom.
    if (wheelZoomsAtCrosshair(x, y))
        return false;
    return blocksInput(x, y);
}

bool MapBgfxHud::wheelZoomsAtCrosshair(double x, double y) const
{
    return !popupOpen() && (this->joystick_rect.contains(x, y) || this->zoom_rect.contains(x, y));
}
