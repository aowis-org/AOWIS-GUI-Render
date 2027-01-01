#include "map/bgfx/map_bgfx_hud.h"
#include "map/bgfx/map_bgfx_hud_canvas.h"
#include "map/bgfx/map_bgfx_hud_text_cache.h"

#include <QGuiApplication>

#include <cstdio>

// The people in the walking menu: the left button places somebody, the right
// one offers to make him the player character.
namespace
{
int failures = 0;
void check(bool ok, const char *what)
{
    if (ok)
        return;
    std::fprintf(stderr, "FAIL: %s\n", what);
    ++failures;
}

struct Menu
{
    MapBgfxHud hud;
    MapBgfxHudTextCache cache{1024};
    MapBgfxHudCanvas canvas;

    void build()
    {
        MapBgfxHud::FrameInputs inputs;
        inputs.viewport = QSizeF(1200, 800);
        inputs.two_d = false;
        this->hud.build(&this->canvas, &this->cache, inputs, {});
    }
    MapBgfxHud::Command click(const QPointF &at)
    {
        MapBgfxHud::Command command;
        this->hud.mousePress(at.x(), at.y());
        this->hud.mouseRelease(at.x(), at.y(), nullptr, &command);
        return command;
    }
    // Somewhere a click does this.
    QPointF find(MapBgfxHud::Action action, int value)
    {
        for (double y = 4; y < 800; y += 8)
            for (double x = 4; x < 1200; x += 8)
            {
                Menu probe;
                probe.hud = this->hud;
                const MapBgfxHud::Command command = probe.click({x, y});
                if (command.action == action && command.value == value)
                    return {x, y};
            }
        return {-1, -1};
    }
};
}

int main(int argc, char **argv)
{
    QGuiApplication app(argc, argv);
    using Action = MapBgfxHud::Action;
    Menu menu;
    QVector<MapBgfxHud::Person> people{{QStringLiteral("explorer"), {}, {}, true}, {QStringLiteral("a"), QStringLiteral("Guide"), {}, false}};
    menu.hud.setPeople(people);
    menu.hud.setWalkingActive(true);
    menu.hud.setVehicleMenu(true, false);
    menu.build();
    const QPointF explorer = menu.find(Action::SpawnPerson, 0), guide = menu.find(Action::SpawnPerson, 1);
    check(explorer.x() > 0 && guide.x() > 0, "both people in the menu");

    check(menu.hud.mousePressRight(guide.x(), guide.y()) && menu.hud.popupOpen(), "the right button opens a small menu");
    menu.build();
    const QPointF choose = menu.find(Action::SetPlayerFigure, 1);
    check(choose.x() >= guide.x() && choose.y() >= guide.y(), "offered where the pointer is");
    check(menu.click(choose).action == Action::SetPlayerFigure && !menu.hud.popupOpen(), "chosen, and the small menu closes");

    menu.hud.mousePressRight(guide.x(), guide.y());
    menu.build();
    check(menu.click(explorer).action == Action::None && !menu.hud.popupOpen(), "a click elsewhere only closes it");
    menu.build();
    check(menu.click(explorer).action == Action::SpawnPerson, "the next one counts");

    menu.hud.mousePressRight(explorer.x(), explorer.y());
    menu.build();
    check(menu.find(Action::SetPlayerFigure, 0).x() < 0, "the player character already");
    check(menu.hud.closePopup() && !menu.hud.popupOpen(), "can be closed");

    menu.hud.mousePressRight(guide.x(), guide.y());
    menu.hud.setVehicleMenu(false, false);
    check(!menu.hud.popupOpen(), "closes with the menu");
    if (failures == 0)
        std::puts("people in the menu: ok");
    return failures == 0 ? 0 : 1;
}
