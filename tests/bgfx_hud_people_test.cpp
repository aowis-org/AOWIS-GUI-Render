#include "map/bgfx/map_bgfx_hud.h"
#include "map/bgfx/map_bgfx_hud_canvas.h"
#include "map/bgfx/map_bgfx_hud_text_cache.h"

#include <QGuiApplication>

#include <cstdio>
#include <functional>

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

    // Somebody in several outfits: a button below his card opens the small menu.
    people[1].variants = {QStringLiteral("Coat"), QStringLiteral("Summer")};
    menu.hud.setPeople(people);
    menu.build();
    const QPointF there = menu.find(Action::SpawnPerson, 1);
    check(there.x() > 0 && menu.find(Action::SpawnPerson, 0).x() > 0, "both are still there");
    bool opened = false;
    for (double y = there.y(); y < 800 && !opened; y += 4)
    {
        Menu probe;
        probe.hud = menu.hud;
        probe.hud.mousePress(there.x() + 8, y);
        opened = probe.hud.popupOpen();
        if (opened)
            menu.hud = probe.hud;
    }
    check(opened, "a button for the outfits");
    menu.hud.mouseRelease(there.x() + 8, 700, nullptr, nullptr);
    menu.build();
    const QPointF summer = menu.find(Action::SetPersonVariant, 1);
    check(summer.x() > 0 && menu.find(Action::SetPersonVariant, 0).y() < summer.y() && menu.find(Action::SetPlayerFigure, 1).y() > summer.y(),
          "both outfits, and the player character below");
    const MapBgfxHud::Command outfit = menu.click(summer);
    check(outfit.action == Action::SetPersonVariant && outfit.group == 1 && outfit.value == 1 && menu.hud.popupOpen(), "chosen for him, and the menu stays to go on");
    people[1].options = {QStringLiteral("Hat"), QStringLiteral("Scarf")};
    menu.hud.setPeople(people);
    menu.build();
    const QPointF scarf = menu.find(Action::TogglePersonOption, 1);
    check(scarf.y() > menu.find(Action::SetPersonVariant, 1).y() && scarf.y() < menu.find(Action::SetPlayerFigure, 1).y(), "what he can take off in between");
    const MapBgfxHud::Command taken = menu.click(scarf);
    check(taken.action == Action::TogglePersonOption && taken.group == 1 && taken.value == 1 && menu.hud.popupOpen(), "taken off");
    menu.hud.closePopup();
    menu.build();

    menu.hud.mousePressRight(guide.x(), guide.y());
    menu.hud.setVehicleMenu(false, false);
    check(!menu.hud.popupOpen(), "closes with the menu");
    {
        Menu wide;
        wide.hud.setWalkingActive(true);
        wide.hud.setVehicleMenu(true, false);
        wide.build();
        const QPointF button = wide.find(Action::TogglePanini, MapBgfxHud::Command().value);
        check(button.x() > 0 && wide.click(button).action == Action::TogglePanini, "the wide view");
        const QPointF smooth = wide.find(Action::ToggleSmoothTerrain, MapBgfxHud::Command().value);
        check(smooth.x() > 0 && wide.click(smooth).action == Action::ToggleSmoothTerrain, "the smooth terrain");
        const QPointF rate = wide.find(Action::ToggleFrameRate, MapBgfxHud::Command().value);
        check(rate.x() > 0 && wide.click(rate).action == Action::ToggleFrameRate, "the frame rate");
        const qsizetype without = wide.canvas.vertices().size();
        wide.hud.setFrameRate(MapFrameRateMeter::Reading{60.0, 16.7, 21.0});
        wide.build();
        check(wide.canvas.vertices().size() == without, "no frame rate unless asked for");
        wide.hud.setFrameRateShown(true);
        wide.build();
        const qsizetype with_rate = wide.canvas.vertices().size();
        check(with_rate > without, "the frame rate beside the open menu");
        wide.hud.setVehicleMenu(false, false);
        wide.build();
        const qsizetype walking = wide.canvas.vertices().size();
        wide.hud.setFrameRateShown(false);
        wide.build();
        check(walking > wide.canvas.vertices().size(), "and without the menu");
        wide.hud.setVehicleMenu(true, false);
        wide.hud.setAnythingPlaced(true);
        wide.build();
        // The slider for the eye height, if there is a text for it.
        wide.hud.setEyeHeight(0.5, QStringLiteral("1.75 m"), QStringLiteral("3.00 m"));
        wide.build();
        QVector<MapBgfxHud::Command> dragged;
        for (double y = 300; y < 800 && dragged.isEmpty(); y += 4)
            for (double x = 1196; x > 4 && dragged.isEmpty(); x -= 4)
                if (wide.hud.mousePress(x, y))
                {
                    wide.hud.mouseMove(4, y, nullptr);
                    wide.hud.mouseRelease(4, y, nullptr, nullptr);
                    dragged = wide.hud.takeCommands();
                }
        check(dragged.size() == 3 && dragged.front().action == Action::EyeHeight && dragged.front().phase == MapBgfxHud::Phase::Begin
                  && dragged.front().number > 0.9 && dragged.back().phase == MapBgfxHud::Phase::End && dragged.back().number == 0.0, "the eye height");
        wide.build();
        check(wide.find(Action::TogglePanini, MapBgfxHud::Command().value).x() > 0
                  && wide.find(Action::RemovePlaced, MapBgfxHud::Command().value).x() > 0, "beside the other button");
    }

    // Animations, in the menu with the vehicles and in that of a person.
    for (const bool person : {false, true})
    {
        Menu with;
        with.hud.setPeople({{QStringLiteral("explorer"), {}, {}, true}});
        with.hud.setWalkingActive(true);
        if (person)
            with.hud.setPersonMenu(true, QStringLiteral("Guide"));
        else
            with.hud.setVehicleMenu(true, false);
        const std::function<QPointF()> opener = [&with]()
        {
            for (double y = 4; y < 800; y += 8)
                for (double x = 4; x < 1200; x += 8)
                {
                    Menu probe;
                    probe.hud = with.hud;
                    probe.hud.mousePress(x, y);
                    if (probe.hud.popupOpen())
                        return QPointF(x, y);
                }
            return QPointF(-1, -1);
        };
        with.build();
        check(opener().x() < 0 && with.find(Action::PlayAnimation, -1).x() < 0, "no animations unless there are some");
        with.hud.setAnimations({{QStringLiteral("Dances"), {QStringLiteral("Slow"), QStringLiteral("Fast")}, -1}});
        with.build();
        const QPointF list = opener();
        check(list.x() > 0 && with.find(Action::PlayAnimation, -1).x() < 0, "a list, and nothing to stop");
        with.hud.mousePress(list.x(), list.y());
        with.hud.mouseRelease(list.x(), list.y(), nullptr, nullptr);
        with.build();
        const QPointF fast = with.find(Action::PlayAnimation, 1);
        const MapBgfxHud::Command command = with.click(fast);
        check(command.action == Action::PlayAnimation && command.group == 0 && command.value == 1 && !with.hud.popupOpen(), "chosen");
        with.hud.setAnimations({{QStringLiteral("Dances"), {QStringLiteral("Slow"), QStringLiteral("Fast")}, 1}});
        with.build();
        const QPointF stop = with.find(Action::PlayAnimation, -1);
        check(stop.x() > 0 && with.click(stop).group == -1, "and stopped");
    }

    if (failures == 0)
        std::puts("people in the menu: ok");
    return failures == 0 ? 0 : 1;
}
