#include "graph_test_support.hpp"
#include "app/camera_controller.hpp"
#include "app/view_model.hpp"

#include <cmath>

int main() {
    return graph_tests::run([] {
        using graph_tests::expect;
        CameraController camera;
        camera.request_zoom(15);
        expect(camera.zoom_remaining == 8 && camera.consume_zoom(0.01) > 1, "smooth zoom bound");
        camera.request_zoom(-0.2);
        expect(camera.zoom_remaining == -0.2 && camera.consume_zoom(0.01) < 1, "immediate reversal");
        const app::MapTransform original{{2e8, -9e8}, {640, 360}, 0.02};
        const sim::Vec2 cursor{260, 517};
        const auto world = original.to_world(cursor);
        expect((original.to_screen(world) - cursor).length() < 1e-8, "map inverse");
        const auto zoomed = original.zoom_about(cursor, 1e9, 0.001, 50.0);
        expect(zoomed.zoom == 50 && (zoomed.to_world(cursor) - world).length() < 1e-8, "zoom bound and cursor anchor");
        const app::LabelBox boxes[]{{0,0,20,20,1},{5,5,20,20,10},{100,100,20,20,1},{101,101,20,20,1}};
        expect(app::visible_labels(boxes, 4) == std::vector<std::size_t>{1,2}, "rank and stable ties");
        sim::CelestialBody orbiting;
        orbiting.parent_body_id = 12;
        orbiting.body.position = {30, 80};
        sim::CelestialBody root;
        root.id = 12;
        root.body.position = {2,5};
        const sim::CelestialBody unordered[]{orbiting, root};
        expect((app::system_map_origin(unordered) - root.body.position).length() == 0.0 &&
            app::system_map_origin({}).length() == 0.0, "system camera uses the root or finite empty origin");
        expect(app::better_map_focus(4,4,12,16) && !app::better_map_focus(4,4,16,12),
            "equal screen distance is independent of traversal order");
        sim::WarpDrive warp;
        warp.state = sim::WarpState::Transit;
        warp.admitted_tick = 40;
        warp.transit_ticks = 100;
        warp.transit_duration = 100.0 / travel::ticks_per_second;
        const auto mid = app::warp_presentation(warp, 90);
        expect(mid.remote() && !mid.waiting_exit() && mid.progress == 0.5, "transit progress from shared clock");
        warp.issue = sim::WarpIssue::WaitingExit;
        const auto wait = app::warp_presentation(warp, 180);
        expect(wait.remote() && wait.waiting_exit() && wait.progress == 1, "wait retains remote status");
    });
}
