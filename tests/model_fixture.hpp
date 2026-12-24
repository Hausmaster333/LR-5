#pragma once

#include "sim/models/construction.hpp"
#include "sim/world/definition.hpp"

namespace model_fixture {

inline sim::PrototypeBuilder vessel(sim::PrototypeCatalog& catalog, double fuel = 24000) {
    using namespace sim;
    auto hull = catalog.create("Test vessel");
    hull.emplace<Hull>("Test vessel", 30.0, 18.0, 15.0);
    hull.emplace<FlightControlDefinition>();
    hull.emplace<MassDefinition>(rectangular_mass(28000, 30, 18));
    hull.emplace<HealthDefinition>(100.0, 3e6);
    hull.emplace<Sensors>(10000.0, 6000.0);
    hull.emplace<MountPoints>(std::vector{
        socket("tank", MountKind::Tank), socket("drive", MountKind::WarpDrive),
        socket("main", MountKind::Engine, {-5, 0}), socket("aux", MountKind::Engine),
        socket("gun", MountKind::Turret, {2, 1}), socket("second", MountKind::Turret),
        socket("tube", MountKind::Launcher, {0, 3}), socket("lower", MountKind::Launcher, {0, -4})
    });
    if (fuel) hull.mount("tank", publish_module(catalog, "Tank", MountKind::Tank, FuelDefinition{fuel}));
    return hull;
}

inline sim::PrototypeId motor(sim::PrototypeCatalog& catalog, double thrust = 1000, double impulse = 300) {
    return publish_module(catalog, "Motor", sim::MountKind::Engine,
        sim::EngineSpecification{"Main", sim::EngineRole::Main, thrust, impulse, 0, true, 0.3});
}

inline sim::PrototypeId turret(sim::PrototypeCatalog& catalog) {
    return publish_module(catalog, "Gun", sim::MountKind::Turret, sim::TurretSpecification{sim::constants::pi / 2});
}

inline sim::PrototypeId launcher(sim::PrototypeCatalog& catalog, double delay = 1, sim::Vec2 exit = {}) {
    return publish_module(catalog, "Launcher", sim::MountKind::Launcher, sim::LauncherDefinition{exit, delay});
}

inline sim::PrototypeId armed(sim::PrototypeCatalog& catalog, sim::PrototypeBuilder&& draft, int rounds = 0) {
    draft.mount("tube", launcher(catalog));
    return publish_armed(catalog, std::move(draft), {8, 16, rounds}, sim::MissileSpecification{},
        sim::MissileSpecification{}, rounds ? std::optional{sim::RailgunSpecification{}} : std::nullopt);
}

inline sim::PrototypeId traveler(sim::PrototypeCatalog& catalog, double preparation = 6) {
    auto draft = vessel(catalog);
    draft.mount("drive", publish_module(catalog, "Drive", sim::MountKind::WarpDrive,
        sim::WarpDefinition{{1, 1, 3, preparation, 0.7}, {1e9}}));
    return catalog.publish(std::move(draft));
}

inline sim::PrototypeId station(sim::PrototypeCatalog& catalog, double shield = sim::constants::station_shield_radius,
    bool with_port = true, std::vector<sim::CircleCollider> geometry = {}) {
    using namespace sim;
    auto depot = catalog.create("Test depot");
    depot.emplace<Hull>("Test depot", 800.0, 1400.0, 810.0);
    depot.emplace<OrbitControlDefinition>(shield);
    depot.emplace<MassDefinition>(rectangular_mass(constants::station_dry_mass, 800, 1400));
    depot.emplace<CollisionShape>(std::move(geometry));
    if (with_port) depot.emplace<DockingPorts>(std::vector{DockingPort{}});
    depot.emplace<MountPoints>(std::vector{socket("fuel", MountKind::Tank)});
    depot.mount("fuel", publish_module(catalog, "Reserve", MountKind::Tank,
        FuelDefinition{constants::stationkeeping_fuel}));
    return catalog.publish(std::move(depot));
}

inline sim::ModelPlacement orbit(sim::PrototypeId model, std::uint32_t id, sim::Vec2 position) {
    return {model, id, 2, position, {}, 0, 0, {}, sim::StationPlacement{3, {}, false}};
}

// Изменяем чертёж до создания сессии. Позиции и порядок установки задаёт исходный корпус.
inline sim::PrototypeId service_variant(sim::PrototypeCatalog& catalog, sim::PrototypeId original,
    double impulse, std::uint64_t capacity) {
    auto draft = catalog.clone(original, "Service variant");
    for (const auto& installation : catalog.installations(original)) {
        const auto* motor = catalog.try_get<sim::EngineSpecification>(installation.model);
        const auto* hold = catalog.try_get<sim::CargoDefinition>(installation.model);
        if ((!motor || !impulse) && (!hold || !capacity)) continue;
        auto replacement = catalog.clone(installation.model, installation.slot);
        if (motor) {
            auto tuned = *motor;
            tuned.specific_impulse = impulse;
            replacement.replace<sim::EngineSpecification>(tuned);
        } else {
            replacement.replace<sim::CargoDefinition>(sim::CargoDefinition{capacity, hold->mass_per_lot});
        }
        draft.unmount(installation.slot);
        draft.mount(installation.slot, catalog.publish(std::move(replacement)));
    }
    return catalog.publish(std::move(draft));
}

inline sim::WorldDefinition service_scene(sim::WorldDefinition scene, std::uint32_t id,
    double impulse, std::uint64_t capacity) {
    auto catalog = scene.catalog->snapshot();
    auto object = std::ranges::find(scene.models, id, &sim::ModelPlacement::id);
    if (object == scene.models.end()) throw std::invalid_argument("missing service model");
    object->model = service_variant(*catalog, object->model, impulse, capacity);
    scene.catalog = catalog;
    return scene;
}

} // namespace model_fixture
