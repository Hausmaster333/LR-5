#include "sim/models/frontier_models.hpp"
#include "sim/models/construction.hpp"

#include <cmath>

namespace sim {

FrontierModels frontier_models(std::uint32_t capacity, bool pilot) {
    auto storage = std::make_shared<PrototypeCatalog>();
    auto& catalog = *storage;

    auto depot = catalog.create("Depot");
    constexpr auto width = constants::station_width;
    constexpr auto height = constants::station_height;
    depot.emplace<Hull>("Depot", height, width, std::hypot(width, height) * 0.5);
    depot.emplace<MassDefinition>(rectangular_mass(constants::station_dry_mass, height, width));
    depot.emplace<CollisionShape>(std::vector<CircleCollider>{{{}, 600}});
    depot.emplace<OrbitControlDefinition>(constants::station_shield_radius);
    depot.emplace<MountPoints>(std::vector{socket("reserve", MountKind::Tank)});
    depot.mount("reserve", publish_module(catalog, "Depot reserve", MountKind::Tank,
        FuelDefinition{constants::stationkeeping_fuel}));

    const auto tank = publish_module(catalog, "Tank", MountKind::Tank, FuelDefinition{24000});
    const auto cargo = publish_module(catalog, "Hold", MountKind::Cargo, CargoDefinition{capacity, 0});
    const auto warp = publish_module(catalog, "Drive", MountKind::WarpDrive,
        WarpDefinition{{1, 1, 3, 6, 0.7}, {1e9}}, {Connection::Power});
    auto frame = catalog.create("Light transport");
    frame.emplace<FlightControlDefinition>();
    frame.emplace<HealthDefinition>(100.0, 3e6);
    frame.emplace<MassDefinition>(rectangular_mass(28000, 30, 18));
    frame.emplace<CollisionShape>(std::vector<CircleCollider>{{{}, 15}});
    frame.emplace<Sensors>(10000.0, 6000.0);
    frame.mount("tank", tank);
    frame.mount("bay", cargo);
    frame.mount("warp", warp);
    const auto transport = catalog.publish_set(std::move(frame));

    const auto motor = [&](std::string name, EngineRole role, double thrust, double gimbal = 0) {
        return publish_module(catalog, name, MountKind::Engine,
            EngineSpecification{name, role, thrust, 3000, gimbal, true, 0.30}, {Connection::Fuel});
    };
    const auto slots = [](Vec2 main) {
        return std::vector{
            socket("tank", MountKind::Tank), socket("bay", MountKind::Cargo),
            socket("warp", MountKind::WarpDrive, {}, {Connection::Power}),
            socket("main", MountKind::Engine, main, {Connection::Fuel}),
            socket("left", MountKind::Engine, {-9, 4}, {Connection::Fuel}),
            socket("right", MountKind::Engine, {-9, -4}, {Connection::Fuel})
        };
    };
    auto carrier = catalog.create("Carrier");
    carrier.apply(transport);
    carrier.emplace<Hull>("Carrier", 30.0, 18.0, 15.0);
    carrier.emplace<MountPoints>(slots({}));
    carrier.mount("main", motor("Main", EngineRole::Main, 2e6));
    FrontierModels result{storage, catalog.publish(std::move(depot)), catalog.publish(std::move(carrier)), {}};
    if (pilot) {
        auto courier = catalog.create("Курьер");
        courier.apply(transport);
        courier.emplace<Hull>("Курьер", 30.0, 18.0, 15.0);
        courier.emplace<MountPoints>(slots({-10, 0}));
        courier.mount("main", motor("Main", EngineRole::Main, 2e6, constants::pi / 12));
        courier.mount("left", motor("Left", EngineRole::Left, 160000));
        courier.mount("right", motor("Right", EngineRole::Right, 160000));
        result.courier = catalog.publish(std::move(courier));
    }
    return result;
}

} // namespace sim
