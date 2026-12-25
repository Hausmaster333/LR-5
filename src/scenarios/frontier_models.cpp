#include "scenarios/frontier_models.hpp"
#include "sim/models/construction.hpp"

#include <cmath>

namespace scenarios {

using namespace sim;

FrontierModels frontier_models(std::uint32_t capacity, bool pilot) {
    auto storage = std::make_shared<PrototypeCatalog>();
    auto& catalog = *storage;

    auto depot = catalog.create("Depot");
    constexpr auto width = 1400.0;
    constexpr auto height = 800.0;
    depot.emplace<Classification>(Classification{"Орбитальный склад", {"logistics"}});
    depot.emplace<HullArtwork>();
    depot.emplace<Hull>("Орбитальный склад", height, width, std::hypot(width, height) * 0.5);
    depot.emplace<MassDefinition>(rectangular_mass(12.0e9, height, width));
    depot.emplace<CollisionShape>(std::vector<CircleCollider>{{{-400, 0}, 290}, {{}, 320}, {{400, 0}, 290}});
    DockingPorts layout;
    for (int i = 0; i < 5; ++i)
        layout.ports.push_back({std::size_t(i + 1), "Док " + std::to_string(i + 1),
            {(i - 2) * 140.0, 390}, {0, 1}, 80, 45, 240, {}});
    depot.emplace<DockingPorts>(std::move(layout));
    depot.emplace<OrbitControlDefinition>(1800.0);
    depot.emplace<MountPoints>(std::vector{socket("reserve", MountKind::Tank),
        socket("rig", MountKind::MiningRig, {}, {Connection::Power})});
    depot.mount("reserve", publish_module(catalog, "Depot reserve", MountKind::Tank,
        FuelDefinition{1.0e9}));

    const auto tank = publish_module(catalog, "Tank", MountKind::Tank, FuelDefinition{24000});
    const auto cargo = publish_module(catalog, "Hold", MountKind::Cargo, CargoDefinition{capacity, 0});
    const auto warp = publish_module(catalog, "Drive", MountKind::WarpDrive,
        WarpDefinition{{1, 1, 3, 6, 0.7}, {1e9}}, {Connection::Power});
    auto frame = catalog.create("Light transport");
    frame.emplace<HullArtwork>();
    frame.emplace<FlightControlDefinition>();
    frame.emplace<CargoTerminal>(1450.0);
    frame.emplace<HealthDefinition>(100.0, 3e6);
    frame.emplace<MassDefinition>(rectangular_mass(28000, 30, 18));
    frame.emplace<CollisionShape>(std::vector<CircleCollider>{{{}, 15}});
    frame.emplace<Sensors>(10000.0, 6000.0, true, 30e6);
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
            socket("rig", MountKind::MiningRig, {}, {Connection::Power}),
            socket("warp", MountKind::WarpDrive, {}, {Connection::Power}),
            socket("main", MountKind::Engine, main, {Connection::Fuel}),
            socket("left", MountKind::Engine, {-9, 4}, {Connection::Fuel}),
            socket("right", MountKind::Engine, {-9, -4}, {Connection::Fuel})
        };
    };
    auto carrier = catalog.create("Carrier");
    carrier.apply(transport);
    carrier.emplace<Classification>(Classification{"Лёгкий транспорт", {"civilian", "transport"}});
    carrier.emplace<Hull>("Лёгкий транспорт", 30.0, 18.0, 15.0);
    carrier.emplace<MountPoints>(slots({-10, 0}));
    carrier.mount("main", motor("Main", EngineRole::Main, 2e6, constants::pi / 12));
    const auto dock = catalog.publish(std::move(depot));
    auto terminal = catalog.clone(dock, "Freight terminal");
    const auto set_station_name = [&](auto& model, const std::string& name, std::vector<std::string> tags) {
        model.template replace<Classification>(Classification{name, std::move(tags)});
        model.template replace<Hull>(name, height, width, std::hypot(width, height) * .5);
    };
    set_station_name(terminal, "Грузовой терминал", {"logistics"});
    terminal.replace<HullArtwork>(HullArtwork{"cargo_terminal"});
    terminal.emplace<CargoTerminal>(1450.0);
    FrontierModels result{storage, catalog.publish(std::move(terminal)), catalog.publish(std::move(carrier)), {}, dock};
    auto mine = catalog.clone(result.depot, "Extraction platform");
    mine.replace<HullArtwork>(HullArtwork{"mining_complex"});
    set_station_name(mine, "Добывающая платформа", {"industrial"});
    mine.mount("rig", publish_module(catalog, "Industrial drill", MountKind::MiningRig,
        MiningRig{6., 1500.}, {Connection::Power}));
    result.mine = catalog.publish(std::move(mine));
    auto research = catalog.clone(result.depot, "Research outpost");
    research.replace<HullArtwork>(HullArtwork{"research_station"});
    set_station_name(research, "Научная станция", {"research", "logistics"});
    result.research = catalog.publish(std::move(research));
    auto fuel = catalog.clone(result.depot, "Fuel depot");
    fuel.replace<HullArtwork>(HullArtwork{"fuel_station"});
    set_station_name(fuel, "Топливная станция", {"fuel", "logistics"});
    result.fuel = catalog.publish(std::move(fuel));
    auto miner = catalog.clone(result.carrier, "Miner");
    miner.replace<Classification>(Classification{"Добывающий корабль", {"civilian", "mining"}});
    miner.mount("rig", publish_module(catalog, "Mobile drill", MountKind::MiningRig,
        MiningRig{3., 1500.}, {Connection::Power}));
    result.miner = catalog.publish(std::move(miner));
    if (pilot) {
        auto courier = catalog.create("Курьер");
        courier.apply(transport);
        courier.emplace<Classification>(Classification{"Курьер", {"civilian", "courier"}});
        courier.emplace<Hull>("Курьер", 30.0, 18.0, 15.0);
        courier.emplace<MountPoints>(slots({-10, 0}));
        courier.mount("main", motor("Main", EngineRole::Main, 2e6, constants::pi / 12));
        courier.mount("left", motor("Left", EngineRole::Left, 160000));
        courier.mount("right", motor("Right", EngineRole::Right, 160000));
        result.courier = catalog.publish(std::move(courier));
    }
    return result;
}

} // namespace scenarios
