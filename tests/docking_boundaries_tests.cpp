#include "model_fixture.hpp"
#include "world_geometry_fixture.hpp"
#include "sim/simulation.hpp"
#include <iostream>
#include <stdexcept>
#include <string>

constexpr double radians(double degrees) { return degrees * sim::constants::pi / 180.0; }
static void check(bool fact,const char* label) {
    if (!fact) throw std::runtime_error(label);
}

sim::WorldDefinition profile(bool occupied = false, bool powered = true, bool impact = false) {
    sim::WorldDefinition d;
    sim::Galaxy g; g.id=1;
    sim::StarSystem region; region.id=2;
    sim::CelestialBody star; star.id=3; star.mass=1e20; star.radius=1000;
    star.type=sim::CelestialBodyType::Star;
    region.celestial_bodies={star}; g.star_systems={region}; d.universe.galaxies={g};
    auto catalog = std::make_shared<sim::PrototypeCatalog>();
    d.catalog = catalog;
    auto vessel = model_fixture::vessel(*catalog);
    if (powered) vessel.mount("main", model_fixture::motor(*catalog, 10000));
    std::vector<sim::CircleCollider> geometry;
    if (impact) {
        geometry.push_back({{0, 3}, 5});
        vessel.emplace<sim::CollisionShape>(geometry);
    }
    const auto model = catalog->publish(std::move(vessel));
    const auto depot = model_fixture::station(*catalog, 1800.0, !impact, geometry);
    d.active_ship = 10;
    d.models.push_back({model, 10, 2, {}, {}, 0, 0, {}});
    d.models.push_back(model_fixture::orbit(depot, 12, {1e7, 0}));
    d.models.push_back(model_fixture::orbit(depot, 14, {1e7 + 1e5, 0}));
    if (occupied) {
        d.models.push_back({model, 11, 2, {}, {}, 0, 0, {}});
        d.initial_docking.push_back({11, 12, 0});
    }
    return d;
}

void setup(sim::Simulation& world,double distance,double speed,double angle,double rate,std::uint32_t id=12) {
    auto& ship=sim::WorldGeometryFixture::active_ship_for_setup(world);const auto* station=world.find_station(id);
    const auto offset=sim::rotated({ship.length/2,0},angle);
    const auto stern=station->world_point(station->ports.front().local_position)+sim::Vec2{distance,0};
    ship.body.angle=angle; ship.body.angular_velocity=rate;
    ship.body.position=ship.previous_position=stern+offset;
    ship.body.velocity=sim::Vec2{speed,0}+sim::perpendicular(offset)*rate;
}

void check_off_center_contact() {
    auto scene = profile(false, true, true);
    scene.models.front().position = scene.models[1].position + sim::Vec2{9, 0};
    scene.models.front().velocity = {-1, 0};
    sim::Simulation world(std::move(scene));
    world.step(sim::constants::fixed_time_step, {});
    const auto& vessel = world.active_spacecraft().body;
    const auto& base = world.find_station(12)->body;
    check(vessel.angular_velocity < 0 && base.angular_velocity > 0,
        "offset impact rotates the ship and the station in opposite directions");
    const auto ship_spin = vessel.inertia * vessel.angular_velocity;
    const auto station_spin = base.inertia * base.angular_velocity;
    check(std::abs(ship_spin + station_spin) < 1e-8 * std::abs(ship_spin),
        "equal contact arms transfer equal and opposite angular impulses");
}

static void check_orbit_models() {
    auto scene = profile();
    auto catalog = scene.catalog->snapshot();
    auto variant = catalog->clone(scene.models[1].model, "Efficient depot");
    variant.replace<sim::OrbitControlDefinition>(sim::OrbitControlDefinition{0, .005, 5e-6, 6000});
    scene.models[2].model = catalog->publish(std::move(variant));
    scene.catalog = catalog;
    scene.models[0].position = {2e7, 0};
    scene.models[1].angle = scene.models[2].angle = .5;
    sim::Simulation world(std::move(scene));
    world.step(sim::constants::fixed_time_step, {});
    const auto& a = world.find_station(12)->telemetry;
    const auto& b = world.find_station(14)->telemetry;
    check(a.attitude_control_mass_flow > 0 && a.attitude_control_torque == b.attitude_control_torque,
          "both stations should correct the same angular error");
    check(std::abs(a.attitude_control_mass_flow - 2 * b.attitude_control_mass_flow) < 1e-8,
          "specific impulse is local to the station model");
}

int main() {
    check_orbit_models();
    check_off_center_contact();
    struct Case { const char* name; double d,v,a,w; bool direct,assisted; };
    for (const auto& test : {
        Case{"direct_distance_on",25,0,0,0,true,false},
        Case{"direct_distance_out",25.0001,0,0,0,false,true},
        Case{"direct_velocity_on",15,5,0,0,true,false},
        Case{"direct_velocity_out",15,5.0001,0,0,false,true},
        Case{"direct_angle_on",15,0,radians(12),0,true,false},
        Case{"direct_angle_out",15,0,radians(12)+1e-8,0,false,true},
        Case{"direct_spin_on",15,0,0,radians(2),true,false},
        Case{"direct_spin_out",15,0,0,radians(2)+1e-8,false,true},
        Case{"soft_distance_on",250,0,0,0,false,true},
        Case{"soft_distance_out",250.0001,0,0,0,false,false},
        Case{"soft_velocity_on",50,25,0,0,false,true},
        Case{"soft_velocity_out",50,25.0001,0,0,false,false},
        Case{"soft_angle_on",50,0,radians(75),0,false,true},
        Case{"soft_angle_out",50,0,radians(75)+1e-8,0,false,false},
        Case{"soft_spin_on",50,0,0,radians(20),false,true},
        Case{"soft_spin_out",50,0,0,radians(20)+1e-8,false,false}}) {
        sim::Simulation world(profile());
        setup(world,test.d,test.v,test.a,test.w);
        const auto hint=world.docking_solution();
        check(hint.has_port && hint.station_id==12 && hint.port_id==0 && hint.can_dock==test.direct,test.name);
        const auto result=world.try_toggle_docking_for_ship(10,12,false);
        check(result.success==(test.direct||test.assisted) && world.active_spacecraft().docked()==test.direct &&
            world.active_spacecraft().docking_assist.has_value()==test.assisted,test.name);
        std::cout << test.name << " PASS\n";
    }
    sim::Simulation world(profile());
    setup(world,15,0,0,0);
    check(world.docking_solution().can_dock,"real hint before access change");
    world.set_station_policy(12,{factions::AccessPolicy::Closed,0});
    check(!world.try_toggle_docking_for_ship(10,12,false).success && !world.active_spacecraft().docked(),
          "access is checked again by the input handler");
    setup(world,1200,30,0,0,14);
    check(world.try_toggle_docking_for_ship(10,14,true).success &&
        world.active_spacecraft().docking_assist==sim::DockingReference{14,0},"bounded exact distance and speed");
    sim::Simulation occupied(profile(true));
    setup(occupied,15,0,0,0);
    check(!occupied.try_toggle_docking_for_ship(10,12,false).success && occupied.docking_solution().station_id==14,
        "an occupied port cannot be selected, distinct station still discoverable");
    auto unpowered_profile = profile(false, false);
    sim::Simulation unpowered(std::move(unpowered_profile));
    setup(unpowered,50,0,0,0);
    check(!unpowered.try_toggle_docking_for_ship(10,12,false).success &&
        !unpowered.active_spacecraft().docking_assist, "soft capture rejects unavailable propulsion");
    auto reserve_profile = profile();
    reserve_profile.models.front().fuel = 1e-8;
    sim::Simulation reserve(std::move(reserve_profile));
    setup(reserve,50,0,0,0);
    check(reserve.try_toggle_docking_for_ship(10,12,false).success, "soft capture begins with available fuel");
    for (int step = 0; step < 3; ++step) reserve.step(sim::constants::fixed_time_step,{});
    check(reserve.active_spacecraft().fuel_mass == 0 && !reserve.active_spacecraft().docking_assist &&
        !reserve.active_spacecraft().docked(), "soft capture stops after exhausting the tank");
    std::cout << "A11 PASS 16 tight/soft threshold variants, bounded, access changed, occupied, second StationId\n";
}
