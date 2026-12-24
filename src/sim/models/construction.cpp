#include "sim/models/construction.hpp"

namespace sim {

MassDefinition rectangular_mass(double mass, double length, double width) {
    return {mass, {}, mass * (length * length + width * width) / 12.0};
}

MountPoint socket(std::string name, MountKind kind, Vec2 position, std::vector<Connection> supplied) {
    return {std::move(name), kind, position, 0, {}, {}, std::move(supplied)};
}

// В журнал попадают только новые публикации. Заимствованные серии остаются в каталоге.
class ModelPublication {
    private:
        PrototypeCatalog& catalog;
        std::vector<ecs::Entity> created;

    public:
        explicit ModelPublication(PrototypeCatalog& owner) : catalog(owner) {}
        ModelPublication(const ModelPublication&) = delete;
        ModelPublication& operator=(const ModelPublication&) = delete;

        PrototypeId add(PrototypeBuilder&& draft) {
            created.emplace_back(ecs::null_entity);
            try {
                auto id = catalog.publish(std::move(draft));
                created.back() = id.key;
                return id;
            } catch (...) {
                created.pop_back();
                throw;
            }
        }

        ~ModelPublication() {
            while (!created.empty()) {
                catalog.data.destroy(created.back());
                created.pop_back();
            }
        }

        PrototypeId commit(PrototypeBuilder&& root) {
            auto result = catalog.publish(std::move(root));
            created.clear();
            return result;
        }
};

namespace {

PrototypeId define_missile_series(ModelPublication& batch, PrototypeCatalog& catalog, MissileType type, const MissileSpecification& spec) {
    for (const auto& model : catalog.matching<MissileSeries>()) {
        const auto& series = *catalog.try_get<MissileSeries>(model);
        if (series.type == type && series.specification == spec) return model;
    }
    auto model = catalog.create(type == MissileType::Standard ? "Missile" : "Homing missile");
    const auto dry = spec.dry_mass();
    model.emplace<MissileSeries>(type, spec);
    model.emplace<MassDefinition>(dry, Vec2{}, 0.5 * dry * spec.collision_radius * spec.collision_radius);
    MountPoints mounts;
    if (spec.fuel_mass > 0) {
        mounts.slots.push_back(socket("propellant", MountKind::Tank));
        auto tank = catalog.create("Missile tank");
        tank.emplace<ModuleDefinition>(ModuleDefinition{MountKind::Tank, {}, {}});
        tank.emplace<FuelDefinition>(spec.fuel_mass);
        model.mount("propellant", batch.add(std::move(tank)));
    }
    model.emplace<MountPoints>(std::move(mounts));
    return batch.add(std::move(model));
}

PrototypeId define_projectile_series(ModelPublication& batch, PrototypeCatalog& catalog, const RailgunSpecification& spec) {
    const ProjectileSeries series{spec.projectile_mass, spec.projectile_radius, spec.projectile_lifetime};
    for (const auto& model : catalog.matching<ProjectileSeries>()) {
        if (*catalog.try_get<ProjectileSeries>(model) == series) return model;
    }
    auto model = catalog.create("Railgun projectile");
    model.emplace<ProjectileSeries>(series);
    model.emplace<MassDefinition>(series.mass, Vec2{}, 0.5 * series.mass * series.radius * series.radius);
    return batch.add(std::move(model));
}

}

PrototypeId publish_armed(PrototypeCatalog& catalog, PrototypeBuilder&& root, Ammunition ammo,
    std::optional<MissileSpecification> standard, std::optional<MissileSpecification> homing,
    std::optional<RailgunSpecification> railgun) {
    ModelPublication batch(catalog);
    WeaponLoadout weapons{};
    if (standard) weapons.standard_series = define_missile_series(batch, catalog, MissileType::Standard, *standard);
    if (homing) weapons.homing_series = define_missile_series(batch, catalog, MissileType::Homing, *homing);
    if (railgun) {
        weapons.railgun = *railgun;
        weapons.railgun_series = define_projectile_series(batch, catalog, *railgun);
    }
    root.emplace<ArmamentDefinition>(ArmamentDefinition{ammo, std::move(weapons), {}});
    try {
        return batch.commit(std::move(root));
    } catch (...) {
        // Отменённые серии нельзя оставлять в доступном для исправления черновике.
        root.remove<ArmamentDefinition>();
        throw;
    }
}

} // namespace sim
