#pragma once

#include <ecs/ecs.hpp>
#include "sim/physics/vec2.hpp"

#include <algorithm>
#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <tuple>
#include <typeindex>
#include <type_traits>
#include <utility>
#include <vector>

namespace sim {

class WorldRegistry;
class PrototypeCatalog;
class PrototypeBuilder;
class Simulation;
struct ModelPlacement;
struct EngineSpecification;
struct TurretSpecification;
struct CatalogIdentity {};
struct ModelIdentity {};

struct PrototypeId {
    std::shared_ptr<const CatalogIdentity> catalog;
    ecs::Entity key;
    std::shared_ptr<const ModelIdentity> publication;
    bool operator==(const PrototypeId&) const = default;
};

struct DefinitionSetId {
    std::shared_ptr<const CatalogIdentity> catalog;
    ecs::Entity key;
    std::shared_ptr<const ModelIdentity> publication;
};

enum class MountKind {
    Engine,
    Turret,
    Tank,
    Cargo,
    Structural,
    Sensor,
    Launcher,
    WarpDrive,
    MiningRig
};

enum class Connection {
    Power,
    Fuel,
    Data,
    Cooling
};

struct Classification {
    std::string name;
    std::vector<std::string> tags;
};

struct ModuleDefinition {
    MountKind kind;
    std::optional<Vec2> size;
    std::vector<Connection> required;
};

struct MountPoint {
    std::string name;
    MountKind kind;
    Vec2 position;
    double angle{};
    std::optional<double> max_mass;
    std::optional<Vec2> max_size;
    std::vector<Connection> supplied;
};

struct MountPoints {
    std::vector<MountPoint> slots;
};

struct Installation {
    std::string slot;
    PrototypeId model;
};

struct MassDefinition {
    double mass;
    Vec2 center;
    double inertia;
};

struct FuelDefinition {
    double capacity;
};

struct CargoDefinition {
    std::uint64_t lots;
    double mass_per_lot;
};

struct HealthDefinition {
    double maximum;
    double impact_energy_per_point;
};

struct ModelOperation {
    std::type_index type;
    void (*copy)(ecs::Registry&, ecs::Entity, ecs::Entity);
    void (*erase)(ecs::Registry&, ecs::Entity);
    void (*spawn)(const ecs::Registry&, ecs::Entity, WorldRegistry&, ecs::Entity);
};

class PrototypeCatalog {
    private:
        friend class PrototypeBuilder;
        friend class Simulation;
        friend class ModelPublication;

        struct Record {
            using StableStorage = void;
            using SnapshotStorage = void;
            std::string name;
            std::vector<ModelOperation> operations;
            std::vector<Installation> installations;
            MassDefinition dry{};
            MassDefinition loaded{};
            bool known_loaded_mass{};
            std::size_t turret_count{};
            std::size_t drive_count{};
            std::size_t launcher_count{};
        };

        struct Published {
            using SnapshotStorage = void;
            std::shared_ptr<const ModelIdentity> token;
        };
        struct DefinitionSet {
            using SnapshotStorage = void;
            std::shared_ptr<const ModelIdentity> token;
        };

        template <class T>
        struct Field {
            using StableStorage = void;
            using SnapshotStorage = void;
            static constexpr bool shared = requires { typename T::SharedSpecification; };
            using Storage = std::conditional_t<shared, std::shared_ptr<const T>, T>;
            Storage value;

            static Storage store(T definition);
        };

        const std::shared_ptr<const CatalogIdentity> identity_token = std::make_shared<CatalogIdentity>();
        std::unique_ptr<ecs::Registry> storage = std::make_unique<ecs::Registry>();
        ecs::Registry& data = *storage;

        explicit PrototypeCatalog(const PrototypeCatalog& source);
        const Record& model(PrototypeId id) const;
        const Record& fragment(DefinitionSetId id) const;
        void validate(ecs::Entity key);
        void populate(WorldRegistry& world, ecs::Entity object, PrototypeId id) const;
        ecs::Entity place(WorldRegistry& world, const ModelPlacement& placement) const;

    public:
        PrototypeCatalog() = default;
        PrototypeCatalog& operator=(const PrototypeCatalog&) = delete;
        std::shared_ptr<PrototypeCatalog> snapshot() const;
        PrototypeBuilder create(std::string name) &;
        PrototypeBuilder clone(PrototypeId source, std::string name) &;
        PrototypeId publish(PrototypeBuilder&& draft);
        DefinitionSetId publish_set(PrototypeBuilder&& draft);

        template <class T>
        const T* try_get(PrototypeId id) const;

        template <class... Ts>
        std::vector<PrototypeId> matching() const;

        const MassDefinition& dry_mass(PrototypeId id) const { return model(id).dry; }
        const std::vector<Installation>& installations(PrototypeId id) const { return model(id).installations; }
        double loaded_mass(PrototypeId id) const { return model(id).loaded.mass; }

        ecs::Entity spawn(WorldRegistry& world, PrototypeId id, std::uint32_t identity,
            std::uint32_t system, Vec2 position) const;
};

class PrototypeBuilder {
    private:
        friend class PrototypeCatalog;
        PrototypeCatalog& owner;
        ecs::Entity key;

        PrototypeBuilder(PrototypeCatalog& catalog, std::string name);
        PrototypeCatalog::Record& record() const;
        void append(const PrototypeCatalog::Record& source, ecs::Entity source_key);

    public:
        ~PrototypeBuilder();
        PrototypeBuilder(const PrototypeBuilder&) = delete;
        PrototypeBuilder& operator=(const PrototypeBuilder&) = delete;
        PrototypeBuilder(PrototypeBuilder&& other) noexcept;

        template <class T, class... Args>
        void emplace(Args&&... args);

        template <class T, class... Args>
        void replace(Args&&... args);

        template <class T>
        void remove();

        void apply(DefinitionSetId set);
        void mount(std::string slot, PrototypeId model);
        void unmount(const std::string& slot);
};

void instantiate(WorldRegistry&, ecs::Entity, const std::shared_ptr<const EngineSpecification>&);
void instantiate(WorldRegistry&, ecs::Entity, const std::shared_ptr<const TurretSpecification>&);
void instantiate(WorldRegistry&, ecs::Entity, const FuelDefinition&);
void instantiate(WorldRegistry&, ecs::Entity, const CargoDefinition&);
void instantiate(WorldRegistry&, ecs::Entity, const HealthDefinition&);

} // namespace sim

#include "sim/models/prototype_catalog.tpp"
