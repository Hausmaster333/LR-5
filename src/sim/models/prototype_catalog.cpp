#include "sim/models/prototype_catalog.hpp"

#include <cmath>

namespace sim {

PrototypeCatalog::PrototypeCatalog(const PrototypeCatalog& source)
    : identity_token(source.identity_token), storage(source.data.snapshot()) {
    std::vector<ecs::Entity> drafts;
    for (auto [key, record] : data.view<Record>()) {
        if (!data.has<Published>(key) && !data.has<DefinitionSet>(key)) drafts.push_back(key);
    }
    for (auto key : drafts) data.destroy(key);
}

std::shared_ptr<PrototypeCatalog> PrototypeCatalog::snapshot() const {
    return std::shared_ptr<PrototypeCatalog>(new PrototypeCatalog(*this));
}

PrototypeBuilder::PrototypeBuilder(PrototypeCatalog& catalog, std::string name)
    : owner(catalog), key(owner.data.create()) {
    try {
        if (name.empty()) throw std::invalid_argument("empty prototype name");
        owner.data.emplace<PrototypeCatalog::Record>(key, PrototypeCatalog::Record{std::move(name), {}, {}});
    } catch (...) {
        owner.data.destroy(key);
        throw;
    }
}

PrototypeBuilder::PrototypeBuilder(PrototypeBuilder&& other) noexcept
    : owner(other.owner), key(std::exchange(other.key, ecs::null_entity)) {}

PrototypeBuilder::~PrototypeBuilder() {
    if (key != ecs::null_entity) owner.data.destroy(key);
}

PrototypeCatalog::Record& PrototypeBuilder::record() const {
    if (key == ecs::null_entity) throw std::logic_error("closed prototype builder");
    return owner.data.get<PrototypeCatalog::Record>(key);
}

const PrototypeCatalog::Record& PrototypeCatalog::model(PrototypeId id) const {
    const auto* published = data.try_get<Published>(id.key);
    if (id.catalog != identity_token || !published || published->token != id.publication) {
        throw std::invalid_argument("invalid model");
    }
    return data.get<Record>(id.key);
}

const PrototypeCatalog::Record& PrototypeCatalog::fragment(DefinitionSetId id) const {
    const auto* published = data.try_get<DefinitionSet>(id.key);
    if (id.catalog != identity_token || !published || published->token != id.publication) {
        throw std::invalid_argument("invalid set");
    }
    return data.get<Record>(id.key);
}

PrototypeBuilder PrototypeCatalog::create(std::string name) & {
    return PrototypeBuilder(*this, std::move(name));
}

PrototypeBuilder PrototypeCatalog::clone(PrototypeId source, std::string name) & {
    auto result = create(std::move(name));
    result.append(model(source), source.key);
    return result;
}

void PrototypeBuilder::mount(std::string slot, PrototypeId model) {
    auto& mounts = record().installations;
    owner.model(model);
    if (slot.empty() || std::any_of(mounts.begin(), mounts.end(), [&](const auto& m) { return m.slot == slot; })) {
        throw std::invalid_argument("empty or occupied slot");
    }
    mounts.push_back({std::move(slot), model});
}

void PrototypeBuilder::unmount(const std::string& slot) {
    if (!std::erase_if(record().installations, [&](const auto& m) { return m.slot == slot; })) {
        throw std::invalid_argument("missing installation");
    }
}

void PrototypeBuilder::append(const PrototypeCatalog::Record& source, ecs::Entity source_key) {
    auto& target = record();
    const auto count = target.operations.size();
    const auto installed = target.installations.size();
    target.operations.reserve(count + source.operations.size());
    try {
        for (const auto& mount_info : source.installations) mount(mount_info.slot, mount_info.model);
        for (const auto& operation : source.operations) {
            for (const auto& existing : target.operations) {
                if (existing.type == operation.type) throw std::invalid_argument("definition conflict");
            }
            operation.copy(owner.data, source_key, key);
            target.operations.push_back(operation);
        }
    } catch (...) {
        while (target.operations.size() > count) {
            target.operations.back().erase(owner.data, key);
            target.operations.pop_back();
        }
        target.installations.resize(installed);
        throw;
    }
}

void PrototypeBuilder::apply(DefinitionSetId set) {
    append(owner.fragment(set), set.key);
}

DefinitionSetId PrototypeCatalog::publish_set(PrototypeBuilder&& draft) {
    if (&draft.owner != this) throw std::invalid_argument("foreign draft");
    draft.record();
    auto token = std::make_shared<ModelIdentity>();
    data.emplace<DefinitionSet>(draft.key, DefinitionSet{token});
    return {identity_token, std::exchange(draft.key, ecs::null_entity), std::move(token)};
}

PrototypeId PrototypeCatalog::publish(PrototypeBuilder&& draft) {
    if (&draft.owner != this) throw std::invalid_argument("foreign draft");
    draft.record();
    validate(draft.key);
    auto token = std::make_shared<ModelIdentity>();
    data.emplace<Published>(draft.key, Published{token});
    return {identity_token, std::exchange(draft.key, ecs::null_entity), std::move(token)};
}

} // namespace sim
