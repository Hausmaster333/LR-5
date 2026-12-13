#pragma once

#include <stdexcept>

namespace ecs {

class InvalidEntity : public std::out_of_range {
    public:
        InvalidEntity() : std::out_of_range("ECS entity is invalid") {}
};

class MissingComponent : public std::out_of_range {
    public:
        MissingComponent() : std::out_of_range("ECS component is missing") {}
};

class DuplicateComponent : public std::logic_error {
    public:
        DuplicateComponent() : std::logic_error("ECS component already exists") {}
};

class StructuralMutationError : public std::logic_error {
    public:
        StructuralMutationError()
            : std::logic_error("ECS traversal and structural mutation cannot overlap") {}
};

} // namespace ecs
