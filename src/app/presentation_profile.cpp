#include "app/presentation_profile.hpp"
#include "scenarios/lr5.hpp"
#include "scenarios/lr5_parameters.hpp"

namespace app {

PresentationProfile lr5_presentation() {
    PresentationProfile profile;
    profile.build_world = scenarios::make_lr5;
    profile.decorated_system = scenarios::lr5_solar_system;
    profile.ring_body = scenarios::lr5_saturn;
    profile.gravity_control = scenarios::lr5_pan;
    profile.lr5_demonstrations = true;
    profile.highlighted_gravity_sources = {scenarios::lr5_saturn, scenarios::lr5_pan};
    profile.ring_inner_radius = scenarios::lr5_parameters::a_ring_inner_radius;
    profile.ring_outer_radius = scenarios::lr5_parameters::a_ring_outer_radius;
    profile.companion_orbit_radius = scenarios::lr5_parameters::pan_orbital_radius;
    profile.initial_beacon_label = [](const sim::NavigationBeacon& beacon) {
        auto label = beacon.name.substr(0, beacon.name.find(':'));
        if (beacon.type == sim::NavigationBeaconType::Interstellar) {
            if (label == "Solar System") label = "Solar";
            if (label == "Andromeda Gateway") label = "Andromeda";
            label += " gateway";
        }
        return label;
    };
    return profile;
}

} // namespace app
