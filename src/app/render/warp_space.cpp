#include "app/application.hpp"

#include <algorithm>
#include <cmath>

namespace {

// Полярная развёртка потока. Непрерывная угловая координата не оставляет шва у горизонта.
constexpr auto tunnel_fragment = R"glsl(
#version 120
uniform vec2 viewport;
uniform float time;
uniform float storm;
uniform float arrival;
float hash(vec2 p) {
    vec3 k = fract(p.xyx * vec3(0.1031, 0.1030, 0.0973));
    k += dot(k,k.yzx+33.33);
    return fract((k.x+k.y)*k.z);
}
float noise(vec2 p) {
    vec2 i = floor(p), d = fract(p);
    d = d*d*(3.-2.*d);
    return mix(mix(hash(i),hash(i+vec2(1,0)),d.x),mix(hash(i+vec2(0,1)),hash(i+1.),d.x),d.y);
}
float mist(vec2 p) {
    mat2 m = mat2(1.69,1.27,-1.27,1.69);
    return .52*noise(p)+.28*noise(m*p)+.14*noise(m*m*p)+.06*noise(m*m*m*p);
}
void main() {
    vec2 uv = gl_FragCoord.xy / viewport;
    vec2 p = (uv - vec2(.60,.525)) * vec2(viewport.x/viewport.y,1.);
    float r = max(.001,length(p));
    float z = log(r+.025);
    float turn = .65*z + time*.12 + .22*sin(z*1.7-time*.4);
    vec2 d = mat2(cos(turn),sin(turn),-sin(turn),cos(turn))*p/r;
    float depth = z*2.7-time*.72;
    float flow = mist(d*2.4+vec2(depth*.36, time*.09));
    float fold = depth + 3.8*flow + 1.4*d.y;
    float gas = mist(d*4.5+vec2(fold*.58,depth*.31));
    float wave = abs(sin(fold*1.65 + gas*3.1));
    float ribbon = pow(1.-wave,6.) + .42*pow(1.-wave,2.);
    float veil = smoothstep(.26,.84,gas) * (.55+.45*flow);
    vec3 cold = mix(vec3(.045,.28,.65),vec3(.11,.88,1.),smoothstep(.48,.75,gas));
    vec3 warm = mix(vec3(.47,.19,.94),vec3(1.,.11,.38),storm);
    vec3 tint = mix(cold,warm,smoothstep(-.66,.48,d.y+.57*sin(depth*.45)+storm*.48));
    float band = smoothstep(.02,.19,r)*(1.-smoothstep(.32,1.06,r));
    vec3 col = vec3(.009,.018,.062) + tint * (veil*.58 + ribbon*(.11+.54*veil)) * band;
    col += (.22+.19*storm)*warm*pow(flow,3.)*band;
    col += vec3(.18,.48,.96)*exp(-r*9.) + vec3(.8,.96,1.)*exp(-r*44.);
    col += vec3(.39,.75,1.)*exp(-abs(p.y)*155.)*exp(-abs(p.x)*6.);
    col += arrival*vec3(.35,.68,.94)*exp(-r*4.);
    col *= .37+.63*smoothstep(.01,.22,min(uv.y,1.-uv.y));
    gl_FragColor = vec4(col,1.);
}
)glsl";

} // namespace

void Application::draw_transit(const sim::SpacecraftRead& ship) {
    const auto size = sf::Vector2f(window.getSize());
    if (size.x < 1 || size.y < 1) return;
    if (!tunnel_attempted) {
        tunnel_attempted = true;
        tunnel_ready = sf::Shader::isAvailable() && tunnel.loadFromMemory(tunnel_fragment, sf::Shader::Fragment);
    }
    const auto& drive = ship.warp_drive;
    const auto tick = simulation_state.tick();
    const float seconds = static_cast<float>(std::fmod(drive.elapsed_seconds(tick), 4096.0));
    const float storm = static_cast<float>(drive.execution.entry_storm);
    const float progress = static_cast<float>(drive.transit_progress_at(tick));
    const float arrival = std::clamp((progress - .88f) / .12f, 0.f, 1.f);
    const sf::Vector2f focus{size.x * .60f, size.y * .475f};
    if (tunnel_ready) {
        tunnel.setUniform("viewport", sf::Glsl::Vec2(size));
        tunnel.setUniform("time", seconds);
        tunnel.setUniform("storm", storm);
        tunnel.setUniform("arrival", arrival);
        sf::RectangleShape field(size);
        window.draw(field, &tunnel);
    }

    // Лучи и следы видны также в контекстах без поддержки GLSL.
    sf::VertexArray rays(sf::Lines);
    const auto faint = sf::Color(71, 134, 253, 0);
    for (const auto& star : stars) {
        const float angle = star.x * 6.2831853f;
        const float phase = std::fmod(star.y + seconds * (.24f + star.brightness * .24f), 1.f);
        const auto distance = size.y * (.022f + phase * phase * 1.25f);
        const sf::Vector2f delta = distance * sf::Vector2f(std::cos(angle), std::sin(angle));
        const auto alpha = static_cast<sf::Uint8>(210 * star.brightness * std::sin(phase * 3.1415926f));
        rays.append({focus + delta * (.94f - .17f * star.brightness), faint});
        rays.append({focus + delta, {177, 229, 255, alpha}});
    }
    window.draw(rays, sf::BlendAdd);
    if (!tunnel_ready) {
        for (int i = 1; i < 32; ++i) {
            const float radius = i * size.y * .007f;
            sf::CircleShape halo(radius, 64);
            halo.setOrigin(radius, radius);
            halo.setPosition(focus);
            halo.setFillColor(sf::Color(static_cast<sf::Uint8>(60 + storm * 150), 98, 255, 7));
            window.draw(halo, sf::BlendAdd);
        }
    }

    const float length = std::min(size.x * .137f, size.y * .245f);
    const auto center = sf::Vector2f(size.x * .478f, size.y * .519f + std::sin(seconds * 1.3f) * length * .024f);
    const float angle = -10.f + 1.7f * std::sin(seconds * .81f);
    const bool artwork = hull_loaded && has_artwork(ship.id);
    sf::Transform pose;
    pose.translate(center).rotate(angle).scale(length, length);
    const auto nozzle = [&](int index) {
        return pose.transformPoint(artwork ? -.43f : -.32f, index * .185f);
    };
    const int engines = artwork ? 1 : 0;
    for (int i = -engines; i <= engines; ++i) {
        const auto base = nozzle(i);
        const auto tail = base + (base - focus) * (i == 0 ? 1.6f : 1.05f);
        const auto width = sf::Vector2f(0, length * (i == 0 ? .086f : .042f));
        const sf::Vertex trail[]{{tail, faint}, {base + width, faint},
            {base, sf::Color(99, 222, 255)}, {base - width, faint}};
        window.draw(trail, 4, sf::TriangleFan, sf::BlendAdd);
    }
    if (artwork) {
        const auto pixels = sf::Vector2f(hull_texture.getSize());
        sf::Sprite hull(hull_texture);
        hull.setOrigin(pixels * .5f);
        hull.setScale(length / pixels.x, length / pixels.x);
        hull.setPosition(center);
        hull.setRotation(angle);
        window.draw(hull);
    } else {
        sf::ConvexShape hull(3);
        hull.setPoint(0, center + sf::Vector2f(length * .4f, -length * .08f));
        hull.setPoint(1, center + sf::Vector2f(-length * .4f, -length * .12f));
        hull.setPoint(2, center + sf::Vector2f(-length * .32f, length * .18f));
        hull.setFillColor({172, 190, 213});
        window.draw(hull);
    }
    for (int i = -engines; i <= engines; ++i) {
        const auto base = nozzle(i);
        const float radius = length * (i == 0 ? .125f : .072f);
        sf::VertexArray glow(sf::TriangleFan);
        glow.append({base, sf::Color(172, 245, 255)});
        for (int k = 0; k <= 32; ++k) {
            const float a = k * 6.2831853f / 32;
            glow.append({base + radius * sf::Vector2f(std::cos(a), std::sin(a)), faint});
        }
        window.draw(glow, sf::BlendAdd);
    }
}
