#include "app/application.hpp"

#include <algorithm>
#include <cmath>
#include <random>

namespace {

// Координаты отсчитываются от центра диска, полоса атмосферы выходит за его край.
constexpr auto sky_fragment = R"glsl(
#version 120
uniform int layer;
uniform sampler2D grain;
uniform vec2 center;
uniform vec2 light;
uniform float radius;
uniform float seed;
uniform float time;
uniform float strength;
uniform vec3 tint;
uniform vec4 climate;
uniform bool giant;

float field(vec2 p) {
    vec2 i = floor(p), d = fract(p);
    return texture2D(grain, (i + d*d*(3.-2.*d) + .5)/256.).r;
}
float mist(vec2 p) {
    mat2 m = mat2(1.63,1.31,-1.31,1.63);
    return .49*field(p)+.26*field(m*p)+.14*field(m*m*p)+.075*field(m*m*m*p)+.035*field(m*m*m*m*p);
}
// Плотность в координатах диска, круглый профиль в пикселях экрана.
float stars(vec2 p, float count) {
    vec2 grid=p*count+seed;
    vec3 rnd=texture2D(grain,(floor(grid)+.5)/256.).rgb;
    float spacing=radius/count;
    vec2 delta=(fract(grid)-.23-.54*rnd.xy)*spacing;
    float d2=dot(delta,delta);
    float size=min(.47+.57*rnd.z, .095*spacing);
    float v=d2/max(.01,size*size);
    return smoothstep(3.,8.,spacing)*rnd.z*rnd.z*(exp(-v)+.09*exp(-.19*v))*(1.-smoothstep(4.,6.,v));
}
void main() {
    vec2 p = (gl_FragCoord.xy-center)/radius;
    float r = length(p);
    if (layer==0) {
        float dust = mist(p*4.+seed);
        float cloud = mist(p*8.+dust*3.);
        float band = abs(p.y-.34*p.x+(dust-.5)*.8);
        float v = pow(max(0.,cloud-.23),2.)*exp(-band*3.3);
        gl_FragColor=vec4(vec3(.014,.025,.060)+v*vec3(.17,.28,.59),1.);
        return;
    }
    if (layer==1) {
        vec2 q=vec2(p.x,p.y*1.48+.27*p.x);
        float d=length(q);
        if(d>1.) discard;
        float dust=mist(q*11.+seed);
        float arms=sin(atan(q.y,q.x)*3.-d*14.+dust*4.+seed)*.5+.5;
        float points=1.85*stars(p,91.)+1.18*stars(p,198.)+.82*stars(p,401.);
        float v=(.12+arms*arms)*(.14+dust*dust+points)*exp(-1.9*d)*(1.-smoothstep(.72,1.,d));
        gl_FragColor=vec4((vec3(.43,.58,1.)*v+vec3(1.,.79,.48)*exp(-d*10.))*strength,1.);
        return;
    }
    if(layer==4) {
        float a=atan(p.y,p.x);
        float f=mist(p*4.+time*.13);
        float fold=sin(4.*a+11.*r+5.*f-time*.52);
        float gas=mist(p*9.+fold+time*.07);
        float arc=pow(max(0.,1.-abs(gas-.48)*11.),5.);
        float core=(1.-smoothstep(.0,.45,r))*smoothstep(.55,1.,strength);
        vec3 col=vec3(.29,.048,.61)*gas*gas+vec3(.87,.41,1.)*arc*(.55+.45*sin(a*5.+time*4.));
        col+=vec3(.91,.03,.18)*core;
        gl_FragColor=vec4(col*strength*(1.-smoothstep(.7,1.,r)),1.);
        return;
    }
    if(layer==2) {
        float v=mist(6.*p+seed+time*.03);
        float corona=exp(-max(0.,r-1.)*2.35)*(.44+.78*v);
        float a=atan(p.y,p.x);
        float strand=mist(vec2(cos(a),sin(a))*13.+r*1.3+time*.06);
        vec3 fire=tint;
        vec3 col=fire*corona*(.54+strand*strand*1.6);
        if(r<1.) col=fire*(.84+.35*v)+vec3(.32)*pow(v,3.);
        gl_FragColor=vec4(col,1.);
        return;
    }

    float h=max(.001,min(.098,38./radius));
    vec3 air=mix(vec3(.18,.58,1.),tint,.32)*(.25+.75*climate.z);
    if(strength<0.) air*=.08;
    float rim=exp(-abs(1.-r)*2.1/h);
    if(r>1.){
        gl_FragColor=vec4(air*1.5,clamp(rim*.91+.23*exp(-(r-1.)*.56/h),0.,1.)*(strength<0. ? 0. : .35+.65*climate.z)*(1.-smoothstep(1.2,1.37,r)));
        return;
    }
    float z=sqrt(max(0.,1.-r*r));
    float l=dot(p,light)+.19*z;
    vec2 uv=vec2(atan(p.x,z),asin(clamp(p.y,-1.,1.)))+seed;
    float f=mist(uv*5.);
    float detail=mist(uv*21.+f*4.);
    float altitude=.67*f+.33*detail;
    float waterline=.18+.64*climate.y;
    float ground=smoothstep(waterline-.012,waterline+.012,altitude);
    float clouds=smoothstep(.72-.34*climate.z,.88-.34*climate.z,mist(uv*vec2(9.,19.)+f*4.+time*.002));
    vec3 land;
    float lava=0.;
    if(strength<0.) {
        land=tint*(.27+.79*detail);
    } else if(giant) {
        float lat=p.y+.041*(detail-.5)+.095*(f-.5);
        float jet=mist(vec2(uv.x*2.,lat*37.+seed));
        float bands=.52*jet+.32*detail+.16*sin(lat*62.+f*5.);
        land=mix(tint*.37,tint*1.42,smoothstep(.15,.83,bands));
        land=mix(land,vec3(.95,.95,.89),smoothstep(.58,.8,bands)*.58);
    } else {
        vec3 rock=tint*(.37+1.18*detail);
        vec3 sea=mix(vec3(.01,.06,.22),vec3(.04,.44,.55),smoothstep(waterline-.12,waterline,altitude));
        land=mix(sea,rock,ground);
        float ice=1.-smoothstep(221.,263.,climate.x-abs(p.y)*55.+detail*24.);
        land=mix(land,vec3(.52,.75,.9)*(.44+detail),ice);
        float fault=abs(altitude+.04*mist(uv*100.)-.49);
        lava=climate.w*climate.w*exp(-fault*93.);
        land=mix(land,vec3(1.,.94,.85),clouds*climate.z);
    }
    vec3 col=land*(.059+1.23*max(0.,l))+.012+lava*vec3(2.,.45,.03);
    if(strength>0. && !giant) {
        float cities=pow(field(uv*440.),14.)*ground*(1.-smoothstep(waterline,waterline+.14,altitude));
        col+=vec3(1.,.64,.21)*cities*1.75*(1.-smoothstep(-.4,.03,l));
    }
    col+=air*(.16+.42*max(0.,l))*pow(1.-z,3.)+air*rim*.76;
    gl_FragColor=vec4(col/(1.+max(col-.68,vec3(0.))*.75),1.);
}
)glsl";

} // namespace

void Application::prepare_sky() {
    if (!sf::Shader::isAvailable()) return;
    sf::Image image;
    image.create(256, 256);
    std::mt19937 random(137);
    std::mt19937 scatter(937);
    for (unsigned y = 0; y < 256; ++y) {
        for (unsigned x = 0; x < 256; ++x) {
            image.setPixel(x, y, {static_cast<sf::Uint8>(random() & 255),
                static_cast<sf::Uint8>(scatter() & 255), static_cast<sf::Uint8>(scatter() & 255)});
        }
    }
    sky_ready = noise_texture.loadFromImage(image) && sky_shader.loadFromMemory(sky_fragment, sf::Shader::Fragment);
    if (!sky_ready) return;
    noise_texture.setRepeated(true);
    noise_texture.setSmooth(true);
    sky_shader.setUniform("grain", noise_texture);
}

void Application::draw_sky_layer(SkyLayer layer, sf::Vector2f center, float radius, float seed,
                                 float strength, sf::Color tint, sf::Vector2f light) {
    if (!sky_ready || radius <= 0) return;
    const auto size = sf::Vector2f(window.getSize());
    const float extent = radius * (layer == SkyLayer::Star ? 3.8f : layer == SkyLayer::World ? 1.38f : 1.f);
    const auto left = std::max(0.f, center.x - extent);
    const auto top = std::max(0.f, center.y - extent);
    const auto right = std::min(size.x, center.x + extent);
    const auto bottom = std::min(size.y, center.y + extent);
    if (left >= right || top >= bottom) return;
    sky_shader.setUniform("layer", static_cast<int>(layer));
    sky_shader.setUniform("center", sf::Glsl::Vec2(center.x, size.y - center.y));
    sky_shader.setUniform("radius", radius);
    sky_shader.setUniform("seed", seed);
    sky_shader.setUniform("time", static_cast<float>(std::fmod(simulation_state.time(), 65536.)));
    sky_shader.setUniform("strength", strength);
    sky_shader.setUniform("light", sf::Glsl::Vec2(light.x, light.y));
    sky_shader.setUniform("tint", sf::Glsl::Vec3(tint.r / 255.f, tint.g / 255.f, tint.b / 255.f));
    sf::RectangleShape quad({right - left, bottom - top});
    quad.setPosition(left, top);
    sf::RenderStates states(&sky_shader);
    states.blendMode = layer == SkyLayer::World ? sf::BlendAlpha : sf::BlendAdd;
    window.draw(quad, states);
}

float Application::draw_globe(const sim::WorldSystem& system, const sim::CelestialRead& body) {
    auto center = world_to_screen(body.body.position);
    const auto star = body.type == sim::CelestialBodyType::Star;
    const auto moon = body.type == sim::CelestialBodyType::Satellite;
    const float physical = static_cast<float>(camera.zoom * body.radius);
    float size = std::max(physical, (star ? 7.f : moon ? 2.5f : 4.f) * ui_scale());
    const auto window_size = window.getSize();
    // На крупном плане наблюдателя виден горизонт планеты под орбитой.
    // Это фон за пределами плоской карты. Положение станций, меток и целей не меняется.
    if (sky_ready && observer_mode == ObserverMode::Sandbox && !strategic_map_visible() &&
        body.type == sim::CelestialBodyType::Planet && physical > window_size.y * .6f) {
        const auto offset = center - screen_center();
        const auto d = std::hypot(offset.x, offset.y);
        if (d > physical && d < 6.f * physical && d - physical > window_size.y * .9f) {
            const float altitude = d / physical - 1.f;
            const float k = std::clamp(((d - physical) / window_size.y - .9f) / 2.f, 0.f, 1.f);
            const float mix = k * k * (3.f - 2.f * k);
            const float horizon = window_size.y * (.128f + .065f * altitude * altitude);
            const float radius = window_size.y * 1.75f / (1.f + .36f * altitude);
            size = physical * (1.f - mix) + radius * mix;
            center = screen_center() + offset * ((1.f - mix) + (horizon + radius) / d * mix);
        }
    }
    const float margin = size * (star ? 3.8f : 1.38f) + 60;
    if (center.x < -margin || center.y < -margin || center.x > window_size.x + margin ||
        center.y > window_size.y + margin) return 0;
    auto tint = body_color(body.color);
    const auto& env = body.environment;
    if (star && tint == sf::Color::White) {
        // Цветовая шкала главной последовательности для процедурных звёзд.
        const auto mass = body.mass / 1.98847e30;
        const auto warm = std::clamp((1. - mass) / .4, 0., 1.);
        const auto cool = std::clamp((mass - 1.) / .6, 0., 1.);
        tint = {sf::Uint8(255 - 96 * cool), sf::Uint8(211 - 92 * warm),
                sf::Uint8(142 - 95 * warm + 113 * cool)};
    }
    if (!star && !moon && tint == sf::Color::White) {
        if (env.giant) tint = env.temperature_k < 135 ? sf::Color(84, 177, 225) : sf::Color(224, 161, 106);
        else if (env.volcanism > .5) tint = {87, 67, 63};
        else if (env.temperature_k < 235) tint = {159, 200, 219};
        else if (env.clouds > .75) tint = {224, 180, 122};
        else if (env.water < .2) tint = env.clouds < .17 ? sf::Color(145, 137, 130) : sf::Color(222, 129, 68);
        else if (env.water > .8) tint = {65, 142, 194};
        else tint = {135, 161, 94};
    }
    if (!sky_ready || size < 6.f) {
        sf::CircleShape disc(size, size < 9 ? 24 : 128);
        disc.setOrigin(size, size);
        disc.setFillColor(tint);
        disc.setPosition(center);
        window.draw(disc);
        return size;
    }
    sf::Vector2f light(-.8f, .6f);
    if (!star) {
        double flux = 0;
        for (const auto& source : system.celestial_bodies) {
            if (source.type != sim::CelestialBodyType::Star) continue;
            const auto v = source.body.position - body.body.position;
            if (v.length_squared() <= 0) continue;
            const auto weight = source.radius * source.radius / v.length_squared();
            if (weight > flux) {
                flux = weight;
                const auto direction = v.normalized();
                light = {static_cast<float>(direction.x), static_cast<float>(direction.y)};
            }
        }
    }
    if (!star) {
        sky_shader.setUniform("climate", sf::Glsl::Vec4(env.temperature_k, env.water, env.clouds, env.volcanism));
        sky_shader.setUniform("giant", env.giant);
    }
    const bool settled = !star && !moon && std::ranges::any_of(system.navigation_beacons, [&](const auto& beacon) {
        return beacon.parent_body_id == body.id && std::ranges::any_of(game.outposts(), [&](const auto& port) {
            return port.beacon == beacon.id;
        });
    });
    draw_sky_layer(star ? SkyLayer::Star : SkyLayer::World, center, size, body.id % 997 * .217f,
                   moon ? -1.f : settled ? 1.f : 0.f, tint, light);
    return size;
}

void Application::draw_light(sf::Vector2f center, float radius, sf::Color color) {
    sf::VertexArray fan(sf::TriangleFan);
    fan.append({center, color});
    color.a = 0;
    for (int i = 0; i <= 16; ++i) {
        const float angle = i * .39269908f;
        fan.append({center + radius * sf::Vector2f(std::cos(angle), std::sin(angle)), color});
    }
    window.draw(fan, sf::BlendAdd);
}
