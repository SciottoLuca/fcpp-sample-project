// Copyright © 2026 Giorgio Audrito. All Rights Reserved.

/**
 * @file collision_demo.cpp
 * @brief Interactive 3D OpenGL billiard demonstration of event-driven hard-sphere collisions (`simulated_collider`).
 *
 * Replicates Section 1 (Billiards) of Sigurgeirsson, Stuart & Wan (2001) in a 2D arena `[0, 240] x [0, 240]`
 * styled as a 16-ball billiard table (Cue ball 0, Solids 1-7, 8-Ball 8, Stripes 9-15).
 * Press `P` in the OpenGL window to start/resume from the initial pause.
 */

#include <array>
#include <cmath>

#include "lib/fcpp.hpp"


/**
 * @brief Namespace containing all the objects in the FCPP library.
 */
namespace fcpp {


//! @brief Dimensionality of the physical space (2D motion visualised in the 3D OpenGL window).
constexpr size_t dim = 2;

//! @brief Side length of the square arena `[0, arena_side] x [0, arena_side]`.
constexpr double arena_side = 240.0;

//! @brief Physical collision radius `r` of each billiard ball.
constexpr double sphere_radius = 6.0;

//! @brief Complete 16-ball billiard set: Cue ball (0), Solids (1-7), Black 8-ball (8), Stripes (9-15).
constexpr size_t num_spheres = 16;

//! @brief Radio communication range for `simulated_connector`.
constexpr size_t comm_range = 45;

//! @brief Subtle grid line color and ivory cue ball color.
constexpr packed_color SUBTLE_GRID = packed_rgba( 30, 110,  60);
constexpr packed_color CUE_IVORY   = packed_rgba(246, 243, 232);


/**
 * @brief Converts a physical sphere radius `r` into the exact `displayer` `size_tag` scale `d`.
 *
 * In `fcpp/src/lib/graphics/shapes.cpp` (`shapes::dome`), `shape::sphere` is normalised to unit volume
 * (`4/3 * pi * R_0^3 = 1`), so its unscaled mesh radius is `R_0 = cbrt(3 / (4 * pi)) ≈ 0.62035049`.
 * Setting `d = r * cbrt(4 * pi / 3)` makes the rendered 3D sphere radius match `r` exactly.
 */
inline double radius_to_display_size(double r) {
    constexpr double pi = 3.14159265358979323846;
    return r * std::cbrt(4.0 * pi / 3.0);
}


//! @brief Base WPA tournament color for billiard ball numbers 1-7 (reused for stripes 9-15).
inline color base_billiard_hue(device_t num) {
    switch (num) {
        case 1:  return color(packed_rgba(245, 200,  15)); // 1 / 9:  Yellow
        case 2:  return color(packed_rgba( 20,  88, 210)); // 2 / 10: Blue
        case 3:  return color(packed_rgba(220,  28,  34)); // 3 / 11: Red
        case 4:  return color(packed_rgba(112,  35, 165)); // 4 / 12: Purple
        case 5:  return color(packed_rgba(245, 112,  15)); // 5 / 13: Orange
        case 6:  return color(packed_rgba( 16, 155,  72)); // 6 / 14: Green
        default: return color(packed_rgba(138,  26,  36)); // 7 / 15: Maroon / Burgundy
    }
}


//! @brief Primary (equatorial band) color of billiard ball `uid` (`0` = Cue, `1-7` = Solids, `8` = Black, `9-15` = Stripes).
inline color sphere_color(device_t uid) {
    device_t b = uid % 16;
    if (b == 0) return color(CUE_IVORY);                    // 0: Cue ball (Ivory White)
    if (b == 8) return color(packed_rgba( 22,  22,  26));   // 8: 8-Ball (Black)
    if (b <= 7) return base_billiard_hue(b);                // 1-7: Solids
    return base_billiard_hue(b - 8);                        // 9-15: Colored stripe band
}


//! @brief Secondary (polar cap) color: matches primary for Solids (0-8), Ivory White for Stripes (9-15).
inline color sphere_cap_color(device_t uid) {
    device_t b = uid % 16;
    if (b >= 9) return color(CUE_IVORY);                    // 9-15: White caps for striped balls
    return sphere_color(b);                                 // 0-8: Solid color across whole ball
}


//! @brief Non-overlapping initial positions for the 16 billiard balls (all pairwise distances >= 38 > 2 * r = 12).
inline vec<dim> initial_position(size_t idx) {
    static std::array<vec<dim>, num_spheres> const pos = {{
        make_vec( 65.0, 120.0), // 0 (Cue):    Central head-on left -> hits 8-ball at (175, 120)
        make_vec( 26.0,  26.0), // 1 (Yellow): Bottom-left corner
        make_vec( 70.0, 178.0), // 2 (Blue):   Upper oblique left -> hits 3-ball (Red)
        make_vec(150.0, 170.0), // 3 (Red):    Upper oblique right
        make_vec( 60.0,  58.0), // 4 (Purple): Lower 3-body B -> aimed at 5, intercepted by 6
        make_vec(180.0,  58.0), // 5 (Orange): Lower 3-body C -> stationary target (`check` showcase)
        make_vec(110.0,  22.0), // 6 (Green):  Lower 3-body A -> intercepts 4 from below
        make_vec(214.0,  26.0), // 7 (Maroon): Bottom-right corner
        make_vec(175.0, 120.0), // 8 (Black):  Central head-on right -> hits Cue ball (0)
        make_vec( 26.0, 214.0), // 9 (Yellow Stripe)
        make_vec(214.0, 214.0), // 10 (Blue Stripe)
        make_vec( 26.0,  90.0), // 11 (Red Stripe)
        make_vec( 26.0, 150.0), // 12 (Purple Stripe)
        make_vec(214.0,  90.0), // 13 (Orange Stripe)
        make_vec(214.0, 150.0), // 14 (Green Stripe)
        make_vec(120.0, 216.0)  // 15 (Maroon Stripe)
    }};
    return pos[idx % num_spheres];
}


//! @brief Initial velocity vectors assigned once at node creation (`t = 0`).
inline vec<dim> initial_velocity(size_t idx) {
    static std::array<vec<dim>, num_spheres> const vel = {{
        make_vec( +55.0,   0.0), // 0 (Cue)   -> right (head-on with 8-ball)
        make_vec( +36.0, +44.0), // 1 (Yellow)
        make_vec( +50.0,   0.0), // 2 (Blue)  -> right (oblique with 3-ball)
        make_vec( -30.0,   0.0), // 3 (Red)   -> left  (oblique with 2-ball)
        make_vec( +42.0,   0.0), // 4 (Purple)-> right (aimed at stationary 5, intercepted by 6)
        make_vec(   0.0,   0.0), // 5 (Orange)-> stationary target
        make_vec(   0.0, +38.0), // 6 (Green) -> up    (intercepts 4)
        make_vec( -40.0, +35.0), // 7 (Maroon)
        make_vec( -55.0,   0.0), // 8 (Black) -> left  (head-on with Cue ball 0)
        make_vec( +42.0, -34.0), // 9
        make_vec( -38.0, -42.0), // 10
        make_vec( +45.0, +18.0), // 11
        make_vec( +38.0, -22.0), // 12
        make_vec( -44.0, +20.0), // 13
        make_vec( -36.0, -25.0), // 14
        make_vec( +15.0, -46.0)  // 15
    }};
    return vel[idx % num_spheres];
}


//! @brief Spawner distribution assigning deterministic non-overlapping initial positions.
struct init_pos_d {
    size_t m_idx = 0;
    init_pos_d() = default;
    template <typename G, typename T>
    init_pos_d(G&&, T const&) : m_idx(0) {}

    template <typename G, typename T>
    vec<dim> operator()(G&&, T const&) {
        return initial_position(m_idx++);
    }
};


//! @brief Spawner distribution assigning initial velocities once at node creation.
struct init_vel_d {
    size_t m_idx = 0;
    init_vel_d() = default;
    template <typename G, typename T>
    init_vel_d(G&&, T const&) : m_idx(0) {}

    template <typename G, typename T>
    vec<dim> operator()(G&&, T const&) {
        return initial_velocity(m_idx++);
    }
};


namespace component {
    //! @brief Interactive simulator stack integrating `simulated_collider` between `displayer` and `simulated_connector`.
    DECLARE_COMBINE(
        collision_simulator,
        displayer,
        simulated_collider,
        simulated_connector,
        simulated_positioner,
        timer,
        storage,
        spawner,
        identifier,
        randomizer,
        calculus,
        base
    );
}


//! @brief Namespace containing aggregate coordination logic.
namespace coordination {

namespace tags {
    //! @brief Primary (band) color of the billiard ball.
    struct node_color {};
    //! @brief Secondary (polar cap) color of the billiard ball (ivory white for striped balls 9-15).
    struct node_cap_color {};
    //! @brief Visual scale of the node in the 3D display.
    struct node_size {};
    //! @brief 3D mesh shape of the node.
    struct node_shape {};
    //! @brief Counter of physical ball-ball collisions experienced by the node.
    struct bounces {};
}

//! @brief Aggregate program: preserves collider velocities and reflects balls elastically only at the 4 cushions.
MAIN() {
    node.storage(tags::node_shape{})     = shape::sphere;
    node.storage(tags::node_size{})      = radius_to_display_size(node.radius());
    node.storage(tags::node_color{})     = sphere_color(node.uid);
    node.storage(tags::node_cap_color{}) = sphere_cap_color(node.uid);
    node.storage(tags::bounces{})        = node.collision_count();

    // Elastic reflection on the 4 cushions of [0, arena_side]^2 (triggered ONLY when touching/past cushion moving outward)
    double const r = node.radius();
    vec<dim>& pos  = node.position();
    vec<dim>& vel  = node.velocity();
    if (pos[0] <= r and vel[0] < 0) {
        pos[0] = r;
        vel[0] = -vel[0];
    } else if (pos[0] >= arena_side - r and vel[0] > 0) {
        pos[0] = arena_side - r;
        vel[0] = -vel[0];
    }
    if (pos[1] <= r and vel[1] < 0) {
        pos[1] = r;
        vel[1] = -vel[1];
    } else if (pos[1] >= arena_side - r and vel[1] > 0) {
        pos[1] = arena_side - r;
        vel[1] = -vel[1];
    }
}

//! @brief Export list for `MAIN()`.
FUN_EXPORT main_t = common::export_list<>;

} // namespace coordination


//! @brief Namespace for simulator configuration options.
namespace option {

using namespace component::tags;
using namespace coordination::tags;

//! @brief Frequent lightweight rounds (every 0.04 s) for responsive cushion reflections.
using round_s = sequence::periodic_n<100, 0, 4>;

//! @brief Spawn all 16 billiard balls (`uid` 0..15) at `t = 0`.
using spawn_s = sequence::multiple_n<num_spheres, 0>;

//! @brief Physical radius distribution (`sphere_radius = 6.0`).
using radius_d = distribution::constant_n<double, 6>;

//! @brief Node storage layout.
using store_t = tuple_store<
    node_color,     color,
    node_cap_color, color,
    node_size,      double,
    node_shape,     shape,
    bounces,        size_t
>;

//! @brief Complete compile-time options for `collision_simulator`.
DECLARE_OPTIONS(list,
    parallel<false>,
    synchronised<false>,
    program<coordination::main>,
    exports<coordination::main_t>,
    round_schedule<round_s>,
    spawn_schedule<spawn_s>,
    store_t,
    init<
        x,      init_pos_d,
        v,      init_vel_d,
        radius, radius_d
    >,
    dimension<dim>,
    connector<connect::fixed<comm_range, 1, dim>>,
    area<-20, -20, 260, 260>,
    shape_tag<node_shape>,
    size_tag<node_size>,
    color_tag<node_color, node_cap_color>,
    color_theme<WHITE, SUBTLE_GRID, CYAN>
);

} // namespace option


} // namespace fcpp


int main() {
    using namespace fcpp;
    using net_t = component::collision_simulator<option::list>::net;
    auto init_v = common::make_tagged_tuple<
        component::tags::name,
        component::tags::area_min,
        component::tags::area_max,
        component::tags::texture,
        component::tags::restitution
    >(
        "Collision Demo (Sigurgeirsson)",
        make_vec(-20.0, -20.0),
        make_vec(arena_side + 20.0, arena_side + 20.0),
        "billiard_table.jpg",
        1.0
    );
    net_t network{init_v};
    network.run();
    return 0;
}
