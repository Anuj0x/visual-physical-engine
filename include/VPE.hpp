/**
* The Vienna Physics Engine - Modernized
*
* (c) bei Helmut Hlavacs, University of Vienna, 2022
* Modernized and enhanced by AI Assistant, 2024
*
* A modern, efficient rigid body physics engine for educational and game development purposes.
* Features advanced C++20 techniques, improved performance, and enhanced maintainability.
*/

#pragma once

#include <algorithm>
#include <vector>
#include <array>
#include <span>
#include <ranges>
#include <string>
#include <string_view>
#include <iostream>
#include <cmath>
#include <cstdlib>
#include <random>
#include <chrono>
#include <set>
#include <unordered_set>
#include <unordered_map>
#include <map>
#include <functional>
#include <memory>
#include <optional>
#include <variant>
#include <type_traits>
#include <concepts>
#include <numbers>

// GLM for mathematics - consider upgrading to GLM 1.0+ with better C++20 support
#define GLM_ENABLE_EXPERIMENTAL
#define GLM_FORCE_EXPLICIT_CTOR
#include "glm/glm.hpp"
#include "glm/gtx/matrix_operation.hpp"
#include "glm/gtc/quaternion.hpp"
#include "glm/gtx/quaternion.hpp"
#include "glm/gtx/matrix_cross_product.hpp"

// Configuration macros
#define VPE_SINGLE_ACCURACY
//#define VPE_DOUBLE_ACCURACY

#ifdef VPE_DOUBLE_ACCURACY
using real = double;
using glmvec2 = glm::dvec2;
using glmvec3 = glm::dvec3;
using glmmat2 = glm::dmat2;
using glmmat3 = glm::dmat3;
using glmmat4 = glm::dmat4;
using glmquat = glm::dquat;
constexpr real c_eps = 1.0e-12;
const real pi = std::numbers::pi_v<real>;
const real pi2 = 2.0 * pi;
#else
#ifdef VPE_SINGLE_ACCURACY
using real = float;
using glmvec2 = glm::vec2;
using glmvec3 = glm::vec3;
using glmmat2 = glm::mat2;
using glmmat3 = glm::mat3;
using glmmat4 = glm::mat4;
using glmquat = glm::quat;
constexpr real c_eps = 1.0e-8f;
const real pi = std::numbers::pi_v<real>;
const real pi2 = 2.0f * pi;
#else
#error Must choose accuracy!
#endif
#endif

// Utility literals
constexpr real operator""_real(long double val) noexcept { return static_cast<real>(val); }

//-------------------------------------------------------------------------------------------------------------
// Forward declarations and type aliases

namespace vpe {

// Concepts for better type safety
template<typename T>
concept Arithmetic = std::is_arithmetic_v<T>;

template<typename T>
concept FloatingPoint = std::is_floating_point_v<T>;

template<typename T>
concept Vector3 = std::is_same_v<T, glmvec3>;

template<typename T>
concept Matrix3 = std::is_same_v<T, glmmat3>;

template<typename T>
concept Matrix4 = std::is_same_v<T, glmmat4>;

// Type aliases
using intpair_t = std::pair<int32_t, int32_t>;
using voidppair_t = std::pair<void*, void*>;
using SignedEdge = std::pair<size_t, real>;

// Hash functions
template <typename T>
inline void hash_combine(std::size_t& seed, const T& v) noexcept {
    seed ^= std::hash<T>()(v) + 0x9e3779b9 + (seed << 6) + (seed >> 2);
}

} // namespace vpe

//-------------------------------------------------------------------------------------------------------------
// Hash specializations

namespace std {

// Enhanced hash for intpair_t
template <>
struct hash<intpair_t> {
    std::size_t operator()(const intpair_t& p) const noexcept {
        size_t seed = std::hash<int32_t>()(p.first);
        hash_combine(seed, p.second);
        return seed;
    }
};

// Enhanced hash for voidppair_t
template <>
struct hash<voidppair_t> {
    std::size_t operator()(const voidppair_t& p) const noexcept {
        size_t seed = std::hash<void*>()(std::min(p.first, p.second));
        hash_combine(seed, std::max(p.first, p.second));
        return seed;
    }
};

// Enhanced hash for glmvec2
template <>
struct hash<glmvec2> {
    std::size_t operator()(const glmvec2& p) const noexcept {
        size_t seed = std::hash<real>()(p.x);
        hash_combine(seed, p.y);
        return seed;
    }
};

// Custom less for glmvec2
template<>
struct less<glmvec2> {
    bool operator()(const glmvec2& l, const glmvec2& r) const noexcept {
        return std::hash<glmvec2>()(l) < std::hash<glmvec2>()(r);
    }
};

// Enhanced ostream operators for better debugging
inline std::ostream& operator<<(std::ostream& os, const glmvec3& v) noexcept {
    os << "(" << v.x << "," << v.y << "," << v.z << ")";
    return os;
}

inline std::ostream& operator<<(std::ostream& os, const glmvec2& v) noexcept {
    os << "(" << v.x << "," << v.y << ")";
    return os;
}

inline std::ostream& operator<<(std::ostream& os, const glmquat& q) noexcept {
    os << "(" << q.x << "," << q.y << "," << q.z << "," << q.w << ")";
    return os;
}

inline std::ostream& operator<<(std::ostream& os, const glmmat3& m) noexcept {
    os << "(" << m[0][0] << "," << m[0][1] << "," << m[0][2] << ")\n";
    os << "(" << m[1][0] << "," << m[1][1] << "," << m[1][2] << ")\n";
    os << "(" << m[2][0] << "," << m[2][1] << "," << m[2][2] << ")\n";
    return os;
}

inline std::ostream& operator<<(std::ostream& os, const glmmat4& m) noexcept {
    os << "(" << m[0][0] << "," << m[0][1] << "," << m[0][2] << "," << m[0][3] << ")\n";
    os << "(" << m[1][0] << "," << m[1][1] << "," << m[1][2] << "," << m[1][3] << ")\n";
    os << "(" << m[2][0] << "," << m[2][1] << "," << m[2][2] << "," << m[2][3] << ")\n";
    os << "(" << m[3][0] << "," << m[3][1] << "," << m[3][2] << "," << m[3][3] << ")\n";
    return os;
}

inline std::string to_string(const glmvec3 v) noexcept {
    return std::to_string(v.x) + ", " + std::to_string(v.y) + ", " + std::to_string(v.z);
}

} // namespace std

//-------------------------------------------------------------------------------------------------------------
// Coordinate system handling

namespace vpe {

#ifndef GLM_FORCE_LEFT_HANDED
inline constexpr glmmat3 C = glmmat3{{1,0,0},{0,0,1},{0,1,0}};
#else
inline constexpr glmmat3 C = glmmat3{1.0f};
#endif

inline constexpr glmmat3 CTrans = glm::transpose(C);

// Coordinate transformation functions
static constexpr glmvec3 toPhysics(glmvec3 vec) noexcept { return C * vec; }
static constexpr glmmat3 toPhysics(glmmat3 mat) noexcept { return CTrans * mat * C; }
static constexpr glmmat4 toPhysics(glmmat4 mat) noexcept { return glmmat4{CTrans} * mat * glmmat4{C}; }
static constexpr glmvec3 fromPhysics(glmvec3 vec) noexcept { return CTrans * vec; }
static constexpr glmmat3 fromPhysics(glmmat3 mat) noexcept { return C * mat * CTrans; }
static constexpr glmmat4 fromPhysics(glmmat4 mat) noexcept { return glmmat4{C} * mat * glmmat4{CTrans}; }

// Utility functions
template<Vector3 Vec>
constexpr Vec safe_normalize(Vec v) noexcept {
    const real len = glm::length(v);
    return len > c_eps ? v / len : Vec{0};
}

template<Vector3 Vec>
constexpr real safe_length(Vec v) noexcept {
    return glm::length(v);
}

// Matrix cross product utility
inline glmmat3 matrixCross3(const glmvec3& v) noexcept {
    return glmmat3{
        0, -v.z, v.y,
        v.z, 0, -v.x,
        -v.y, v.x, 0
    };
}

} // namespace vpe

//-------------------------------------------------------------------------------------------------------------
// Core physics structures and classes

namespace vpe {

// Forward declarations
class VPEWorld;
struct Body;
struct Contact;
struct Force;

// Callback type definitions
using callback_move = std::function<void(double, std::shared_ptr<Body>)>;
using callback_erase = std::function<void(std::shared_ptr<Body>)>;
using callback_collide = std::function<void(std::shared_ptr<Body>, std::shared_ptr<Body>)>;

//-------------------------------------------------------------------------------------------------------------
// Geometric primitives

/// <summary>
/// Represents a vertex in a polytope with its geometric properties.
/// </summary>
struct Vertex {
    uint32_t id;                    // Unique identifier
    glmvec3 positionL;              // Position in local space
    std::vector<size_t> face_indices;  // Indices of faces containing this vertex
    std::vector<size_t> edge_indices;  // Indices of edges containing this vertex

    Vertex(uint32_t id, glmvec3 pos) noexcept : id{id}, positionL{pos} {}
};

/// <summary>
/// Represents an edge connecting two vertices.
/// </summary>
struct Edge {
    uint32_t id;                    // Unique identifier
    size_t first_vertex_idx;        // Index of first vertex
    size_t second_vertex_idx;       // Index of second vertex
    glmvec3 edge_vectorL;           // Edge vector in local space
    std::vector<size_t> face_indices;  // Indices of faces containing this edge

    Edge(uint32_t id, size_t v1, size_t v2, glmvec3 vec) noexcept
        : id{id}, first_vertex_idx{v1}, second_vertex_idx{v2}, edge_vectorL{vec} {}
};

/// <summary>
/// Signed edge representation for polytope construction.
/// </summary>
struct signed_edge_t {
    uint32_t edge_idx;
    real factor{1.0_real};
};

/// <summary>
/// Represents a face of a polytope.
/// </summary>
struct Face {
    uint32_t id;                           // Unique identifier
    std::vector<size_t> vertex_indices;    // Indices of vertices in correct winding order
    std::vector<glmvec2> vertex_coords_2D_T; // 2D coordinates in tangent space
    std::vector<SignedEdge> edge_ptrs;     // Edges with orientation factors
    glmvec3 normalL;                       // Normal vector in local space
    glmmat4 LtoT;                          // Local to tangent space transform
    glmmat4 TtoL;                          // Tangent to local space transform

    Face(uint32_t id) noexcept : id{id} {}
};

//-------------------------------------------------------------------------------------------------------------
// Force representation

/// <summary>
/// Represents forces and torques that can act on a rigid body.
/// </summary>
struct Force {
    glmvec3 accelW{0, 0, 0};        // Acceleration in world space
    glmvec3 positionL{0, 0, 0};     // Position in local space
    glmvec3 forceL{0, 0, 0};        // Force vector in local space
    glmvec3 forceW{0, 0, 0};        // Force vector in world space

    Force() noexcept = default;
    Force(glmvec3 accel, glmvec3 pos, glmvec3 force_local, glmvec3 force_world) noexcept
        : accelW{accel}, positionL{pos}, forceL{force_local}, forceW{force_world} {}
};

//-------------------------------------------------------------------------------------------------------------
// Polytope representation

/// <summary>
/// Base class for collision shapes.
/// </summary>
struct Collider {
    virtual ~Collider() = default;
};

/// <summary>
/// A convex polyhedron defined by vertices, edges, and faces.
/// </summary>
struct Polytope : public Collider {
    std::vector<Vertex> vertices;           // Vertices in local space
    std::vector<Edge> edges;                // Edges of the polytope
    std::vector<Face> faces;                // Faces of the polytope
    real bounding_sphere_radius{1.0_real}; // Bounding sphere radius

    // Inertia tensor calculation function
    using inertia_tensor_fn = std::function<glmmat3(real, glmvec3&)>;

    inertia_tensor_fn inertiaTensor;        // Function to compute inertia tensor

    /// <summary>
    /// Construct a polytope from vertices and topology.
    /// </summary>
    Polytope(std::vector<glmvec3> vertex_positions,
             std::vector<std::pair<uint32_t, uint32_t>> edge_indices,
             std::vector<std::vector<signed_edge_t>> face_edge_indices,
             inertia_tensor_fn inertia_fn);

    // Rule of zero - compiler generates default constructors/destructors
};

//-------------------------------------------------------------------------------------------------------------
// Rigid body implementation

/// <summary>
/// Represents a rigid body in the physics simulation.
/// </summary>
struct Body {
private:
    VPEWorld* physics_world;        // Reference to physics world

public:
    // Identity and ownership
    std::string name;               // Body name for debugging
    void* owner{nullptr};           // Owner pointer for callbacks

    // Geometric properties
    Polytope* polytope{nullptr};    // Collision shape
    glmvec3 scale{1, 1, 1};         // Scale in local space

    // Dynamic state
    glmvec3 positionW{0, 0, 0};     // Position in world space
    glmquat orientationLW{1, 0, 0, 0}; // Orientation quaternion (Local to World)
    glmvec3 linear_velocityW{0, 0, 0};  // Linear velocity in world space
    glmvec3 angular_velocityW{0, 0, 0}; // Angular velocity in world space

    // Callbacks
    callback_move on_move{nullptr};
    callback_erase on_erase{nullptr};

    // Physical properties
    real mass_inv{0};               // Inverse mass (0 = infinite mass)
    real restitution{0.2_real};     // Coefficient of restitution (bounciness)
    real friction{1.0_real};        // Coefficient of friction

    // Internal state
    uint64_t loop_last_active{0};   // Last active simulation loop

    // Forces applied to this body
    std::unordered_map<uint64_t, Force> forces;

    // Computed properties (updated by physics world)
    glmmat3 inertiaL{1};            // Inertia tensor in local space
    glmmat3 inertia_invL{1};        // Inverse inertia tensor in local space

    // Computed transformation matrices
    glmmat4 model{glmmat4{1}};      // Model matrix (Local to World)
    glmmat4 model_inv{glmmat4{1}};  // Inverse model matrix
    glmmat3 model_it;               // Inverse transpose for normals
    glmmat3 inertiaW{glmmat4{1}};   // Inertia tensor in world space
    glmmat3 inertia_invW{glmmat4{1}}; // Inverse inertia tensor in world space

    // Broadphase grid coordinates
    int32_t grid_x{0};
    int32_t grid_z{0};

    // Position stabilization
    glmvec3 pbias{0, 0, 0};         // Position bias for stabilization
    uint32_t num_resting{0};        // Number of resting contact points
    real damping{0};                // Velocity damping

    /// <summary>
    /// Constructor for physics world use.
    /// </summary>
    Body(VPEWorld* world) noexcept;

    /// <summary>
    /// Full constructor with all parameters.
    /// </summary>
    Body(VPEWorld* world, std::string body_name, void* body_owner, Polytope* shape,
         glmvec3 body_scale, glmvec3 body_position, glmquat body_orientation,
         glmvec3 linear_vel, glmvec3 angular_vel, real inv_mass,
         real body_restitution, real body_friction);

    /// <summary>
    /// Apply a force to the body.
    /// </summary>
    template<typename F>
    void setForce(uint64_t id, F&& force) {
        forces[id] = std::forward<F>(force);
    }

    /// <summary>
    /// Remove a force from the body.
    /// </summary>
    void removeForce(uint64_t id) {
        forces.erase(id);
    }

    /// <summary>
    /// Compute total velocity at a point.
    /// </summary>
    glmvec3 totalVelocityW(glmvec3 positionW) const noexcept;

    /// <summary>
    /// Get bounding sphere radius.
    /// </summary>
    real boundingSphereRadius() const noexcept;

    /// <summary>
    /// Get mass of the body.
    /// </summary>
    real mass() const noexcept;

    /// <summary>
    /// Compute inertia tensor in local space.
    /// </summary>
    void inertiaTensorL();

    /// <summary>
    /// Compute model matrices.
    /// </summary>
    static glmmat4 computeModel(const glmvec3& pos, const glmquat& orient, const glmvec3& scale) noexcept;

    /// <summary>
    /// Update all transformation matrices.
    /// </summary>
    void updateMatrices();

    /// <summary>
    /// Get supporting vertex in a direction.
    /// </summary>
    const Vertex* support(const glmvec3 dirL) const noexcept;

    /// <summary>
    /// Euler integration step for position.
    /// </summary>
    bool stepPosition(double dt, glmvec3& pos, glmquat& quat, bool use_pbias = true);

    /// <summary>
    /// Euler integration step for velocity.
    /// </summary>
    void stepVelocity(double dt);
};

//-------------------------------------------------------------------------------------------------------------
// Contact and collision structures

/// <summary>
/// Information about a contact between two bodies.
/// </summary>
struct Contact {
    /// <summary>
    /// Generalized body pointer with transforms.
    /// </summary>
    struct BodyPtr {
        std::shared_ptr<Body> body;
        glmmat4 to_other;
        glmmat3 to_other_it;
    };

    /// <summary>
    /// Information about a single contact point.
    /// </summary>
    struct ContactPoint {
        enum class Type : uint8_t {
            none,
            colliding,
            resting,
            separating
        };

        glmvec3 positionW{0};
        Type type{Type::none};
        real restitution;
        real friction;
        glmvec3 r0W;        // Position relative to body 0 center
        glmvec3 r1W;        // Position relative to body 1 center
        glmmat3 K;          // Mass matrix
        glmmat3 K_inv;      // Inverse mass matrix
        real vbias{0};      // Velocity bias for resting contacts
        real f{0};          // Accumulated normal force
        glmvec2 t{0};       // Accumulated tangent forces
    };

    uint64_t last_loop{std::numeric_limits<uint64_t>::max()};
    BodyPtr body_ref;
    BodyPtr body_inc;
    uint32_t num_resting{0};
    bool active{true};
    glmvec3 separating_axisW{0};

    glmvec3 normalW{0};
    std::array<glmvec3, 2> tangentW;

    std::vector<ContactPoint> contact_points;
    std::vector<ContactPoint> old_contact_points;

    Contact() noexcept = default;
};

//-------------------------------------------------------------------------------------------------------------
// SAT query results

/// <summary>
/// Result of a SAT query.
/// </summary>
struct SatQuery {
    real separation;
    size_t vertA_idx;
    size_t vertB_idx;
};

/// <summary>
/// Result of an edge-edge query.
/// </summary>
struct EdgeQuery {
    real separation;
    size_t edge_ref_idx;
    size_t edge_inc_idx;
    glmvec3 normalL;
};

/// <summary>
/// Result of a face-vertex query.
/// </summary>
struct FaceQuery {
    real separation;
    size_t face_ref_idx;
    size_t vertex_inc_idx;
};

//-------------------------------------------------------------------------------------------------------------
// Constraint system base classes

/// <summary>
/// Base class for all constraints.
/// </summary>
class Constraint {
protected:
    static constexpr real epsilon = 1e-6_real;
    std::shared_ptr<Body> body1;
    std::shared_ptr<Body> body2;

    // Pre-computed factors for infinite mass handling
    real body1_factor;
    real body2_factor;

public:
    Constraint(std::shared_ptr<Body> b1, std::shared_ptr<Body> b2) noexcept;
    virtual ~Constraint() = default;

    /// <summary>
    /// Set up constraint for current timestep.
    /// </summary>
    virtual void setUp(real dt) = 0;

    /// <summary>
    /// Solve velocity constraint.
    /// </summary>
    virtual void solveVelocity() = 0;

    /// <summary>
    /// Check if constraint involves a specific body.
    /// </summary>
    bool containsBody(std::shared_ptr<Body> body) const noexcept {
        return body == body1 || body == body2;
    }
};

//-------------------------------------------------------------------------------------------------------------
// Main physics world class

/// <summary>
/// The main physics simulation world.
/// Manages rigid bodies, collisions, and constraints.
/// </summary>
class VPEWorld {
public:
    // Constants
    static constexpr real c_gravity = -9.81_real;
    static constexpr real c_small = 0.01_real;
    static constexpr real c_very_small = c_small / 50.0_real;

    // Simulation parameters
    real collision_margin_factor = 1.001_real;
    real collision_margin = 0.005_real;
    real sep_velocity = 0.01_real;
    real bias = 0.2_real;
    real slop = 0.001_real;
    real resting_factor = 3.0_real;
    double sim_frequency = 60.0;
    double sim_delta_time = 1.0 / sim_frequency;
    int solver = 0;
    int clamp_position = 1;
    int use_vbias = 1;
    int align_position_bias = 1;
    real pbias_factor = 0.3_real;
    int use_warmstart = 1;
    int use_warmstart_single = 0;
    int loops = 30;
    bool deactivate = true;
    real num_active{0};
    real damping_incr = 10.0_real;
    real restitution = 0.2_real;
    real friction = 1.0_real;
    real fps = 0.0_real;

    // Simulation state
    enum class SimulationMode {
        REALTIME,
        DEBUG
    };
    SimulationMode mode{SimulationMode::REALTIME};

    bool run = true;
    uint64_t loop{0};
    double current_time{0};
    double last_time{0};
    double last_slot{0};
    double next_slot{sim_delta_time};

    // Built-in shapes
    inline static Polytope g_cube{
        // Cube vertices
        {{ -0.5_real,-0.5_real,-0.5_real }, { -0.5_real,-0.5_real,0.5_real },
         { -0.5_real,0.5_real,0.5_real }, { -0.5_real,0.5_real,-0.5_real },
         { 0.5_real,-0.5_real,0.5_real }, { 0.5_real,-0.5_real,-0.5_real },
         { 0.5_real,0.5_real,-0.5_real }, { 0.5_real,0.5_real,0.5_real }},
        // Edges
        {{0,1}, {1,2}, {2,3}, {3,0}, {4,5}, {5,6}, {6,7}, {7,4}, {5,0}, {1,4}, {3,6}, {7,2}},
        // Faces
        {{{0, 1}, {1, 1}, {2, 1}, {3, 1}}, {{4, 1}, {5, 1}, {6, 1}, {7, 1}},
         {{0,-1}, {8,-1}, {4,-1}, {9,-1}}, {{2,-1}, {11,-1}, {6,-1}, {10,-1}},
         {{3,-1}, {10, 1}, {5,-1}, {8, 1}}, {{1,-1}, {9, 1}, {7,-1}, {11, 1}}},
        // Inertia tensor function
        [](real mass, glmvec3& s) -> glmmat3 {
            return mass * glmmat3{{s.y * s.y + s.z * s.z, 0, 0},
                                  {0, s.x * s.x + s.z * s.z, 0},
                                  {0, 0, s.x * s.x + s.y * s.y}} / 12.0_real;
        }
    };

private:
    // Data structures
    template<typename Key, typename Value>
    class MapWrapper {
        std::vector<std::pair<Key, Value>> data;

    public:
        MapWrapper() = default;

        typename std::vector<std::pair<Key, Value>>::iterator insert(const std::pair<Key, Value>& pair) {
            return data.insert(data.end(), pair);
        }

        typename std::vector<std::pair<Key, Value>>::iterator insert(std::pair<Key, Value>&& pair) {
            return data.insert(data.end(), std::move(pair));
        }

        size_t erase(const Key& key) {
            return std::erase_if(data, [&key](const auto& element) {
                return element.first == key;
            });
        }

        typename std::vector<std::pair<Key, Value>>::iterator find(const Key& key) const {
            return std::find_if(data.begin(), data.end(), [&key](const auto& pair) {
                return pair.first == key;
            });
        }

        Value& operator[](const Key& key) const {
            auto it = find(key);
            if (it != data.end()) {
                return it->second;
            }
            throw std::out_of_range("Key not found in MapWrapper");
        }

        Value& at(const Key& key) const {
            return (*this)[key];
        }

        void clear() { data.clear(); }

        auto begin() { return data.begin(); }
        auto end() { return data.end(); }
        auto begin() const { return data.begin(); }
        auto end() const { return data.end(); }

        size_t size() const { return data.size(); }
        void reserve(size_t size) { data.reserve(size); }

        auto& get_vector() const { return data; }
    };

    using body_map = MapWrapper<void*, std::shared_ptr<Body>>;
    body_map bodies;
    uint64_t body_id{0};

    // Broadphase grid
    real width{3}; // Grid cell width
    std::unordered_map<intpair_t, body_map> grid;

    // Ground body
    std::shared_ptr<Body> ground = std::make_shared<Body>(
        Body{this, "Ground", nullptr, &g_cube, {1000, 1000, 1000}, {0, -500.0_real, 0}}
    );
    body_map global_cell{{nullptr, ground}};

    // Contacts and constraints
    std::unordered_map<voidppair_t, Contact> contacts;
    std::unordered_map<void*, callback_collide> colliders;
    std::vector<std::shared_ptr<Constraint>> constraints;

    // Working body for debugging
    std::shared_ptr<Body> working_body;

public:
    VPEWorld();
    virtual ~VPEWorld() = default;

    /// <summary>
    /// Pick a body for debugging.
    /// </summary>
    std::shared_ptr<Body> pickBody(const glmvec3& pos, const glmvec3& dir);

    /// <summary>
    /// Add a body to the simulation.
    /// </summary>
    void addBody(std::shared_ptr<Body> body);

    /// <summary>
    /// Get a body by owner pointer.
    /// </summary>
    std::shared_ptr<Body> getBody(void* owner) const;

    /// <summary>
    /// Remove all bodies.
    /// </summary>
    void clear();

    /// <summary>
    /// Remove a specific body.
    /// </summary>
    void eraseBody(std::shared_ptr<Body> body);
    void eraseBody(void* owner);

    /// <summary>
    /// Add collision callback.
    /// </summary>
    void addCollider(std::shared_ptr<Body> body, callback_collide collider);
    void eraseCollider(std::shared_ptr<Body> body);
    void clearColliders();

    /// <summary>
    /// Add a constraint.
    /// </summary>
    void addConstraint(std::shared_ptr<Constraint> constraint);
    void removeConstraint(std::shared_ptr<Constraint> constraint);

    /// <summary>
    /// Main simulation step.
    /// </summary>
    void tick(double dt);

private:
    // Broadphase methods
    void broadPhase();
    void makeBodyPairs(const body_map& cell, const body_map& neigh);

    // Narrowphase methods
    void narrowPhase();
    void moveBodyInGrid(std::shared_ptr<Body> body);
    void addGrid(std::shared_ptr<Body> body);

    // Collision detection
    bool SAT(Contact& contact);
    SatQuery sat_query(Contact& contact, const glmvec3& nR);
    FaceQuery queryFaceDirections(Contact& contact);
    EdgeQuery queryEdgeDirections(Contact& contact);
    bool warmStartContact(Contact& contact);
    void warmStart();
    bool groundTest(Contact& contact);

    // Contact handling
    void addContactPoint(Contact& contact, const glmvec3& positionW,
                        const glmvec3& normalW, real penetration);
    void positionBias(real query_separation, real face_separation,
                     const glmvec3& normalL, Contact& contact);
    void addPositionBias(glmvec3& current_bias, const glmvec3& new_bias);

    // Constraint solving
    void setupConstraints(double dt);
    void calculateImpulses(uint64_t loops, double max_time);
    uint64_t calculateContactPointImpules(Contact& contact);

    // Contact manifold generation
    void createFaceContact(Contact& contact, FaceQuery& fq);
    void createEdgeContact(Contact& contact, EdgeQuery& eq);
    real clipFaceFace(Contact& contact, Face* face_ref, Face* face_inc);
};

} // namespace vpe

//-------------------------------------------------------------------------------------------------------------
// Implementation details

// Include implementation files
#include "VPE_impl.hpp"

//-------------------------------------------------------------------------------------------------------------
// Constraint implementations

#include "VPE_constraints.hpp"

//-------------------------------------------------------------------------------------------------------------
// Cloth simulation (optional)

#include "VPE_cloth.hpp"

//-------------------------------------------------------------------------------------------------------------
// Geometry utilities

#include "VPE_geometry.hpp"

#endif // VPE_HPP
