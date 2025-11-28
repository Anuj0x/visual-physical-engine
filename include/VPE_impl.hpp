/**
* Vienna Physics Engine - Core Implementation
*
* This file contains the implementation of the core VPE classes.
* Separated from the header for better organization and compilation.
*/

#pragma once

namespace vpe {

//-------------------------------------------------------------------------------------------------------------
// Polytope implementation

Polytope::Polytope(std::vector<glmvec3> vertex_positions,
                   std::vector<std::pair<uint32_t, uint32_t>> edge_indices,
                   std::vector<std::vector<signed_edge_t>> face_edge_indices,
                   inertia_tensor_fn inertia_fn)
    : vertices{}, edges{}, faces{}, inertiaTensor{inertia_fn} {

    // Add vertices
    uint32_t id = 0;
    vertices.reserve(vertex_positions.size());
    for (const auto& pos : vertex_positions) {
        vertices.emplace_back(id++, pos);
        // Update bounding sphere radius
        real len = glm::length(pos);
        if (len > bounding_sphere_radius) {
            bounding_sphere_radius = len;
        }
    }

    // Add edges
    id = 0;
    edges.reserve(edge_indices.size());
    for (const auto& edge_pair : edge_indices) {
        const auto& v1 = vertices[edge_pair.first];
        const auto& v2 = vertices[edge_pair.second];
        glmvec3 edge_vec = v2.positionL - v1.positionL;

        auto& edge = edges.emplace_back(id++, edge_pair.first, edge_pair.second, edge_vec);

        // Update vertex-to-edge relationships
        vertices[edge_pair.first].edge_indices.push_back(edge.id);
        vertices[edge_pair.second].edge_indices.push_back(edge.id);
    }

    // Add faces
    id = 0;
    faces.reserve(face_edge_indices.size());
    for (const auto& face_edges : face_edge_indices) {
        assert(face_edges.size() >= 2);
        auto& face = faces.emplace_back(id++);

        // Process edges and build vertex connectivity
        for (const auto& signed_edge : face_edges) {
            const auto& edge = edges[signed_edge.edge_idx];
            face.edge_ptrs.emplace_back(edge.id, signed_edge.factor);

            // Add vertices in correct winding order
            if (signed_edge.factor > 0) {
                face.vertex_indices.push_back(edge.first_vertex_idx);
            } else {
                face.vertex_indices.push_back(edge.second_vertex_idx);
            }

            // Update edge-to-face relationships
            edges[signed_edge.edge_idx].face_indices.push_back(face.id);

            // Update vertex-to-face relationships
            vertices[edge.first_vertex_idx].face_indices.push_back(face.id);
            vertices[edge.second_vertex_idx].face_indices.push_back(face.id);
        }

        // Compute face normal and tangent space
        const auto& edge0 = edges[face_edges[0].edge_idx];
        const auto& edge1 = edges[face_edges[1].edge_idx];
        glmvec3 edge_vec0 = edge0.edge_vectorL * face_edges[0].factor;
        glmvec3 edge_vec1 = edge1.edge_vectorL * face_edges[1].factor;

        glmvec3 tangent = safe_normalize(edge_vec0);
        face.normalL = safe_normalize(glm::cross(tangent, edge_vec1));
        glmvec3 bitangent = glm::cross(face.normalL, tangent);

        // Build transformation matrices
        const auto& first_vertex = vertices[face.vertex_indices[0]];
        face.TtoL = glm::translate(glmmat4(1), first_vertex.positionL) *
                   glmmat4{glmmat3{bitangent, face.normalL, tangent}};
        face.LtoT = glm::inverse(face.TtoL);

        // Precompute tangent space coordinates
        face.vertex_coords_2D_T.reserve(face.vertex_indices.size());
        for (size_t vertex_idx : face.vertex_indices) {
            const auto& vertex = vertices[vertex_idx];
            glmvec4 pt = face.LtoT * glmvec4{vertex.positionL, 1.0_real};
            face.vertex_coords_2D_T.emplace_back(pt.x, pt.z);
        }
    }
}

//-------------------------------------------------------------------------------------------------------------
// Body implementation

Body::Body(VPEWorld* world) noexcept : physics_world{world} {
    polytope = &world->g_cube;
    inertiaTensorL();
    updateMatrices();
}

Body::Body(VPEWorld* world, std::string body_name, void* body_owner, Polytope* shape,
           glmvec3 body_scale, glmvec3 body_position, glmquat body_orientation,
           glmvec3 linear_vel, glmvec3 angular_vel, real inv_mass,
           real body_restitution, real body_friction)
    : physics_world{world}, name{std::move(body_name)}, owner{body_owner}, polytope{shape},
      scale{body_scale}, positionW{body_position}, orientationLW{body_orientation},
      linear_velocityW{linear_vel}, angular_velocityW{angular_vel},
      mass_inv{inv_mass}, restitution{body_restitution}, friction{body_friction} {

    scale *= physics_world->collision_margin_factor;
    inertiaTensorL();
    updateMatrices();
    loop_last_active = physics_world->loop;
}

glmvec3 Body::totalVelocityW(glmvec3 positionW) const noexcept {
    return linear_velocityW + glm::cross(angular_velocityW, positionW - this->positionW);
}

real Body::boundingSphereRadius() const noexcept {
    return std::max({scale.x, scale.y, scale.z}) * polytope->bounding_sphere_radius;
}

real Body::mass() const noexcept {
    return mass_inv <= c_eps ? 1.0_real / c_eps : 1.0_real / mass_inv;
}

void Body::inertiaTensorL() {
    inertiaL = polytope->inertiaTensor(mass(), scale);
    inertia_invL = glm::inverse(inertiaL);
}

glmmat4 Body::computeModel(const glmvec3& pos, const glmquat& orient, const glmvec3& scale) noexcept {
    return glm::translate(glmmat4{1.0_real}, pos) *
           glm::mat4_cast(orient) *
           glm::scale(glmmat4{1.0_real}, scale);
}

void Body::updateMatrices() {
    glmmat3 rot3{glm::mat4_cast(orientationLW)};

    model = computeModel(positionW, orientationLW, scale);
    model_inv = glm::inverse(model);
    model_it = glm::transpose(glm::inverse(rot3));

    inertiaW = rot3 * inertiaL * glm::transpose(rot3);
    inertia_invW = rot3 * inertia_invL * glm::transpose(rot3);
}

const Vertex* Body::support(const glmvec3 dirL) const noexcept {
    assert(!polytope->vertices.empty());

    auto compare = [&](const Vertex& a, const Vertex& b) {
        return glm::dot(dirL, a.positionL) < glm::dot(dirL, b.positionL);
    };

    return &*std::ranges::max_element(polytope->vertices, compare);
}

bool Body::stepPosition(double dt, glmvec3& pos, glmquat& quat, bool use_pbias) {
    bool active = !physics_world->deactivate;

    bool dx = std::abs(linear_velocityW.x) > physics_world->c_small;
    bool dy = std::abs(linear_velocityW.y) > -physics_world->resting_factor * physics_world->c_gravity * physics_world->sim_delta_time;
    bool dz = std::abs(linear_velocityW.z) > physics_world->c_small;

    if (dx || dy || dz || num_resting < 3) {
        if (physics_world->clamp_position == 1) {
            pos += linear_velocityW * static_cast<real>(dt);
        }
        active = true;
    }

    if (physics_world->clamp_position == 0) {
        pos += linear_velocityW * static_cast<real>(dt);
    }

    if (use_pbias) {
        pos += physics_world->pbias_factor * pbias * static_cast<real>(dt);
        pbias = glmvec3{0};
    }

    // Orientation integration
    auto avL = glmmat3{model_inv} * angular_velocityW;
    real len = glm::length(avL);

    if (len > physics_world->c_small) {
        if (physics_world->clamp_position == 1) {
            quat = glm::rotate(quat, len * static_cast<real>(dt), avL / len);
        }
        active = true;
    }

    if (physics_world->clamp_position == 0 && len != 0.0_real) {
        quat = glm::rotate(quat, len * static_cast<real>(dt), avL / len);
    }

    if (active) {
        damping = 0.0_real;
        loop_last_active = physics_world->loop;
    } else {
        damping = std::clamp(damping + physics_world->damping_incr, 0.0_real, 600.0_real);
    }

    return active;
}

void Body::stepVelocity(double dt) {
    glmvec3 sum_accelW{0};
    glmvec3 sum_forcesW{0};
    glmvec3 sum_torquesW{0};

    for (const auto& [id, force] : forces) {
        sum_accelW += force.accelW;
        sum_forcesW += glmmat3{model} * force.forceL + force.forceW;
        sum_torquesW += glm::cross(glmmat3{model} * force.positionL,
                                  glmmat3{model} * force.forceL);
    }

    linear_velocityW += static_cast<real>(dt) * (mass_inv * sum_forcesW + sum_accelW);
    angular_velocityW += static_cast<real>(dt) * (inertia_invW *
                        (sum_torquesW - glm::cross(angular_velocityW, inertiaW * angular_velocityW)));

    // Apply damping
    linear_velocityW.x *= 1.0_real / (1.0_real + static_cast<real>(physics_world->sim_delta_time) * damping);
    linear_velocityW.z *= 1.0_real / (1.0_real + static_cast<real>(physics_world->sim_delta_time) * damping);
    angular_velocityW *= 1.0_real / (1.0_real + static_cast<real>(physics_world->sim_delta_time) * damping);
}

//-------------------------------------------------------------------------------------------------------------
// Constraint base implementation

Constraint::Constraint(std::shared_ptr<Body> b1, std::shared_ptr<Body> b2) noexcept
    : body1{b1}, body2{b2},
      body1_factor{!(b1->mass_inv <= epsilon)},
      body2_factor{!(b2->mass_inv <= epsilon)} {
}

//-------------------------------------------------------------------------------------------------------------
// VPEWorld implementation

VPEWorld::VPEWorld() {
    // Initialize ground body
    ground->mass_inv = 0; // Infinite mass
    ground->updateMatrices();
}

std::shared_ptr<Body> VPEWorld::pickBody(const glmvec3& pos, const glmvec3& dir) {
    auto compare = [&](const auto& a, const auto& b) {
        return glm::dot(safe_normalize(a.second->positionW - pos), dir) <
               glm::dot(safe_normalize(b.second->positionW - pos), dir);
    };
    return std::ranges::max_element(bodies, compare)->second;
}

void VPEWorld::addBody(std::shared_ptr<Body> body) {
    working_body = body;
    bodies.insert({body->owner, body});
    addGrid(body);
    body->updateMatrices();
    ++body_id;
}

std::shared_ptr<Body> VPEWorld::getBody(void* owner) const {
    auto it = bodies.find(owner);
    return (it != bodies.end()) ? it->second : nullptr;
}

void VPEWorld::clear() {
    for (const auto& [owner, body] : bodies) {
        if (body->on_erase) {
            body->on_erase(body);
        }
    }

    constraints.clear();
    colliders.clear();
    bodies.clear();
    grid.clear();
}

void VPEWorld::eraseBody(std::shared_ptr<Body> body) {
    if (body->on_erase) {
        body->on_erase(body);
    }

    colliders.erase(body->owner);
    bodies.erase(body->owner);
    grid[{body->grid_x, body->grid_z}].erase(body->owner);

    // Remove constraints involving this body
    std::erase_if(constraints, [body](const auto& constraint) {
        return constraint->containsBody(body);
    });
}

void VPEWorld::eraseBody(void* owner) {
    auto body = getBody(owner);
    if (body) {
        eraseBody(body);
    }
}

void VPEWorld::addCollider(std::shared_ptr<Body> body, callback_collide collider) {
    colliders[body->owner] = collider;
}

void VPEWorld::eraseCollider(std::shared_ptr<Body> body) {
    colliders.erase(body->owner);
}

void VPEWorld::clearColliders() {
    colliders.clear();
}

void VPEWorld::addConstraint(std::shared_ptr<Constraint> constraint) {
    constraints.push_back(constraint);
}

void VPEWorld::removeConstraint(std::shared_ptr<Constraint> constraint) {
    std::erase(constraints, constraint);
}

void VPEWorld::tick(double dt) {
    if (mode == SimulationMode::REALTIME) {
        current_time = last_time + dt;
        if (dt != 0.0) fps = 1.0_real / static_cast<real>(dt);
    }

    auto last_loop = loop;
    while (current_time > next_slot) {
        ++loop;
        uint_t num_active{0};

        broadPhase();
        narrowPhase();
        warmStart();

        // Velocity integration
        for (const auto& [owner, body] : bodies) {
            body->stepVelocity(sim_delta_time);
        }

        setupConstraints(sim_delta_time);
        calculateImpulses(loops, sim_delta_time);

        // Position integration
        for (const auto& [owner, body] : bodies) {
            if (body->stepPosition(sim_delta_time, body->positionW, body->orientationLW)) {
                ++num_active;
            }
            body->updateMatrices();
        }

        num_active = 0.9_real * num_active + 0.1_real * num_active;
        if (num_active < c_small) num_active = 0;

        last_slot = next_slot;
        next_slot += sim_delta_time;
    }

    if (loop > last_loop) {
        for (const auto& [owner, body] : bodies) {
            moveBodyInGrid(body);
        }
    }

    // Notify callbacks
    for (const auto& [owner, body] : bodies) {
        if (body->on_move) {
            body->on_move(current_time - last_slot, body);
        }
    }

    last_time = current_time;
}

//-------------------------------------------------------------------------------------------------------------
// Broadphase implementation

void VPEWorld::broadPhase() {
    const std::array<intpair_t, 5> neighbor_cells{{{0,0}, {1,0}, {-1,-1}, {0,-1}, {1,-1}}};

    for (auto& [cell_pos, cell] : grid) {
        makeBodyPairs(global_cell, cell.second);

        for (const auto& offset : neighbor_cells) {
            intpair_t neighbor_pos{cell_pos.first + offset.first, cell_pos.second + offset.second};
            if (grid.contains(neighbor_pos)) {
                makeBodyPairs(cell.second, grid.at(neighbor_pos));
            }
        }
    }
}

void VPEWorld::makeBodyPairs(const body_map& cell, const body_map& neigh) {
    for (const auto& [owner1, body1] : cell) {
        for (const auto& [owner2, body2] : neigh) {
            if (body1->owner != body2->owner) {
                auto contact_key = (body1->owner < body2->owner) ?
                    voidppair_t{body1->owner, body2->owner} :
                    voidppair_t{body2->owner, body1->owner};

                auto it = contacts.find(contact_key);
                if (it != contacts.end()) {
                    it->second.last_loop = loop;
                } else {
                    contacts.insert({contact_key, Contact{loop, {body1}, {body2}}});
                }
            }
        }
    }
}

void VPEWorld::narrowPhase() {
    for (const auto& [owner, body] : bodies) {
        body->num_resting = 0;
    }
    ground->num_resting = 0;

    for (auto it = contacts.begin(); it != contacts.end(); ) {
        auto& contact = it->second;
        if (contact.last_loop == loop) {
            contact.old_contact_points = std::move(contact.contact_points);

            bool collision = false;
            if (contact.body_ref.body->owner == nullptr) {
                collision = groundTest(contact);
            } else {
                glmvec3 diff = contact.body_inc.body->positionW - contact.body_ref.body->positionW;
                real rsum = contact.body_ref.body->boundingSphereRadius() +
                           contact.body_inc.body->boundingSphereRadius();
                if (glm::dot(diff, diff) > rsum * rsum) {
                    ++it;
                    continue;
                }
                collision = SAT(contact);
            }

            if (collision) {
                auto ref_owner = contact.body_ref.body->owner;
                auto inc_owner = contact.body_inc.body->owner;

                if (colliders.contains(ref_owner)) {
                    colliders[ref_owner](contact.body_ref.body, contact.body_inc.body);
                }
                if (colliders.contains(inc_owner)) {
                    colliders[inc_owner](contact.body_inc.body, contact.body_ref.body);
                }
            }
            ++it;
        } else {
            it = contacts.erase(it);
        }
    }
}

void VPEWorld::moveBodyInGrid(std::shared_ptr<Body> body) {
    int32_t x = static_cast<int32_t>(body->positionW.x / width);
    int32_t z = static_cast<int32_t>(body->positionW.z / width);

    if (x != body->grid_x || z != body->grid_z) {
        grid[{body->grid_x, body->grid_z}].erase(body->owner);
        body->grid_x = x;
        body->grid_z = z;
        grid[{x, z}].insert({body->owner, body});
    }
}

void VPEWorld::addGrid(std::shared_ptr<Body> body) {
    body->grid_x = static_cast<int32_t>(body->positionW.x / width);
    body->grid_z = static_cast<int32_t>(body->positionW.z / width);
    grid[{body->grid_x, body->grid_z}].insert({body->owner, body});
}

} // namespace vpe
