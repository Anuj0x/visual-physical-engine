/**
* Vienna Physics Engine - Geometry Utilities
*
* This file contains geometric algorithms and utilities:
* - SAT collision detection
* - Sutherland-Hodgman clipping
* - Contact manifold generation
* - Utility functions
*/

#pragma once

namespace vpe {

namespace geometry {

//-------------------------------------------------------------------------------------------------------------
// Sutherland-Hodgman Polygon Clipping

/// <summary>
/// Check if a point is on the RIGHT side of an edge.
/// </summary>
inline bool inside(const glmvec2& p, const glmvec2& p1, const glmvec2& p2) noexcept {
    return (p2.y - p1.y) * p.x + (p1.x - p2.x) * p.y + (p2.x * p1.y - p1.x * p2.y) >= 0;
}

/// <summary>
/// Calculate intersection point between two edges.
/// </summary>
inline glmvec2 intersection(const glmvec2& cp1, const glmvec2& cp2,
                           const glmvec2& s, const glmvec2& e) noexcept {
    glmvec2 dc = {cp1.x - cp2.x, cp1.y - cp2.y};
    glmvec2 dp = {s.x - e.x, s.y - e.y};

    real n1 = cp1.x * cp2.y - cp1.y * cp2.x;
    real n2 = s.x * e.y - s.y * e.x;
    real n3 = 1.0_real / (dc.x * dp.y - dc.y * dp.x);

    return {(n1 * dp.x - n2 * dc.x) * n3, (n1 * dp.y - n2 * dc.y) * n3};
}

/// <summary>
/// Sutherland-Hodgman polygon clipping algorithm.
/// </summary>
inline void SutherlandHodgman(std::vector<glmvec2>& subjectPolygon,
                             const std::vector<glmvec2>& clipPolygon,
                             std::vector<glmvec2>& newPolygon) {
    glmvec2 cp1, cp2, s, e;
    std::vector<glmvec2> inputPolygon;
    newPolygon = subjectPolygon;

    for (size_t j = 0; j < clipPolygon.size(); ++j) {
        inputPolygon = newPolygon;
        newPolygon.clear();

        cp1 = clipPolygon[j];
        cp2 = clipPolygon[(j + 1) % clipPolygon.size()];

        for (size_t i = 0; i < inputPolygon.size(); ++i) {
            s = inputPolygon[i];
            e = inputPolygon[(i + 1) % inputPolygon.size()];

            if (inside(s, cp1, cp2) && inside(e, cp1, cp2)) {
                newPolygon.emplace_back(e);
            } else if (!inside(s, cp1, cp2) && inside(e, cp1, cp2)) {
                newPolygon.emplace_back(intersection(cp1, cp2, s, e));
                newPolygon.emplace_back(e);
            } else if (inside(s, cp1, cp2) && !inside(e, cp1, cp2)) {
                newPolygon.emplace_back(intersection(cp1, cp2, s, e));
            }
            // Case 4: Both vertices are outside - no vertices added
        }
    }
}

//-------------------------------------------------------------------------------------------------------------
// SAT (Separating Axis Theorem) Implementation

/// <summary>
/// Perform SAT query between two bodies.
/// </summary>
SatQuery sat_query(Contact& contact, const glmvec3& nR) {
    glmvec3 nW = safe_normalize(RTOWN(nR));
    const Vertex* vertA = contact.body_ref.body->support(nR);
    const Vertex* vertB = contact.body_inc.body->support(RTOIN(-nR));

    real maxA = glm::dot(nW, RTOWP(vertA->positionL));
    real minB = glm::dot(nW, ITOWP(vertB->positionL));

    if (minB - maxA > contact.body_ref.body->physics_world->collision_margin) {
        contact.separating_axisW = nW;
    }

    return {minB - maxA, static_cast<size_t>(vertA - contact.body_ref.body->polytope->vertices.data()),
            static_cast<size_t>(vertB - contact.body_inc.body->polytope->vertices.data())};
}

/// <summary>
/// Query face directions for SAT.
/// </summary>
FaceQuery queryFaceDirections(Contact& contact) {
    FaceQuery result{-std::numeric_limits<real>::max(), SIZE_MAX, SIZE_MAX};

    for (size_t i = 0; i < contact.body_ref.body->polytope->faces.size(); ++i) {
        const auto& face = contact.body_ref.body->polytope->faces[i];
        SatQuery sat = sat_query(contact, face.normalL);

        if (sat.separation > result.separation) {
            result = {sat.separation, i, sat.vertB_idx};
        }

        if (sat.separation > contact.body_ref.body->physics_world->collision_margin) {
            return result; // Found separating axis
        }
    }

    return result;
}

/// <summary>
/// Query edge directions for SAT.
/// </summary>
EdgeQuery queryEdgeDirections(Contact& contact) {
    EdgeQuery result{-std::numeric_limits<real>::max(), SIZE_MAX, SIZE_MAX};

    for (size_t i = 0; i < contact.body_ref.body->polytope->edges.size(); ++i) {
        const auto& edgeA = contact.body_ref.body->polytope->edges[i];

        for (size_t j = 0; j < contact.body_inc.body->polytope->edges.size(); ++j) {
            const auto& edgeB = contact.body_inc.body->polytope->edges[j];

            glmvec3 n = glm::cross(edgeA.edge_vectorL, ITORV(edgeB.edge_vectorL));
            if (glm::length(n) < c_eps) continue;

            if (glm::dot(n, edgeA.first_vertex_idx < contact.body_ref.body->polytope->vertices.size() ?
                         contact.body_ref.body->polytope->vertices[edgeA.first_vertex_idx].positionL :
                         glmvec3{0}) < 0) {
                n = -n;
            }

            SatQuery sat = sat_query(contact, n);

            if (sat.separation > contact.body_ref.body->physics_world->collision_margin) {
                return {sat.separation, i, j, n}; // Found separating axis
            }

            glmvec3 distance_check = ITORP(contact.body_inc.body->polytope->vertices[edgeB.first_vertex_idx].positionL) -
                                   contact.body_ref.body->polytope->vertices[sat.vertA_idx].positionL;
            real distance2 = glm::dot(n, distance_check);

            if (distance2 <= contact.body_ref.body->physics_world->collision_margin &&
                sat.separation > result.separation) {
                result = {sat.separation, i, j, n};
            }
        }
    }

    return result;
}

//-------------------------------------------------------------------------------------------------------------
// Contact Manifold Generation

/// <summary>
/// Create face-vertex contact manifold.
/// </summary>
void createFaceContact(Contact& contact, FaceQuery& fq) {
    glmvec3 An = safe_normalize(-RTOIN(contact.body_ref.body->polytope->faces[fq.face_ref_idx].normalL));
    Face* inc_face = maxFaceAlignment(An, contact.body_inc.body->polytope->faces);

    real sep = clipFaceFace(contact, &contact.body_ref.body->polytope->faces[fq.face_ref_idx], inc_face);
    positionBias(fq.separation, sep, contact.body_ref.body->polytope->faces[fq.face_ref_idx].normalL, contact);
}

/// <summary>
/// Create edge-edge contact manifold.
/// </summary>
void createEdgeContact(Contact& contact, EdgeQuery& eq) {
    Face* ref_face = maxFaceAlignment(eq.normalL, contact.body_ref.body->polytope->edges[eq.edge_ref_idx].face_indices);
    Face* inc_face = maxFaceAlignment(-RTOIN(eq.normalL), contact.body_inc.body->polytope->edges[eq.edge_inc_idx].face_indices);

    real dp_ref = std::abs(glm::dot(eq.normalL, ref_face->normalL));
    real dp_inc = std::abs(glm::dot(eq.normalL, inc_face->normalL));

    if (dp_inc > dp_ref) {
        std::swap(contact.body_ref, contact.body_inc);
        std::swap(ref_face, inc_face);
        std::swap(eq.edge_ref_idx, eq.edge_inc_idx);
    }

    real sep = clipFaceFace(contact, ref_face, inc_face);
    positionBias(eq.separation, sep, eq.normalL, contact);
}

/// <summary>
/// Clip face against face to generate contact points.
/// </summary>
real clipFaceFace(Contact& contact, Face* face_ref, Face* face_inc) {
    std::vector<glmvec2> points;

    for (size_t vertex_idx : face_inc->vertex_indices) {
        const auto& vertex = contact.body_inc.body->polytope->vertices[vertex_idx];
        glmvec4 pt = ITORTP(vertex.positionL);
        points.emplace_back(pt.x, pt.z);
    }

    std::vector<glmvec2> newPolygon;
    SutherlandHodgman(points, face_ref->vertex_coords_2D_T, newPolygon);

    // Reduce to 4 points if necessary
    if (newPolygon.size() > 4) {
        std::vector<glmvec2> dirs{{0,1}, {1,0}, {0,-1}, {-1,0}, {1,1}, {-1,1}, {-1,-1}, {1,-1}};
        std::vector<glmvec2> supp;

        for (const auto& dir : dirs) {
            auto compare = [&](const glmvec2& a, const glmvec2& b) {
                return glm::dot(dir, a) < glm::dot(dir, b);
            };
            supp.push_back(*std::ranges::max_element(newPolygon, compare));
        }

        real A0 = std::abs(glm::determinant(glmmat3{{supp[0].x, supp[0].y, 1}, {supp[1].x, supp[1].y, 1}, {supp[2].x, supp[2].y, 1}}) +
                  glm::determinant(glmmat3{{supp[0].x, supp[0].y, 1}, {supp[1].x, supp[1].y, 1}, {supp[3].x, supp[3].y, 1}}));

        real A1 = std::abs(glm::determinant(glmmat3{{supp[4].x, supp[4].y, 1}, {supp[5].x, supp[5].y, 1}, {supp[6].x, supp[6].y, 1}}) +
                  glm::determinant(glmmat3{{supp[4].x, supp[4].y, 1}, {supp[5].x, supp[5].y, 1}, {supp[7].x, supp[7].y, 1}}));

        newPolygon = (A0 > A1) ? std::vector<glmvec2>{supp[0], supp[1], supp[2], supp[3]} :
                                std::vector<glmvec2>{supp[4], supp[5], supp[6], supp[7]};
    }

    real min_depth = 0.0_real;
    for (const auto& p2D : newPolygon) {
        glmvec3 p{p2D.x, 0.0_real, p2D.y};
        glmvec3 posRW = RTTOWP(p);
        glmvec3 posIT = WTOTIP(posRW);
        posIT.y = 0.0_real;
        glmvec3 posIW = ITTOWP(posIT);

        real dist = glm::dot(posIW - posRW, RTOWN(face_ref->normalL));
        if (dist < contact.body_ref.body->physics_world->collision_margin) {
            min_depth = std::min(min_depth, dist);
            addContactPoint(contact, posRW, RTOWN(face_ref->normalL), dist);
        }
    }

    return min_depth;
}

//-------------------------------------------------------------------------------------------------------------
// Utility Functions

/// <summary>
/// Returns a unit vector orthogonal to the given vector.
/// </summary>
inline glmvec3 orthoUnitVector(const glmvec3& vec) noexcept {
    assert(glm::length(vec) > c_eps);

    glmvec3 vec_abs = glm::abs(vec);
    size_t min_index = (vec_abs.x < vec_abs.y) ?
                      ((vec_abs.x < vec_abs.z) ? 0 : 2) :
                      ((vec_abs.y < vec_abs.z) ? 1 : 2);

    size_t indices[2] = (min_index == 0) ? std::array<size_t, 2>{1, 2} :
                       (min_index == 1) ? std::array<size_t, 2>{0, 2} :
                       std::array<size_t, 2>{0, 1};

    glmvec3 ortho{0};
    ortho[indices[0]] = -vec[indices[1]];
    ortho[indices[1]] = vec[indices[0]];

    return safe_normalize(ortho);
}

//-------------------------------------------------------------------------------------------------------------
// Cloth Simulation Geometry Approximations

/// <summary>
/// Alpha Max Plus Beta Min - approximates square root of sum of squares.
/// </summary>
inline real alphaMaxPlusBetaMin(real a, real b) noexcept {
    real absA = std::abs(a);
    real absB = std::abs(b);
    if (absA > absB) {
        return 0.96043387010342_real * absA + 0.397824734759316_real * absB;
    }
    return 0.96043387010342_real * absB + 0.397824734759316_real * absA;
}

/// <summary>
/// Extended Alpha Max Plus Beta Min for 3D vectors.
/// </summary>
inline real alphaMaxPlusBetaMedPlusGammaMin(real a, real b, real c) noexcept {
    real absA = std::abs(a);
    real absB = std::abs(b);
    real absC = std::abs(c);

    real min = std::min({absA, absB, absC});
    real max = std::max({absA, absB, absC});
    real med = std::max(std::min(absA, absB), std::min(std::max(absA, absB), absC));

    return 0.939808635172325_real * max + 0.389281482723725_real * med + 0.29870618761438_real * min;
}

} // namespace geometry

//-------------------------------------------------------------------------------------------------------------
// VPEWorld SAT Implementation

bool VPEWorld::SAT(Contact& contact) {
    contact.body_ref.to_other = contact.body_inc.body->model_inv * contact.body_ref.body->model;
    contact.body_ref.to_other_it = glm::transpose(glmmat3{contact.body_ref.to_other});
    contact.body_inc.to_other = contact.body_ref.body->model_inv * contact.body_inc.body->model;
    contact.body_inc.to_other_it = glm::transpose(glmmat3{contact.body_inc.to_other});

    // Try cached separating axis
    if (contact.separating_axisW != glmvec3{0} &&
        geometry::sat_query(contact, WTORN(contact.separating_axisW)).separation > collision_margin) {
        return false;
    }

    // Query face directions
    FaceQuery fq0 = geometry::queryFaceDirections(contact);
    if (fq0.separation > collision_margin) return false;

    // Swap bodies and query again
    std::swap(contact.body_ref, contact.body_inc);
    FaceQuery fq1 = geometry::queryFaceDirections(contact);
    if (fq1.separation > collision_margin) return false;
    std::swap(contact.body_ref, contact.body_inc);

    // Query edge directions
    EdgeQuery eq = geometry::queryEdgeDirections(contact);
    if (eq.separation > collision_margin) return false;

    // No separating axis found
    contact.separating_axisW = glmvec3{0};

    // Determine which contact to create
    if (fq0.separation >= eq.separation * 1.001_real || fq1.separation >= eq.separation * 1.001_real) {
        if (fq0.separation >= fq1.separation) {
            geometry::createFaceContact(contact, fq0);
        } else {
            std::swap(contact.body_ref, contact.body_inc);
            geometry::createFaceContact(contact, fq1);
        }
    } else {
        geometry::createEdgeContact(contact, eq);
    }

    return true;
}

//-------------------------------------------------------------------------------------------------------------
// Contact Point and Position Bias Functions

void VPEWorld::addContactPoint(Contact& contact, const glmvec3& positionW,
                              const glmvec3& normalW, real penetration) {
    if (contact.contact_points.empty()) {
        contact.normalW = normalW;
        geometry::computeBasis(normalW, contact.tangentW[0], contact.tangentW[1]);
        contact.num_resting = 0;
    }

    glmvec3 r0W = positionW - contact.body_ref.body->positionW;
    glmvec3 r1W = positionW - contact.body_inc.body->positionW;

    glmvec3 vrel = contact.body_inc.body->totalVelocityW(positionW) -
                  contact.body_ref.body->totalVelocityW(positionW);
    real d = glm::dot(vrel, normalW);

    Contact::ContactPoint::Type type;
    real vbias = 0.0_real;

    if (d > sep_velocity) {
        type = Contact::ContactPoint::Type::separating;
    } else if (d > resting_factor * c_gravity * sim_delta_time) {
        type = Contact::ContactPoint::Type::resting;
        contact.body_ref.body->num_resting++;
        contact.body_inc.body->num_resting++;
        contact.num_resting++;
        vbias = (penetration < 0.0_real) ? bias * sim_frequency * std::max(0.0_real, -penetration - slop) : 0.0_real;
    } else {
        type = Contact::ContactPoint::Type::colliding;
    }

    real restitution = std::max(contact.body_ref.body->restitution, contact.body_inc.body->restitution);
    restitution = (type == Contact::ContactPoint::Type::colliding) ? restitution : 0.0_real;
    real friction = (contact.body_ref.body->friction + contact.body_inc.body->friction) / 2.0_real;

    glmmat3 mc0 = matrixCross3(r0W);
    glmmat3 mc1 = matrixCross3(r1W);

    glmmat3 K = glmmat3{1.0_real} * contact.body_inc.body->mass_inv - mc1 * contact.body_inc.body->inertia_invW * mc1 +
               glmmat3{1.0_real} * contact.body_ref.body->mass_inv - mc0 * contact.body_ref.body->inertia_invW * mc0;

    glmmat3 K_inv = glm::inverse(K);

    contact.contact_points.emplace_back(positionW, type, restitution, friction, r0W, r1W, K, K_inv, vbias);
}

void VPEWorld::positionBias(real query_separation, real face_separation,
                           const glmvec3& normalL, Contact& contact) {
    if (query_separation < collision_margin) {
        real weight = 1.0_real / (1.0_real + contact.body_inc.body->mass() * contact.body_ref.body->mass_inv);
        glmvec3 pbias = -RTOWN(normalL) * (-query_separation) * sim_frequency * (1.0_real - weight);
        addPositionBias(contact.body_ref.body->pbias, pbias);

        pbias = RTOWN(normalL) * (-query_separation) * sim_frequency * weight;
        addPositionBias(contact.body_inc.body->pbias, pbias);
    }
}

void VPEWorld::addPositionBias(glmvec3& current_bias, const glmvec3& new_bias) {
    glmvec3 B = new_bias;
    if (align_position_bias == 1) {
        real l = glm::length(current_bias);
        if (l > 0.0_real) {
            real f = std::max(glm::dot(new_bias, current_bias / l) - l, 0.0_real);
            B = new_bias - f * current_bias / l;
        }
    }
    current_bias += B;
}

//-------------------------------------------------------------------------------------------------------------
// Collision Detection Implementations

bool VPEWorld::groundTest(Contact& contact) {
    if (contact.body_inc.body->positionW.y > contact.body_inc.body->boundingSphereRadius()) {
        return false;
    }

    real min_depth = std::numeric_limits<real>::max();
    bool result = false;

    for (const auto& vL : contact.body_inc.body->polytope->vertices) {
        glmvec3 vW = ITOWP(vL.positionL);
        if (vW.y <= collision_margin) {
            min_depth = std::min(min_depth, vW.y);
            addContactPoint(contact, vW, glmvec3{0, 1, 0}, vW.y);
            result = true;
        }
    }

    positionBias(min_depth, min_depth, glmvec3{0, 1, 0}, contact);
    return result;
}

uint64_t VPEWorld::calculateContactPointImpules(Contact& contact) {
    for (auto& cp : contact.contact_points) {
        glmvec3 vref = contact.body_ref.body->totalVelocityW(cp.positionW);
        glmvec3 vinc = contact.body_inc.body->totalVelocityW(cp.positionW);
        glmvec3 vrel = vinc - vref;
        real dN = glm::dot(vrel, contact.normalW);

        real f = 0.0_real, t0 = 0.0_real, t1 = 0.0_real;

        if (solver == 0) { // All-in-one solver
            glmvec3 F = cp.K_inv * (-cp.restitution * (dN + use_vbias * cp.vbias) * contact.normalW - vrel);
            f = glm::dot(F, contact.normalW);
            glmvec3 Fn = f * contact.normalW;
            glmvec3 Ft = F - Fn;
            t0 = -glm::dot(Ft, contact.tangentW[0]);
            t1 = -glm::dot(Ft, contact.tangentW[1]);
        }

        if (solver == 1) { // Separate normal/tangent solver
            glmmat3 mc0 = matrixCross3(cp.r0W);
            glmmat3 mc1 = matrixCross3(cp.r1W);

            glmmat3 K = -mc1 * contact.body_inc.body->inertia_invW * mc1 -
                       mc0 * contact.body_ref.body->inertia_invW * mc0;

            glmvec3 dV = -cp.restitution * dN * contact.normalW - vrel;
            real kn = contact.body_ref.body->mass_inv + contact.body_inc.body->mass_inv +
                     glm::dot(K * contact.normalW, contact.normalW);
            f = (glm::dot(dV, contact.normalW) + use_vbias * cp.vbias) / kn;
            cp.vbias = 0.0_real;

            real kt0 = contact.body_ref.body->mass_inv + contact.body_inc.body->mass_inv +
                      glm::dot(K * contact.tangentW[0], contact.tangentW[0]);
            t0 = -glm::dot(dV, contact.tangentW[0]) / kt0;

            real kt1 = contact.body_ref.body->mass_inv + contact.body_inc.body->mass_inv +
                      glm::dot(K * contact.tangentW[1], contact.tangentW[1]);
            t1 = -glm::dot(dV, contact.tangentW[1]) / kt1;
        }

        // Clamp impulses
        real tmp = cp.f;
        cp.f = std::max(tmp + f, 0.0_real);
        f = cp.f - tmp;

        glmvec2 dt{t0, t1};
        glmvec2 tmpt = cp.t;
        cp.t += dt;
        real len = glm::length(cp.t);
        if (len > std::abs(cp.f * cp.friction)) {
            cp.t *= std::abs(cp.f * cp.friction) / len;
            dt = cp.t - tmpt;
        }

        // Apply impulses
        glmvec3 F = f * contact.normalW - dt.x * contact.tangentW[0] - dt.y * contact.tangentW[1];

        contact.body_ref.body->linear_velocityW += -F * contact.body_ref.body->mass_inv;
        contact.body_ref.body->angular_velocityW += contact.body_ref.body->inertia_invW *
                                                   glm::cross(cp.r0W, -F);
        contact.body_inc.body->linear_velocityW += F * contact.body_inc.body->mass_inv;
        contact.body_inc.body->angular_velocityW += contact.body_inc.body->inertia_invW *
                                                   glm::cross(cp.r1W, F);
    }

    return 0;
}

void VPEWorld::calculateImpulses(uint64_t loops, double max_time) {
    uint64_t num = loops;
    auto start = std::chrono::high_resolution_clock::now();
    auto elapsed = std::chrono::high_resolution_clock::now() - start;

    do {
        uint64_t res = 0;
        for (auto& contact : contacts) {
            auto nres = calculateContactPointImpules(contact.second);
            res = std::max(nres, res);
        }

        for (const auto& constraint : constraints) {
            constraint->solveVelocity();
        }

        num = num + res - 1;
        elapsed = std::chrono::high_resolution_clock::now() - start;
    } while (num > 0 && (mode == SimulationMode::DEBUG ||
                        std::chrono::duration_cast<std::chrono::microseconds>(elapsed).count() < 1.0e6 * max_time));
}

bool VPEWorld::warmStartContact(Contact& contact) {
    if (use_warmstart_single == 0 ||
        contact.body_ref.body->loop_last_active + 2 > loop ||
        contact.body_inc.body->loop_last_active + 2 > loop ||
        contact.old_contact_points.size() < 3 ||
        contact.num_resting != contact.old_contact_points.size()) {
        return false;
    }

    for (const auto& cp : contact.old_contact_points) {
        glmvec3 F = cp.f * contact.normalW;
        contact.body_ref.body->linear_velocityW += -F * contact.body_ref.body->mass_inv;
        contact.body_ref.body->angular_velocityW += contact.body_ref.body->inertia_invW *
                                                   glm::cross(cp.r0W, -F);
        contact.body_inc.body->linear_velocityW += F * contact.body_inc.body->mass_inv;
        contact.body_inc.body->angular_velocityW += contact.body_inc.body->inertia_invW *
                                                   glm::cross(cp.r1W, F);
    }

    contact.contact_points = contact.old_contact_points;
    contact.body_ref.body->loop_last_active = 0;
    contact.body_inc.body->loop_last_active = 0;

    return true;
}

void VPEWorld::warmStart() {
    if (use_warmstart == 0) return;

    for (auto& [key, contact] : contacts) {
        auto num0 = contact.body_ref.body->num_resting;
        auto num1 = contact.body_inc.body->num_resting;

        if (num0 < 4 || num1 < 4 || contact.contact_points.empty() || contact.old_contact_points.empty()) {
            continue;
        }

        for (auto& cp : contact.contact_points) {
            if (cp.type != Contact::ContactPoint::Type::resting || cp.f != 0.0_real) continue;

            for (const auto& coldp : contact.old_contact_points) {
                if (coldp.type != Contact::ContactPoint::Type::resting) continue;

                if (glm::length(cp.positionW - coldp.positionW) < c_small) {
                    cp.f = coldp.f;

                    glmvec3 F = cp.f * contact.normalW;
                    contact.body_ref.body->linear_velocityW += -F * contact.body_ref.body->mass_inv;
                    contact.body_ref.body->angular_velocityW += contact.body_ref.body->inertia_invW *
                                                               glm::cross(cp.r0W, -F);
                    contact.body_inc.body->linear_velocityW += F * contact.body_inc.body->mass_inv;
                    contact.body_inc.body->angular_velocityW += contact.body_inc.body->inertia_invW *
                                                               glm::cross(cp.r1W, F);
                }
            }
        }
    }
}

} // namespace vpe
