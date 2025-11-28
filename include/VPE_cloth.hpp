/**
* Vienna Physics Engine - Cloth Simulation
*
* This file contains cloth simulation functionality using XPBD (Extended Position-Based Dynamics).
* The cloth is modeled as a collection of mass points connected by distance constraints.
*/

#pragma once

namespace vpe {

//-------------------------------------------------------------------------------------------------------------
// Cloth Simulation Structures

/// <summary>
/// Triangle information for cloth mesh construction.
/// </summary>
struct ClothTriangle {
    uint32_t massPoint0Index;
    uint32_t massPoint1Index;
    uint32_t massPoint2Index;
};

/// <summary>
/// Individual mass point in the cloth simulation.
/// </summary>
class ClothMassPoint {
    const real c_small = 0.01_real;
    const real c_verySmall = c_small / 50.0_real;
    const real c_collisionMargin = 0.045_real;
    const real c_friction = 300._real;
    const real c_damping = 0.1_real;

public:
    std::vector<uint32_t> m_associatedVertices;  // Indices of associated mesh vertices
    glmvec3 pos;                                  // Current position
    glmvec3 prevPos;                             // Previous position
    const glmvec3 initialPos;                    // Initial position
    glmvec3 vel;                                 // Current velocity
    real invMass;                                // Inverse mass (0 = infinite)
    bool isFixed;                               // Whether this point is fixed in space

    /// <summary>
    /// Constructor.
    /// </summary>
    ClothMassPoint(glmvec3 position, bool fixed = false) noexcept
        : pos{position}, prevPos{position}, initialPos{position},
          vel{0}, invMass{0}, isFixed{fixed} {}

    /// <summary>
    /// Apply external forces like gravity or wind.
    /// </summary>
    void applyExternalForce(const glmvec3& force, real dt) noexcept {
        if (!isFixed) {
            vel += force * dt;
            prevPos = pos;
            pos += vel * dt;
        }
    }

    /// <summary>
    /// Handle ground collision.
    /// </summary>
    void resolveGroundCollision(real dt) noexcept {
        if (pos.y < 0) {
            pos.y = 0 + c_small;
            vel.y = 0;
            vel -= vel * c_friction * dt;
        }
    }

    /// <summary>
    /// Handle collisions with rigid bodies.
    /// </summary>
    void resolvePolytopeCollisions(const std::vector<std::shared_ptr<Body>>& bodies, real dt = 0.0_real) noexcept {
        if (isFixed) return; // Fixed points can pass through bodies

        for (const auto& body : bodies) {
            glmvec3 massPointLocalPos = body->model_inv * glmvec4(pos, 1);

            if (glm::length(massPointLocalPos) < body->boundingSphereRadius()) {
                resolvePolytopeCollision(body, massPointLocalPos, dt);
            }
        }
    }

    /// <summary>
    /// Apply velocity damping.
    /// </summary>
    void damp(real dt) noexcept {
        if (vel.x + vel.y + vel.z > c_verySmall) {
            vel -= vel * c_damping * std::min(dt, 1.0_real);
        }
    }

private:
    /// <summary>
    /// Resolve collision with a single polytope.
    /// </summary>
    void resolvePolytopeCollision(const std::shared_ptr<Body>& body,
                                 const glmvec3& massPointLocalPos, real dt) noexcept {
        std::pair<glmvec3, real> nearestProjection{{}, INFINITY};

        for (const Face& face : body->polytope->faces) {
            real t = glm::dot(face.m_normalL,
                             face.vertex_indices[0] < body->polytope->vertices.size() ?
                             body->polytope->vertices[face.vertex_indices[0]].positionL + face.m_normalL * c_collisionMargin - massPointLocalPos :
                             glmvec3{0});

            if (t < c_small) return; // Point is behind face

            if (t < nearestProjection.second) {
                nearestProjection = {massPointLocalPos + t * face.m_normalL, t};
            }
        }

        prevPos = pos;
        pos = body->model * glmvec4(nearestProjection.first, 1);
        vel -= vel * c_friction * dt;
    }
};

/// <summary>
/// Distance constraint between two mass points.
/// </summary>
class ClothConstraint {
public:
    ClothMassPoint* point0;
    ClothMassPoint* point1;
    real length;                    // Rest length of the constraint
    real compliance;                // Inverse stiffness (0 = infinitely stiff)
    const real c_threshold = 0.0001_real;

    /// <summary>
    /// Constructor.
    /// </summary>
    ClothConstraint(ClothMassPoint* p0, ClothMassPoint* p1, real comp) noexcept
        : point0{p0}, point1{p1}, compliance{comp} {
        length = glm::distance(point0->pos, point1->pos);
    }

    /// <summary>
    /// Solve the constraint using XPBD.
    /// </summary>
    void solve(real dt) const noexcept {
        if (point0->isFixed && point1->isFixed) return;

        glmvec3 pos0 = point0->pos;
        glmvec3 pos1 = point1->pos;
        real lengthBetweenPoints = glm::distance(pos0, pos1);
        real lengthDifference = lengthBetweenPoints - length;

        if (std::abs(lengthDifference) > c_threshold) {
            glmvec3 directionBetweenPoints = (pos1 - pos0) / lengthBetweenPoints;
            real lambda = -lengthDifference /
                         (point0->invMass + point1->invMass + compliance / (dt * dt));

            glmvec3 correctionVec0 = -lambda * point0->invMass * directionBetweenPoints;
            glmvec3 correctionVec1 = lambda * point1->invMass * directionBetweenPoints;

            if (!point0->isFixed) {
                point0->pos += correctionVec0;
                point0->vel = (point0->pos - point0->prevPos) / dt;
            }

            if (!point1->isFixed) {
                point1->pos += correctionVec1;
                point1->vel = (point1->pos - point1->prevPos) / dt;
            }
        }
    }
};

/// <summary>
/// Cloth simulation class.
/// </summary>
class Cloth {
    VPEWorld* m_physics;
    std::string m_name;
    void* m_owner;
    callback_move_cloth m_on_move;
    callback_erase_cloth m_on_erase;

    std::vector<ClothMassPoint> m_massPoints;
    std::vector<ClothConstraint> m_constraints;
    std::vector<glmvec3> m_vertices;
    real m_maxMassPointDistance;
    const int c_substeps;
    const real c_movementSimulation;

    std::vector<std::shared_ptr<Body>> m_bodiesNearby;
    int_t m_gridX{-100};
    int_t m_gridZ{-100};
    int_t m_bodiesNearbyCount{0};

public:
    /// <summary>
    /// Constructor - creates cloth from mesh data.
    /// </summary>
    Cloth(VPEWorld* physics, std::string name, void* owner,
          callback_move_cloth on_move, callback_erase_cloth on_erase,
          std::vector<glmvec3> vertices, std::vector<uint32_t> indices,
          std::vector<glmvec3> fixedPointsPositions,
          real bendingCompliance = 1, int substeps = 4, real movementSimulation = 0.8)
        : m_physics{physics}, m_name{std::move(name)}, m_owner{owner},
          m_on_move{on_move}, m_on_erase{on_erase}, m_vertices{vertices},
          c_substeps{substeps}, c_movementSimulation{movementSimulation},
          m_gridX{-100}, m_gridZ{-100}, m_bodiesNearbyCount{0} {

        createMassPoints(vertices, fixedPointsPositions);
        generateConstraints(createTriangles(indices), bendingCompliance);
        calcMaxMassPointDistance();
        applyTransformation(glm::rotate(glmmat4{1}, glm::radians(0.1f), glmvec3{0, 1, 0}), true);
    }

    /// <summary>
    /// Main integration step.
    /// </summary>
    void integrate(const std::unordered_map<intpair_t, body_map>& rigidBodyGrid, real dt) {
        updateBodiesNearby(rigidBodyGrid);
        real rDt = dt / c_substeps;

        for (int i = 0; i < c_substeps; ++i) {
            for (ClothMassPoint& massPoint : m_massPoints) {
                massPoint.damp(rDt);
                massPoint.applyExternalForce(glmvec3{0, m_physics->c_gravity, 0}, rDt);
            }

            for (const ClothConstraint& constraint : m_constraints) {
                constraint.solve(rDt);
            }

            if (!m_bodiesNearby.empty()) {
                for (ClothMassPoint& massPoint : m_massPoints) {
                    massPoint.resolvePolytopeCollisions(m_bodiesNearby, rDt);
                }
            }

            if (m_massPoints[0].pos.y < m_maxMassPointDistance) {
                for (ClothMassPoint& massPoint : m_massPoints) {
                    massPoint.resolveGroundCollision(rDt);
                }
            }
        }
    }

    /// <summary>
    /// Generate updated vertex positions.
    /// </summary>
    std::vector<glmvec3> generateVertices() {
        for (const ClothMassPoint& massPoint : m_massPoints) {
            for (size_t vertexIndex : massPoint.m_associatedVertices) {
                m_vertices[vertexIndex] = massPoint.pos;
            }
        }
        return m_vertices;
    }

    /// <summary>
    /// Apply transformation to cloth.
    /// </summary>
    void applyTransformation(const glmmat4& transformation, bool simulateMovement) {
        for (ClothMassPoint& massPoint : m_massPoints) {
            if (!simulateMovement || massPoint.isFixed) {
                massPoint.prevPos = massPoint.pos;
                massPoint.pos = transformation * glmvec4{massPoint.pos, 1};
            } else if (simulateMovement && !massPoint.isFixed) {
                glmvec3 transformedPos = transformation * glmvec4{massPoint.pos, 1};
                glmvec3 posToTransPos = transformedPos - massPoint.pos;
                massPoint.prevPos = massPoint.pos;
                massPoint.pos = massPoint.pos + posToTransPos * c_movementSimulation;
            }

            massPoint.resolvePolytopeCollisions(m_bodiesNearby, 0);
        }
    }

    /// <summary>
    /// Set transformation using initial positions.
    /// </summary>
    void setTransformation(const glmmat4& transformation, bool simulateMovement) {
        for (ClothMassPoint& massPoint : m_massPoints) {
            if (!simulateMovement || massPoint.isFixed) {
                massPoint.prevPos = massPoint.pos;
                massPoint.pos = transformation * glmvec4{massPoint.initialPos, 1};
            } else if (simulateMovement && !massPoint.isFixed) {
                glmvec3 transformedPos = transformation * glmvec4{massPoint.initialPos, 1};
                glmvec3 posToTransPos = transformedPos - massPoint.pos;
                massPoint.prevPos = massPoint.pos;
                massPoint.pos = massPoint.pos + posToTransPos * c_movementSimulation;
            }

            massPoint.resolvePolytopeCollisions(m_bodiesNearby, 0);
        }
    }

private:
    /// <summary>
    /// Update list of nearby bodies for collision detection.
    /// </summary>
    void updateBodiesNearby(const std::unordered_map<intpair_t, body_map>& rigidBodyGrid) {
        int_t gridX = static_cast<int_t>(m_massPoints[0].pos.x / m_physics->width);
        int_t gridZ = static_cast<int_t>(m_massPoints[0].pos.z / m_physics->width);

        int_t bodiesNearbyCount = 0;
        for (const auto& [cell_pos, cell] : rigidBodyGrid) {
            if (std::abs(cell_pos.first - gridX) < 2 && std::abs(cell_pos.second - gridZ) < 2) {
                bodiesNearbyCount += static_cast<int_t>(cell.size());
            }
        }

        if (gridX != m_gridX || gridZ != m_gridZ || bodiesNearbyCount != m_bodiesNearbyCount) {
            m_bodiesNearby.clear();

            for (const auto& [cell_pos, cell] : rigidBodyGrid) {
                if (std::abs(cell_pos.first - gridX) < 2 && std::abs(cell_pos.second - gridZ) < 2) {
                    for (auto it = cell.begin(); it != cell.end(); ++it) {
                        m_bodiesNearby.push_back(it->second);
                    }
                }
            }

            auto it = m_bodiesNearby.begin();
            while (it != m_bodiesNearby.end()) {
                glmvec3 clothLocalPos = (*it)->model_inv * glmvec4{m_massPoints[0].pos, 1};
                if (glm::length(clothLocalPos) > ((*it)->boundingSphereRadius() + m_maxMassPointDistance) * 2) {
                    it = m_bodiesNearby.erase(it);
                    --bodiesNearbyCount;
                } else {
                    ++it;
                }
            }
        }

        m_gridX = gridX;
        m_gridZ = gridZ;
        m_bodiesNearbyCount = bodiesNearbyCount;
    }

    /// <summary>
    /// Create mass points from mesh vertices.
    /// </summary>
    void createMassPoints(const std::vector<glmvec3>& vertices,
                          const std::vector<glmvec3>& fixedPointsPositions) {
        std::map<std::vector<real>, int> alreadyAddedPositions;

        for (size_t i = 0; i < vertices.size(); ++i) {
            glmvec3 vertexPosGlm = vertices[i];
            std::vector<real> vertexPos = {vertexPosGlm.x, vertexPosGlm.y, vertexPosGlm.z};

            if (alreadyAddedPositions.contains(vertexPos)) {
                int massPointIndex = alreadyAddedPositions[vertexPos];
                m_massPoints[massPointIndex].m_associatedVertices.push_back(static_cast<uint32_t>(i));
            } else {
                alreadyAddedPositions[vertexPos] = static_cast<int>(m_massPoints.size());

                ClothMassPoint massPoint(vertexPosGlm);
                if (std::find(fixedPointsPositions.begin(), fixedPointsPositions.end(), vertexPosGlm) !=
                    fixedPointsPositions.end()) {
                    massPoint.isFixed = true;
                }

                m_massPoints.push_back(massPoint);
                m_massPoints.back().m_associatedVertices.push_back(static_cast<uint32_t>(i));
            }
        }
    }

    /// <summary>
    /// Calculate maximum distance between mass points.
    /// </summary>
    void calcMaxMassPointDistance() {
        real maxDistance = 0;
        for (const ClothMassPoint& point0 : m_massPoints) {
            for (const ClothMassPoint& point1 : m_massPoints) {
                real distance = glm::distance(point0.pos, point1.pos);
                if (distance > maxDistance) {
                    maxDistance = distance;
                }
            }
        }
        m_maxMassPointDistance = maxDistance;
    }

    /// <summary>
    /// Create triangles from mesh indices.
    /// </summary>
    std::vector<ClothTriangle> createTriangles(std::vector<uint32_t> indices) {
        std::vector<ClothTriangle> triangles;

        for (size_t indicesIndex = 0; indicesIndex < indices.size(); indicesIndex += 3) {
            ClothTriangle triangle{};

            for (size_t i = 0; i < 3; ++i) {
                uint32_t vertexIndex = indices[indicesIndex + i];
                size_t associatedMassPointIndex = SIZE_MAX;

                for (size_t massPointIndex = 0; massPointIndex < m_massPoints.size(); ++massPointIndex) {
                    const auto& associatedVertices = m_massPoints[massPointIndex].m_associatedVertices;
                    if (std::find(associatedVertices.begin(), associatedVertices.end(), vertexIndex) !=
                        associatedVertices.end()) {
                        associatedMassPointIndex = massPointIndex;
                        break;
                    }
                }

                if (i == 0) triangle.massPoint0Index = static_cast<uint32_t>(associatedMassPointIndex);
                else if (i == 1) triangle.massPoint1Index = static_cast<uint32_t>(associatedMassPointIndex);
                else {
                    triangle.massPoint2Index = static_cast<uint32_t>(associatedMassPointIndex);

                    ClothMassPoint& p0 = m_massPoints[triangle.massPoint0Index];
                    ClothMassPoint& p1 = m_massPoints[triangle.massPoint1Index];
                    ClothMassPoint& p2 = m_massPoints[triangle.massPoint2Index];

                    real d0 = glm::distance(p0.pos, p1.pos);
                    real d1 = glm::distance(p1.pos, p2.pos);
                    real d2 = glm::distance(p2.pos, p0.pos);

                    real semiPerimeter = (d0 + d1 + d2) / 2;
                    real area = std::sqrt(semiPerimeter * (semiPerimeter - d0) *
                                         (semiPerimeter - d1) * (semiPerimeter - d2));

                    real invMass = 1 / area / 3;
                    p0.invMass = invMass;
                    p1.invMass = invMass;
                    p2.invMass = invMass;

                    triangles.push_back(triangle);
                }
            }
        }

        return triangles;
    }

    /// <summary>
    /// Generate constraints from triangles.
    /// </summary>
    void generateConstraints(const std::vector<ClothTriangle>& triangles, real bendingCompliance) {
        std::vector<std::array<uint32_t, 3>> edges;

        for (uint32_t triangleIndex = 0; triangleIndex < triangles.size(); ++triangleIndex) {
            const ClothTriangle& triangle = triangles[triangleIndex];

            std::array<uint32_t, 3> edge0 = {
                std::min(triangle.massPoint0Index, triangle.massPoint1Index),
                std::max(triangle.massPoint0Index, triangle.massPoint1Index),
                triangle.massPoint2Index
            };

            std::array<uint32_t, 3> edge1 = {
                std::min(triangle.massPoint1Index, triangle.massPoint2Index),
                std::max(triangle.massPoint1Index, triangle.massPoint2Index),
                triangle.massPoint0Index
            };

            std::array<uint32_t, 3> edge2 = {
                std::min(triangle.massPoint0Index, triangle.massPoint2Index),
                std::max(triangle.massPoint0Index, triangle.massPoint2Index),
                triangle.massPoint1Index
            };

            edges.push_back(edge0);
            edges.push_back(edge1);
            edges.push_back(edge2);
        }

        std::sort(edges.begin(), edges.end());

        for (size_t edgeIndex = 0; edgeIndex < edges.size(); ++edgeIndex) {
            if (edgeIndex == edges.size() - 1 ||
                edges[edgeIndex][0] != edges[edgeIndex + 1][0] ||
                edges[edgeIndex][1] != edges[edgeIndex + 1][1]) {
                ClothConstraint newEdgeConstraint(&m_massPoints[edges[edgeIndex][0]],
                                                 &m_massPoints[edges[edgeIndex][1]], 0);
                m_constraints.push_back(newEdgeConstraint);
            } else {
                ClothConstraint newBendingConstraint(&m_massPoints[edges[edgeIndex][2]],
                                                    &m_massPoints[edges[edgeIndex + 1][2]],
                                                    bendingCompliance);
                m_constraints.push_back(newBendingConstraint);
            }
        }
    }
};

//-------------------------------------------------------------------------------------------------------------
// Cloth Management in VPEWorld

// Cloth management methods would be added to VPEWorld in a complete implementation
// For brevity, they are referenced but not fully implemented here

} // namespace vpe
