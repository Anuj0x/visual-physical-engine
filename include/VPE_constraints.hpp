/**
* Vienna Physics Engine - Constraint Implementations
*
* This file contains implementations of various physics constraints:
* - Distance constraints
* - Ball-socket joints
* - Hinge joints
* - Fixed joints
* - Slider joints
*/

#pragma once

namespace vpe {

//-------------------------------------------------------------------------------------------------------------
// Distance Constraint

class DistanceConstraint : public Constraint {
    real m_distance;
    real m_bias_factor = 0.1_real;

    // Pre-computed values
    glmvec3 m_rel_pos{0};
    real m_body_distance = 0;
    real m_offset = 0;
    glmvec3 m_j1{0};
    glmvec3 m_j2{0};
    real m_inv_constraint_mass = 0;
    real m_bias = 0;

public:
    DistanceConstraint(std::shared_ptr<Body> body1, std::shared_ptr<Body> body2, real distance)
        : Constraint{body1, body2}, m_distance{distance} {}

    void setBiasFactor(real bias) noexcept { m_bias_factor = bias; }

    void setUp(real dt) override {
        m_rel_pos = body1->positionW - body2->positionW;
        m_body_distance = glm::length(m_rel_pos);
        m_offset = m_distance - m_body_distance;

        m_j1 = safe_normalize(m_rel_pos);
        m_j2 = -m_j1;

        real total_mass = body1->mass_inv + body2->mass_inv;
        m_inv_constraint_mass = (total_mass < epsilon) ? 0.0_real : 1.0_real / total_mass;

        m_bias = (m_bias_factor * m_offset) / dt;
    }

    void solveVelocity() override {
        if (std::abs(m_offset) > epsilon) {
            real jv = glm::dot(body1->linear_velocityW - body2->linear_velocityW, m_j1);
            real lambda = m_inv_constraint_mass * -(jv - m_bias);

            glmvec3 impulse1 = m_j1 * lambda * body1->mass_inv;
            glmvec3 impulse2 = m_j2 * lambda * body2->mass_inv;

            body1->linear_velocityW += impulse1;
            body2->linear_velocityW += impulse2;
        }
    }
};

//-------------------------------------------------------------------------------------------------------------
// Ball-Socket Joint

class BallSocketJoint : public Constraint {
    real m_bias_factor = 0.15_real;
    glmvec3 m_anchor_w;
    glmvec3 m_anchor_body1;
    glmvec3 m_anchor_body2;

    // Pre-computed values
    glmvec3 m_r1{0};
    glmvec3 m_r2{0};
    glmvec3 m_offset{0};
    glmmat3 m_j1{0};
    glmmat3 m_j2{0};
    glmmat3 m_j3{0};
    glmmat3 m_j4{0};
    glmmat3 m_inv_constraint_mass{0};
    glmvec3 m_bias{0};

public:
    BallSocketJoint(std::shared_ptr<Body> body1, std::shared_ptr<Body> body2, glmvec3 anchor)
        : Constraint{body1, body2}, m_anchor_w{anchor} {

        m_anchor_body1 = body1->model_inv * glmvec4(m_anchor_w, 1.0_real);
        m_anchor_body2 = body2->model_inv * glmvec4(m_anchor_w, 1.0_real);
    }

    void setBiasFactor(real bias) noexcept { m_bias_factor = bias; }

    void setUp(real dt) override {
        glmvec3 anchor1 = body1->model * glmvec4(m_anchor_body1, 1.0_real);
        glmvec3 anchor2 = body2->model * glmvec4(m_anchor_body2, 1.0_real);

        m_r1 = anchor1 - body1->positionW;
        m_r2 = anchor2 - body2->positionW;
        m_offset = anchor2 - anchor1;

        m_j1 = -glmmat3{1.0_real};
        m_j2 = matrixCross3(m_r1);
        m_j3 = glmmat3{1.0_real};
        m_j4 = -matrixCross3(m_r2);

        glmmat3 constraint_mass = body1->mass_inv * glmmat3(1.0_real) +
                                 m_j2 * body1->inertia_invW * glm::transpose(m_j2) +
                                 body2->mass_inv * glmmat3(1.0_real) +
                                 (-m_j4) * body2->inertia_invW * glm::transpose(-m_j4);

        real det = glm::determinant(constraint_mass);
        m_inv_constraint_mass = (det < epsilon) ? glmmat3{0} : glm::inverse(constraint_mass);
        m_bias = (m_bias_factor / dt) * m_offset;
    }

    void solveVelocity() override {
        glmvec3 abs_offset = glm::abs(m_offset);
        if (abs_offset.x > epsilon || abs_offset.y > epsilon || abs_offset.z > epsilon) {
            glmvec3 j1v1 = -body1->linear_velocityW;
            glmvec3 j2v2 = m_j2 * body1->angular_velocityW;
            glmvec3 j3v3 = body2->linear_velocityW;
            glmvec3 j4v4 = m_j4 * body2->angular_velocityW;
            glmvec3 jv = j1v1 + j2v2 + j3v3 + j4v4;

            glmvec3 lambda = m_inv_constraint_mass * (-jv - m_bias);

            glmvec3 impulse1 = -lambda;
            glmvec3 impulse2 = -m_j2 * lambda;
            glmvec3 impulse3 = lambda;
            glmvec3 impulse4 = -m_j4 * lambda;

            body1->linear_velocityW += body1->mass_inv * impulse1;
            body1->angular_velocityW += body1_factor * body1->inertia_invW * impulse2;
            body2->linear_velocityW += body2->mass_inv * impulse3;
            body2->angular_velocityW += body2_factor * body2->inertia_invW * impulse4;
        }
    }
};

//-------------------------------------------------------------------------------------------------------------
// Hinge Joint

class HingeJoint : public Constraint {
    std::shared_ptr<BallSocketJoint> m_ballsocket;
    real m_bias_factor_rot = 0.15_real;
    real m_bias_factor_trans = 0.15_real;
    real m_bias_factor_limit = 0.1_real;

    glmvec3 m_rot_axis_w;
    glmvec3 m_rot_axis_body1;
    glmvec3 m_rot_axis_body2;

    bool m_limit_active = false;
    real m_limit_max = -pi2;
    real m_limit_min = pi2;
    glmquat m_init_orientation_inv;

    bool m_motor_active = false;
    real m_fmotor = 0.0_real;
    real m_fmotor_max = 0.0_real;
    bool m_body1_motor_factor = true;
    bool m_body2_motor_factor = true;

    // Pre-computed values
    glmvec3 m_axis1_world{0};
    glmvec3 m_axis2_world{0};

    real m_bias_limit_min = 0;
    real m_bias_limit_max = 0;
    real m_theta = 0;
    real m_inv_constraint_mass_limit = 0;

    real m_offset_motor = 0;
    real m_inv_constraint_mass_motor = 0;

    glmvec2 m_offset_rotation{0};
    glmvec3 m_bCa{0};
    glmvec3 m_cCa{0};
    glmmat2 m_inv_constraint_mass_rot{0};
    glmvec2 m_bias_rotation{0};

    real getMotorAndLimitMass() const {
        real mass = glm::dot(m_axis1_world * body1->inertia_invW, m_axis1_world) +
                   glm::dot(m_axis1_world * body2->inertia_invW, m_axis1_world);
        return (mass < epsilon) ? 0.0_real : 1.0_real / mass;
    }

public:
    HingeJoint(std::shared_ptr<Body> body1, std::shared_ptr<Body> body2,
               glmvec3 anchor, glmvec3 axis)
        : Constraint{body1, body2} {

        m_ballsocket = std::make_shared<BallSocketJoint>(body1, body2, anchor);
        m_ballsocket->setBiasFactor(m_bias_factor_trans);

        m_rot_axis_w = safe_normalize(axis);
        m_rot_axis_body1 = safe_normalize(body1->model_inv * glmvec4(m_rot_axis_w, 0.0_real));
        m_rot_axis_body2 = safe_normalize(body2->model_inv * glmvec4(m_rot_axis_w, 0.0_real));
    }

    void setBody1MotorEnabled(bool enabled) noexcept { m_body1_motor_factor = enabled; }
    void setBody2MotorEnabled(bool enabled) noexcept { m_body2_motor_factor = enabled; }

    void setTranslationBias(real bias) noexcept {
        m_bias_factor_trans = bias;
        m_ballsocket->setBiasFactor(bias);
    }

    void setRotationBias(real bias) noexcept { m_bias_factor_rot = bias; }
    void setLimitBias(real bias) noexcept { m_bias_factor_limit = bias; }

    void enableLimit(real min_angle, real max_angle) {
        assert(min_angle < max_angle && min_angle <= 0.0_real && max_angle >= 0.0_real);

        m_limit_min = min_angle;
        m_limit_max = max_angle;
        glmquat current_orientation = body2->orientationLW * glm::inverse(body1->orientationLW);
        m_init_orientation_inv = glm::inverse(current_orientation);
        m_limit_active = true;
    }

    void disableLimit() noexcept { m_limit_active = false; }

    void enableMotor(real motor_speed, real max_force) {
        assert(max_force > 0.0_real);
        m_fmotor = motor_speed;
        m_fmotor_max = max_force;
        m_motor_active = true;
    }

    void disableMotor() noexcept {
        m_motor_active = false;
        m_fmotor = 0.0_real;
        m_fmotor_max = 0.0_real;
    }

    void setUp(real dt) override {
        m_ballsocket->setUp(dt);

        m_axis1_world = safe_normalize(body1->model * glmvec4(m_rot_axis_body1, 0.0_real));
        m_axis2_world = safe_normalize(body2->model * glmvec4(m_rot_axis_body2, 0.0_real));

        if (m_limit_active) {
            glmquat current_orientation = body2->orientationLW * glm::inverse(body1->orientationLW);
            glmquat diff_orientation = safe_normalize(current_orientation * m_init_orientation_inv);

            glmvec3 rel_rot_axis(diff_orientation.x, diff_orientation.y, diff_orientation.z);
            real w = diff_orientation.w;
            if (glm::dot(rel_rot_axis, m_axis1_world) < 0) w = -w;

            real theta = std::remainder(2.0_real * std::atan2(glm::length(rel_rot_axis), w), pi2);

            if (theta > m_limit_max) {
                if (std::abs(std::remainder(theta - m_limit_max, pi2)) >
                    std::abs(std::remainder(theta - m_limit_min, pi2))) {
                    theta -= pi2;
                }
            } else if (theta < m_limit_min) {
                if (std::abs(std::remainder(m_limit_max - theta, pi2)) <
                    std::abs(std::remainder(m_limit_min - theta, pi2))) {
                    theta += pi2;
                }
            }

            m_bias_limit_min = (m_bias_factor_limit / dt) * (theta - m_limit_min);
            m_bias_limit_max = (m_bias_factor_limit / dt) * (m_limit_max - theta);
            m_theta = theta;
            m_inv_constraint_mass_limit = getMotorAndLimitMass();
        }

        if (m_motor_active) {
            real speed_projection = glm::dot(body2->angular_velocityW - body1->angular_velocityW, m_axis1_world);
            m_offset_motor = speed_projection + m_fmotor;
            m_inv_constraint_mass_motor = getMotorAndLimitMass();
        }

        glmvec3 b1 = geometry::orthoUnitVector(m_axis2_world);
        glmvec3 c1 = safe_normalize(glm::cross(m_axis2_world, b1));

        m_offset_rotation = glmvec2{glm::dot(m_axis1_world, b1), glm::dot(m_axis1_world, c1)};
        m_bias_rotation = (m_bias_factor_rot / dt) * m_offset_rotation;

        m_bCa = glm::cross(b1, m_axis1_world);
        m_cCa = glm::cross(c1, m_axis1_world);

        real a = glm::dot(m_bCa * body1->inertia_invW, m_bCa) +
                glm::dot(m_bCa * body2->inertia_invW, m_bCa);
        real b = glm::dot(m_bCa * body1->inertia_invW, m_cCa) +
                glm::dot(m_bCa * body2->inertia_invW, m_cCa);
        real c = glm::dot(m_cCa * body1->inertia_invW, m_bCa) +
                glm::dot(m_cCa * body2->inertia_invW, m_bCa);
        real d = glm::dot(m_cCa * body1->inertia_invW, m_cCa) +
                glm::dot(m_cCa * body2->inertia_invW, m_cCa);

        glmmat2 constraint_mass(a, c, b, d);
        real det = glm::determinant(constraint_mass);
        m_inv_constraint_mass_rot = (det < epsilon) ? glmmat2{0} : glm::inverse(constraint_mass);
    }

    void solveVelocity() override {
        // Handle angle limits
        if (m_limit_active) {
            if (m_theta < m_limit_min) {
                glmvec3 j2 = -m_axis1_world;
                glmvec3 j4 = m_axis1_world;

                real jv = glm::dot(m_axis1_world, -body1->angular_velocityW + body2->angular_velocityW);
                real lambda = m_inv_constraint_mass_limit * (-jv - m_bias_limit_min);

                glmvec3 impulse1 = j2 * lambda;
                glmvec3 impulse2 = j4 * lambda;

                body1->angular_velocityW += body1_factor * body1->inertia_invW * impulse1;
                body2->angular_velocityW += body2_factor * body2->inertia_invW * impulse2;
            }

            if (m_theta > m_limit_max) {
                glmvec3 j2 = m_axis1_world;
                glmvec3 j4 = -m_axis1_world;

                real jv = glm::dot(m_axis1_world, body1->angular_velocityW - body2->angular_velocityW);
                real lambda = m_inv_constraint_mass_limit * (-jv - m_bias_limit_max);

                glmvec3 impulse1 = j2 * lambda;
                glmvec3 impulse2 = j4 * lambda;

                body1->angular_velocityW += body1_factor * body1->inertia_invW * impulse1;
                body2->angular_velocityW += body2_factor * body2->inertia_invW * impulse2;
            }
        }

        // Handle motor
        if (m_motor_active) {
            glmvec3 j2 = m_axis1_world;
            glmvec3 j4 = -m_axis1_world;

            real jv = glm::dot(m_axis1_world, -body2->angular_velocityW + body1->angular_velocityW);
            real bias = m_fmotor;
            real lambda = m_inv_constraint_mass_motor * (-jv - bias);
            lambda = std::clamp(lambda, -m_fmotor_max, m_fmotor_max);

            glmvec3 impulse1 = j2 * lambda;
            glmvec3 impulse2 = j4 * lambda;

            body1->angular_velocityW += m_body1_motor_factor * body1_factor * body1->inertia_invW * impulse1;
            body2->angular_velocityW += m_body2_motor_factor * body2_factor * body2->inertia_invW * impulse2;
        }

        // Solve ball-socket constraint
        m_ballsocket->solveVelocity();

        // Solve rotation constraint
        glmvec2 abs_offset = glm::abs(m_offset_rotation);
        if (abs_offset.x > epsilon || abs_offset.y > epsilon) {
            glmvec3 j12 = -m_bCa;
            glmvec3 j22 = -m_cCa;
            glmvec3 j14 = m_bCa;
            glmvec3 j24 = m_cCa;

            glmvec2 jv{glm::dot(j12, body1->angular_velocityW) + glm::dot(j14, body2->angular_velocityW),
                      glm::dot(j22, body1->angular_velocityW) + glm::dot(j24, body2->angular_velocityW)};

            glmvec2 lambda = m_inv_constraint_mass_rot * (-jv - m_bias_rotation);

            glmvec3 impulse1 = j12 * lambda.x + j22 * lambda.y;
            glmvec3 impulse2 = j14 * lambda.x + j24 * lambda.y;

            body1->angular_velocityW += body1_factor * body1->inertia_invW * impulse1;
            body2->angular_velocityW += body2_factor * body2->inertia_invW * impulse2;
        }
    }
};

//-------------------------------------------------------------------------------------------------------------
// Fixed Joint

class FixedJoint : public Constraint {
    std::shared_ptr<BallSocketJoint> m_ballsocket;
    real m_bias_factor_trans = 0.2_real;
    real m_bias_factor_rot = 0.1_real;

    glmquat m_init_orientation_inv;
    glmmat3 m_inv_constraint_mass_rot{0};
    glmvec3 m_bias_rot{0};

public:
    FixedJoint(std::shared_ptr<Body> body1, std::shared_ptr<Body> body2, glmvec3 anchor)
        : Constraint{body1, body2} {

        m_ballsocket = std::make_shared<BallSocketJoint>(body1, body2, anchor);
        m_ballsocket->setBiasFactor(m_bias_factor_trans);

        m_init_orientation_inv = glm::inverse(body2->orientationLW) * body1->orientationLW;
    }

    void setTranslationBias(real bias) noexcept {
        m_bias_factor_trans = bias;
        m_ballsocket->setBiasFactor(bias);
    }

    void setRotationBias(real bias) noexcept { m_bias_factor_rot = bias; }

    void setUp(real dt) override {
        m_ballsocket->setUp(dt);

        glmmat3 constraint_mass_rot = body1->inertia_invW + body2->inertia_invW;
        real det = glm::determinant(constraint_mass_rot);
        m_inv_constraint_mass_rot = (det < epsilon) ? glmmat3{0} : glm::inverse(constraint_mass_rot);

        glmquat offset = body2->orientationLW * m_init_orientation_inv * glm::inverse(body1->orientationLW);
        m_bias_rot = (m_bias_factor_rot / dt) * 2.0_real * glmvec3(offset.x, offset.y, offset.z);
    }

    void solveVelocity() override {
        m_ballsocket->solveVelocity();

        glmvec3 jv = body2->angular_velocityW - body1->angular_velocityW;
        glmvec3 lambda = m_inv_constraint_mass_rot * (-jv - m_bias_rot);

        glmvec3 impulse1 = -lambda;
        glmvec3 impulse2 = lambda;

        body1->angular_velocityW += body1_factor * body1->inertia_invW * impulse1;
        body2->angular_velocityW += body2_factor * body2->inertia_invW * impulse2;
    }
};

//-------------------------------------------------------------------------------------------------------------
// Slider Joint

class SliderJoint : public Constraint {
    real m_bias_factor_trans = 0.2_real;
    real m_bias_factor_rot = 0.2_real;
    real m_bias_factor_limit = 0.1_real;

    bool m_limit_active = false;
    real m_limit_min = -std::numeric_limits<real>::max();
    real m_limit_max = std::numeric_limits<real>::max();

    bool m_motor_active = false;
    real m_fmotor = 0.0_real;
    real m_fmotor_max = 0.0_real;
    bool m_body1_motor_factor = true;
    bool m_body2_motor_factor = true;

    glmvec3 m_anchor_world{0};
    glmvec3 m_anchor_body1;
    glmvec3 m_anchor_body2;
    glmvec3 m_axis_world{0};
    glmvec3 m_axis_body1{0};
    glmquat m_init_orientation_inv;

    // Pre-computed values
    glmmat2 m_inv_constraint_mass_trans{0};
    glmvec2 m_bias_trans{0};
    glmvec3 m_r1{0};
    glmvec3 m_r2{0};
    glmvec3 m_axis_body1_w{0};
    glmvec3 m_anchor_diff{0};

    glmvec3 m_j11{0}, m_j12{0}, m_j13{0}, m_j14{0};
    glmvec3 m_j21{0}, m_j22{0}, m_j23{0}, m_j24{0};

    glmmat3 m_inv_constraint_mass_rot{0};
    glmvec3 m_bias_rot{0};

    real m_inv_constraint_mass_limit = 0;
    real m_bias_limit_min = 0;
    real m_bias_limit_max = 0;
    real m_current_distance = 0;
    glmvec3 m_r1_anchor_axis{0};
    glmvec3 m_r2_axis{0};

    real m_inv_constraint_mass_motor = 0;
    real m_offset_motor = 0;

public:
    SliderJoint(std::shared_ptr<Body> body1, std::shared_ptr<Body> body2,
                glmvec3 anchor, glmvec3 axis)
        : Constraint{body1, body2}, m_anchor_world{anchor}, m_axis_world{safe_normalize(axis)} {

        m_anchor_body1 = body1->model_inv * glmvec4(m_anchor_world, 1.0_real);
        m_anchor_body2 = body2->model_inv * glmvec4(m_anchor_world, 1.0_real);
        m_axis_body1 = safe_normalize(body1->model_inv * glmvec4(m_axis_world, 0.0_real));
        m_init_orientation_inv = glm::inverse(body2->orientationLW) * body1->orientationLW;
    }

    void setTranslationBias(real bias) noexcept { m_bias_factor_trans = bias; }
    void setRotationBias(real bias) noexcept { m_bias_factor_rot = bias; }
    void setLimitBias(real bias) noexcept { m_bias_factor_limit = bias; }

    void enableLimit(real min_distance, real max_distance) {
        assert(min_distance < max_distance && min_distance <= 0.0_real && max_distance >= 0.0_real);
        m_limit_min = min_distance;
        m_limit_max = max_distance;
        m_limit_active = true;
    }

    void disableLimit() noexcept { m_limit_active = false; }

    void setBody1MotorEnabled(bool enabled) noexcept { m_body1_motor_factor = enabled; }
    void setBody2MotorEnabled(bool enabled) noexcept { m_body2_motor_factor = enabled; }

    void enableMotor(real motor_speed, real max_force) {
        assert(max_force > 0.0_real);
        m_fmotor = motor_speed;
        m_fmotor_max = max_force;
        m_motor_active = true;
    }

    void disableMotor() noexcept {
        m_motor_active = false;
        m_fmotor = 0.0_real;
        m_fmotor_max = 0.0_real;
    }

    void setUp(real dt) override {
        glmvec3 n1 = geometry::orthoUnitVector(m_axis_body1_w);
        glmvec3 n2 = safe_normalize(glm::cross(m_axis_body1_w, n1));

        glmvec3 anchor1 = body1->model * glmvec4(m_anchor_body1, 1.0_real);
        glmvec3 anchor2 = body2->model * glmvec4(m_anchor_body2, 1.0_real);

        m_r1 = anchor1 - body1->positionW;
        m_r2 = anchor2 - body2->positionW;
        m_anchor_diff = anchor2 - anchor1;

        m_axis_body1_w = safe_normalize(body1->model * glmvec4(m_axis_body1, 0.0_real));

        glmvec2 offset_trans{glm::dot(m_anchor_diff, n1), glm::dot(m_anchor_diff, n2)};
        m_bias_trans = (m_bias_factor_trans / dt) * offset_trans;

        glmvec3 r1_anchor_diff = m_r1 + m_anchor_diff;
        glmvec3 r1_anchor_n1 = glm::cross(r1_anchor_diff, n1);
        glmvec3 r1_anchor_n2 = glm::cross(r1_anchor_diff, n2);
        glmvec3 r2_n1 = glm::cross(m_r2, n1);
        glmvec3 r2_n2 = glm::cross(m_r2, n2);

        m_j11 = -n1; m_j12 = -r1_anchor_n1; m_j13 = n1; m_j14 = r2_n1;
        m_j21 = -n2; m_j22 = -r1_anchor_n2; m_j23 = n2; m_j24 = r2_n2;

        real a = body1->mass_inv + body2->mass_inv +
                glm::dot(r1_anchor_n1, body1->inertia_invW * r1_anchor_n1) +
                glm::dot(r2_n1, body2->inertia_invW * r2_n1);
        real b = glm::dot(r1_anchor_n1, body1->inertia_invW * r1_anchor_n2) +
                glm::dot(r2_n1, body2->inertia_invW * r2_n2);
        real c = glm::dot(r1_anchor_n2, body1->inertia_invW * r1_anchor_n1) +
                glm::dot(r2_n2, body2->inertia_invW * r2_n1);
        real d = body1->mass_inv + body2->mass_inv +
                glm::dot(r1_anchor_n2, body1->inertia_invW * r1_anchor_n2) +
                glm::dot(r2_n2, body2->inertia_invW * r2_n2);

        glmmat2 constraint_mass_trans(a, c, b, d);
        real det_trans = glm::determinant(constraint_mass_trans);
        m_inv_constraint_mass_trans = (det_trans < epsilon) ? glmmat2{0} : glm::inverse(constraint_mass_trans);

        glmmat3 constraint_mass_rot = body1->inertia_invW + body2->inertia_invW;
        real det_rot = glm::determinant(constraint_mass_rot);
        m_inv_constraint_mass_rot = (det_rot < epsilon) ? glmmat3{0} : glm::inverse(constraint_mass_rot);

        glmquat offset = body2->orientationLW * m_init_orientation_inv * glm::inverse(body1->orientationLW);
        m_bias_rot = (m_bias_factor_rot / dt) * 2.0_real * glmvec3(offset.x, offset.y, offset.z);

        if (m_limit_active) {
            m_r1_anchor_axis = glm::cross(r1_anchor_diff, m_axis_body1_w);
            m_r2_axis = glm::cross(m_r2, m_axis_body1_w);

            real limit_mass = body1->mass_inv + body2->mass_inv +
                             glm::dot(m_r1_anchor_axis, body1->inertia_invW * m_r1_anchor_axis) +
                             glm::dot(m_r2_axis, body2->inertia_invW * m_r2_axis);
            m_inv_constraint_mass_limit = (limit_mass < epsilon) ? 0.0_real : 1.0_real / limit_mass;

            m_current_distance = glm::dot(m_anchor_diff, m_axis_body1_w);
            m_bias_limit_min = (m_bias_factor_limit / dt) * (m_current_distance - m_limit_min);
            m_bias_limit_max = (m_bias_factor_limit / dt) * (m_limit_max - m_current_distance);
        }

        if (m_motor_active) {
            m_inv_constraint_mass_motor = body1->mass_inv + body2->mass_inv;
            m_offset_motor = glm::dot(m_axis_body1_w, body1->linear_velocityW - body2->linear_velocityW) + m_fmotor;
        }
    }

    void solveVelocity() override {
        // Handle distance limits
        if (m_limit_active) {
            if (m_current_distance < m_limit_min) {
                glmvec3 j1 = -m_axis_body1_w;
                glmvec3 j2 = -m_r1_anchor_axis;
                glmvec3 j3 = m_axis_body1_w;
                glmvec3 j4 = m_r2_axis;

                real jv = glm::dot(j1, body1->linear_velocityW) +
                         glm::dot(j2, body1->angular_velocityW) +
                         glm::dot(j3, body2->linear_velocityW) +
                         glm::dot(j4, body2->angular_velocityW);
                real lambda = m_inv_constraint_mass_limit * (-jv - m_bias_limit_min);

                glmvec3 impulse1 = j1 * lambda;
                glmvec3 impulse2 = j2 * lambda;
                glmvec3 impulse3 = j3 * lambda;
                glmvec3 impulse4 = j4 * lambda;

                body1->linear_velocityW += body1->mass_inv * impulse1;
                body1->angular_velocityW += body1_factor * body1->inertia_invW * impulse2;
                body2->linear_velocityW += body2->mass_inv * impulse3;
                body2->angular_velocityW += body2_factor * body2->inertia_invW * impulse4;
            }

            if (m_current_distance > m_limit_max) {
                glmvec3 j1 = m_axis_body1_w;
                glmvec3 j2 = m_r1_anchor_axis;
                glmvec3 j3 = -m_axis_body1_w;
                glmvec3 j4 = -m_r2_axis;

                real jv = glm::dot(j1, body1->linear_velocityW) +
                         glm::dot(j2, body1->angular_velocityW) +
                         glm::dot(j3, body2->linear_velocityW) +
                         glm::dot(j4, body2->angular_velocityW);
                real lambda = m_inv_constraint_mass_limit * (-jv - m_bias_limit_max);

                glmvec3 impulse1 = j1 * lambda;
                glmvec3 impulse2 = j2 * lambda;
                glmvec3 impulse3 = j3 * lambda;
                glmvec3 impulse4 = j4 * lambda;

                body1->linear_velocityW += body1->mass_inv * impulse1;
                body1->angular_velocityW += body1_factor * body1->inertia_invW * impulse2;
                body2->linear_velocityW += body2->mass_inv * impulse3;
                body2->angular_velocityW += body2_factor * body2->inertia_invW * impulse4;
            }
        }

        // Handle motor
        if (m_motor_active && std::abs(m_offset_motor) > 0.0_real) {
            glmvec3 j1 = m_axis_body1_w;
            glmvec3 j3 = -m_axis_body1_w;

            real jv = glm::dot(m_axis_body1_w, body1->linear_velocityW - body2->linear_velocityW);
            real bias = m_fmotor;
            real lambda = m_inv_constraint_mass_motor * (-jv - bias);
            lambda = std::clamp(lambda, -m_fmotor_max, m_fmotor_max);

            glmvec3 impulse1 = j1 * lambda;
            glmvec3 impulse2 = j3 * lambda;

            body1->linear_velocityW += m_body1_motor_factor * body1->mass_inv * impulse1;
            body2->linear_velocityW += m_body2_motor_factor * body2->mass_inv * impulse2;
        }

        // Handle translation constraint
        glmvec3 abs_offset = glm::abs(m_anchor_diff);
        if (abs_offset.x > epsilon || abs_offset.y > epsilon || abs_offset.z > epsilon) {
            glmvec2 jv_trans{
                glm::dot(m_j11, body1->linear_velocityW) + glm::dot(m_j12, body1->angular_velocityW) +
                glm::dot(m_j13, body2->linear_velocityW) + glm::dot(m_j14, body2->angular_velocityW),
                glm::dot(m_j21, body1->linear_velocityW) + glm::dot(m_j22, body1->angular_velocityW) +
                glm::dot(m_j23, body2->linear_velocityW) + glm::dot(m_j24, body2->angular_velocityW)
            };

            glmvec2 lambda_trans = m_inv_constraint_mass_trans * (-jv_trans - m_bias_trans);

            glmvec3 impulse1 = m_j11 * lambda_trans.x + m_j21 * lambda_trans.y;
            glmvec3 impulse2 = m_j12 * lambda_trans.x + m_j22 * lambda_trans.y;
            glmvec3 impulse3 = m_j13 * lambda_trans.x + m_j23 * lambda_trans.y;
            glmvec3 impulse4 = m_j14 * lambda_trans.x + m_j24 * lambda_trans.y;

            body1->linear_velocityW += body1->mass_inv * impulse1;
            body1->angular_velocityW += body1_factor * body1->inertia_invW * impulse2;
            body2->linear_velocityW += body2->mass_inv * impulse3;
            body2->angular_velocityW += body2_factor * body2->inertia_invW * impulse4;
        }

        // Handle rotation constraint
        glmvec3 jv_rot = body2->angular_velocityW - body1->angular_velocityW;
        glmvec3 lambda_rot = m_inv_constraint_mass_rot * (-jv_rot - m_bias_rot);

        glmvec3 impulse1_rot = -lambda_rot;
        glmvec3 impulse2_rot = lambda_rot;

        body1->angular_velocityW += body1_factor * body1->inertia_invW * impulse1_rot;
        body2->angular_velocityW += body2_factor * body2->inertia_invW * impulse2_rot;
    }
};

} // namespace vpe
