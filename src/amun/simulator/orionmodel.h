/***************************************************************************
 *   Response model of the ibis "Orion" robot for simulator-cli.           *
 *                                                                         *
 *   This program is free software: you can redistribute it and/or modify  *
 *   it under the terms of the GNU General Public License as published by  *
 *   the Free Software Foundation, either version 3 of the License, or     *
 *   any later version.                                                    *
 ***************************************************************************/

#ifndef ORIONMODEL_H
#define ORIONMODEL_H

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

// Two stages, both in the robot frame (x = forward, y = left), SI units:
//
//   OrionMainControl  the STM32 main board: slip gains, acceleration ramp, heading control
//                     (robots: orion/main/Core/Src/{robot_control,control_speed,control_theta}.c)
//   OrionPlant        wheels, floor and body: what the robot actually does with that reference
//
// The plant is phenomenological. Its parameters are fitted to the recorded motion of robot 8,
// see docs/robot-side-position-control.md. No Qt and no Bullet here, so it can be unit tested.
namespace orion {

constexpr double MAIN_DT = 1.0 / 500.0; // MAIN_LOOP_CYCLE

struct Vec2 {
    double x = 0.0;
    double y = 0.0;
};

inline double norm(const Vec2 &v) { return std::hypot(v.x, v.y); }

inline Vec2 rotate(const Vec2 &v, double angle)
{
    const double c = std::cos(angle);
    const double s = std::sin(angle);
    return {c * v.x - s * v.y, s * v.x + c * v.y};
}

struct DriveCommand {
    Vec2 globalVelocity;
    double targetYaw = 0.0;
    double accelerationLimit = 0.0;
    double angularVelocityLimit = 0.0;
};

class OrionMainControl {
public:
    // Advances the 500 Hz loop by dt. yaw is the current heading.
    void step(const DriveCommand &command, double yaw, double dt)
    {
        m_pending += dt;
        // the epsilon keeps a 4 ms step at exactly two cycles
        while (m_pending >= MAIN_DT - 1e-9) {
            m_pending -= MAIN_DT;
            cycle(command, yaw);
        }
    }

    // omniStopAll() path: the wheels are not driven, the ramp restarts from the actual velocity
    void reset(const Vec2 &globalVelocity)
    {
        m_globalVelocity = globalVelocity;
        m_yawRate = 0.0;
        m_pending = 0.0;
    }

    Vec2 localVelocity(double yaw) const { return rotate(m_globalVelocity, -yaw); }
    double yawRate() const { return m_yawRate; }

private:
    void cycle(const DriveCommand &command, double yaw)
    {
        // setLocalTargetSpeed()
        Vec2 target = rotate(command.globalVelocity, -yaw);
        target.x *= 1.1;
        target.y *= 1.3;

        // setTargetAccel()
        const double limit = (command.accelerationLimit < 3.0 || command.accelerationLimit > 20.0) ? 3.0 : command.accelerationLimit;

        // accelControl(), accelBoost(), speedControl()
        const Vec2 now = rotate(m_globalVelocity, -yaw);
        const Vec2 error{target.x - now.x, target.y - now.y};
        const double errorNorm = norm(error);
        if (errorNorm <= limit * MAIN_DT) {
            m_globalVelocity = rotate(target, yaw);
        } else {
            Vec2 accel{error.x / errorNorm * limit, error.y / errorNorm * limit};
            double boost = (std::abs(accel.x) / limit - 0.7) / 0.3 * 1.5;
            if (boost < 1.0 || boost > 2.0) {
                boost = 1.0;
            }
            accel.x *= boost;
            const Vec2 delta = rotate(accel, yaw);
            m_globalVelocity.x += delta.x * MAIN_DT;
            m_globalVelocity.y += delta.y * MAIN_DT;
        }

        // thetaControl()
        constexpr double ANGULAR_ACCEL = 8.0 * 2.0 * M_PI;
        constexpr double DEAD_ZONE = M_PI / 180.0;
        double angleError = std::remainder(command.targetYaw - yaw, 2.0 * M_PI);
        double maxStep = ANGULAR_ACCEL * MAIN_DT;
        if (std::abs(angleError) < 10.0 * M_PI / 180.0) {
            maxStep /= 2.0;
        }
        angleError = std::copysign(std::max(0.0, std::abs(angleError) - DEAD_ZONE), angleError);
        double rate = std::copysign(std::sqrt(2.0 * std::abs(angleError) * ANGULAR_ACCEL), angleError);
        const double rateLimit = std::max(0.0, command.angularVelocityLimit); // the packet field is signed
        rate = std::clamp(rate, -rateLimit, rateLimit);
        double rateStep = rate - m_yawRate;
        if (rateStep * rate > 0.0 && std::abs(rateStep) > std::abs(m_yawRate) + maxStep) {
            rateStep = std::clamp(rateStep, -maxStep, maxStep);
        }
        m_yawRate += rateStep;
    }

    Vec2 m_globalVelocity;
    double m_yawRate = 0.0;
    double m_pending = 0.0;
};

struct PlantParameters {
    double deadTime;      // [s] command to first motion
    double timeConstant;  // [s] velocity error to acceleration
    double positionGain;  // [1/s^2] the wheels also track the integrated velocity
    double maxPositionError; // [m]
    // reference to steady velocity: [forward; left] = [ff fl; lf ll] * reference
    double ff, fl, lf, ll;
    // achievable acceleration [m/s^2], approached smoothly (wheel slip)
    double speedupForward, speedupBackward, speedupSide;
    double brakeForward, brakeBackward, brakeSide; // named after the direction of travel
};

// Fitted to robot 8: identification runs of 2026-12-20 and straight runs of 2026-12-25.
constexpr PlantParameters ROBOT8_PLANT{
    0.004, 0.045, 17.97, 0.062,
    0.942, 0.090, 0.119, 0.747,
    4.50, 4.95, 3.15,
    11.6, 10.4, 4.79};

// Same robot without the sideways leak, which is specific to robot 8.
constexpr PlantParameters COMMON_PLANT{
    0.004, 0.045, 17.97, 0.062,
    0.942, 0.000, 0.000, 0.747,
    4.50, 4.95, 3.15,
    11.6, 10.4, 4.79};

class OrionPlant {
public:
    explicit OrionPlant(const PlantParameters &parameters = COMMON_PLANT) : m_p(parameters) {}

    // Returns the acceleration of the body. reference and velocity are in the robot frame.
    Vec2 step(const Vec2 &reference, const Vec2 &velocity, double dt)
    {
        const Vec2 delayed = delay(reference, dt);
        const Vec2 desired{m_p.ff * delayed.x + m_p.fl * delayed.y, m_p.lf * delayed.x + m_p.ll * delayed.y};
        const Vec2 error{desired.x - velocity.x, desired.y - velocity.y};

        m_positionError.x += error.x * dt;
        m_positionError.y += error.y * dt;
        const double positionError = norm(m_positionError);
        if (positionError > m_p.maxPositionError) {
            m_positionError.x *= m_p.maxPositionError / positionError;
            m_positionError.y *= m_p.maxPositionError / positionError;
        }

        Vec2 accel{error.x / m_p.timeConstant + m_p.positionGain * m_positionError.x,
                   error.y / m_p.timeConstant + m_p.positionGain * m_positionError.y};
        const bool braking = accel.x * velocity.x + accel.y * velocity.y < 0.0;
        double limitX;
        if (braking) {
            limitX = accel.x < 0.0 ? m_p.brakeForward : m_p.brakeBackward;
        } else {
            limitX = accel.x > 0.0 ? m_p.speedupForward : m_p.speedupBackward;
        }
        const double limitY = braking ? m_p.brakeSide : m_p.speedupSide;
        const double load = std::hypot(accel.x / limitX, accel.y / limitY);
        const double scale = 1.0 / std::sqrt(1.0 + load * load);
        accel.x *= scale;
        accel.y *= scale;
        return accel;
    }

    void reset()
    {
        m_history.fill(Vec2{});
        m_positionError = Vec2{};
    }

private:
    Vec2 delay(const Vec2 &reference, double dt)
    {
        m_head = (m_head + 1) % m_history.size();
        m_history[m_head] = reference;
        const double steps = std::min(m_p.deadTime / dt, static_cast<double>(m_history.size() - 2));
        const std::size_t whole = static_cast<std::size_t>(steps);
        const double fraction = steps - whole;
        const Vec2 &newer = m_history[(m_head + m_history.size() - whole) % m_history.size()];
        const Vec2 &older = m_history[(m_head + m_history.size() - whole - 1) % m_history.size()];
        return {newer.x + (older.x - newer.x) * fraction, newer.y + (older.y - newer.y) * fraction};
    }

    PlantParameters m_p;
    std::array<Vec2, 64> m_history{};
    std::size_t m_head = 0;
    Vec2 m_positionError;
};

} // namespace orion

#endif // ORIONMODEL_H
