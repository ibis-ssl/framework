#include "gtest/gtest.h"

#include "../../amun/simulator/orionmodel.h"
#include "../../simulator/ibis_protocol.h"

namespace {

constexpr double DT = 1.0 / 250.0;

struct Response {
    double timeTo04 = -1, timeTo12 = -1, time12Down = -1, time04Down = -1;
    double peak = 0, side = 0, distance = 0;

    double speedup() const { return 0.8 / (timeTo12 - timeTo04); }
    double brake() const { return 0.8 / (time04Down - time12Down); }
};

// Same command as scenario_test/identify_brake.py in crane: ramp up to 2 m/s, hold, ramp down
Response identify(const orion::PlantParameters &parameters, double directionDeg, double up, double down)
{
    const double direction = directionDeg * M_PI / 180;
    orion::OrionMainControl main;
    orion::OrionPlant plant(parameters);
    orion::Vec2 velocity;
    Response run;
    const double holdStart = 2.0 / up;
    const double brakeStart = holdStart + 0.15;
    for (double t = 0; t < 3.0; t += DT) {
        double speed = 0;
        if (t < holdStart) speed = up * t;
        else if (t < brakeStart) speed = 2.0;
        else speed = std::max(0.0, 2.0 - down * (t - brakeStart));
        orion::DriveCommand command;
        command.globalVelocity = {speed * std::cos(direction), speed * std::sin(direction)};
        command.accelerationLimit = 14.0;
        command.angularVelocityLimit = 3.0;
        main.step(command, 0.0, DT);
        const orion::Vec2 accel = plant.step(main.localVelocity(0.0), velocity, DT);
        velocity.x += accel.x * DT;
        velocity.y += accel.y * DT;
        const double v = orion::norm(velocity);
        run.distance += v * DT;
        run.peak = std::max(run.peak, v);
        run.side += (-velocity.x * std::sin(direction) + velocity.y * std::cos(direction)) * DT;
        if (run.timeTo04 < 0 && v >= 0.4) run.timeTo04 = t;
        if (run.timeTo12 < 0 && v >= 1.2) run.timeTo12 = t;
        if (run.timeTo12 > 0 && t > brakeStart) {
            if (run.time12Down < 0 && v <= 1.2) run.time12Down = t;
            if (run.time04Down < 0 && v <= 0.4) run.time04Down = t;
        }
    }
    return run;
}

} // namespace

TEST(OrionModel, SidewaysAccelerationIsWeaker)
{
    const Response front = identify(orion::COMMON_PLANT, 0, 8, 4);
    const Response side = identify(orion::COMMON_PLANT, 90, 8, 4);
    // robot 8 reached 4.9 m/s^2 forward and 3.4 m/s^2 sideways
    EXPECT_NEAR(front.speedup(), 4.9, 1.0);
    EXPECT_NEAR(side.speedup(), 3.4, 0.7);
    EXPECT_GT(front.speedup(), side.speedup() * 1.2);
}

TEST(OrionModel, RespondsWithLagAndComesToRest)
{
    const Response run = identify(orion::COMMON_PLANT, 0, 4, 4);
    // the command reaches 0.4 m/s after 0.1 s
    EXPECT_GT(run.timeTo04, 0.15);
    EXPECT_LT(run.timeTo04, 0.30);
    EXPECT_GT(run.time04Down, 0);
}

TEST(OrionModel, OnlyRobot8LeaksSideways)
{
    EXPECT_NEAR(identify(orion::COMMON_PLANT, 0, 4, 4).side, 0.0, 1e-6);
    const Response leaking = identify(orion::ROBOT8_PLANT, 0, 4, 4);
    EXPECT_GT(leaking.side / leaking.distance, 0.05);
    EXPECT_LT(leaking.side / leaking.distance, 0.2);
}

TEST(OrionModel, MainRampFollowsAccelerationLimitNotCallRate)
{
    // 45 degrees keeps the forward boost of the main board out of the picture
    for (const double dt : {0.001, 0.002, 0.004}) {
        orion::OrionMainControl main;
        orion::DriveCommand command;
        command.globalVelocity = {3.0 / 1.1, 3.0 / 1.3};
        command.accelerationLimit = 4.0;
        for (int i = 0; i < std::lround(0.2 / dt); i++) {
            main.step(command, 0.0, dt);
        }
        EXPECT_NEAR(orion::norm(main.localVelocity(0.0)), 0.8, 0.02) << dt;
    }
}

TEST(OrionModel, HeadingConvergesWithoutExceedingTheRateLimit)
{
    orion::OrionMainControl main;
    orion::DriveCommand command;
    command.targetYaw = 1.5;
    command.angularVelocityLimit = 10.0;
    double yaw = 0;
    for (int i = 0; i < 250; i++) {
        main.step(command, yaw, DT);
        EXPECT_LE(std::abs(main.yawRate()), 10.0 + 1e-9);
        yaw += main.yawRate() * DT;
    }
    EXPECT_NEAR(yaw, 1.5, 0.03);
}

TEST(OrionModel, KickSpeedMatchesTheMeasuredPoints)
{
    EXPECT_DOUBLE_EQ(ibisOrionKickSpeed(0.0), 0.0);
    EXPECT_NEAR(ibisOrionKickSpeed(0.15), 2.4, 0.05);
    EXPECT_GT(ibisOrionKickSpeed(0.25), 3.3);
    EXPECT_LT(ibisOrionKickSpeed(0.25), 4.1);
}

TEST(OrionModel, NegativeRateLimitStopsTheRotation)
{
    orion::OrionMainControl main;
    orion::DriveCommand command;
    command.targetYaw = 1.0;
    command.accelerationLimit = 4.0;
    command.angularVelocityLimit = -1.0;
    main.step(command, 0.0, DT);
    EXPECT_EQ(main.yawRate(), 0.0);
}
