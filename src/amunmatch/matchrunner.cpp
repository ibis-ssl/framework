/***************************************************************************
 *   Copyright 2026 ibis-ssl                                               *
 *                                                                         *
 *   This program is free software: you can redistribute it and/or modify  *
 *   it under the terms of the GNU General Public License as published by  *
 *   the Free Software Foundation, either version 3 of the License, or     *
 *   any later version.                                                    *
 *                                                                         *
 *   This program is distributed in the hope that it will be useful,       *
 *   but WITHOUT ANY WARRANTY; without even the implied warranty of        *
 *   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the         *
 *   GNU General Public License for more details.                          *
 *                                                                         *
 *   You should have received a copy of the GNU General Public License     *
 *   along with this program.  If not, see <http://www.gnu.org/licenses/>. *
 ***************************************************************************/

#include "matchrunner.h"

#include "core/configuration.h"
#include "testtools/testtools.h"

#include <QCoreApplication>
#include <iostream>

static constexpr int MAX_ROBOT_ID = 15;
static constexpr qint64 SUMMARY_INTERVAL_MS = 10 * 1000;
// A single crash is survivable as the strategy gets reloaded, a crash loop is not
static constexpr qint64 CRASH_WINDOW_MS = 60 * 1000;
static constexpr int MAX_CRASHES_IN_WINDOW = 10;

MatchRunner::MatchRunner(const MatchConfig &config, QObject *parent) :
    QObject(parent),
    m_config(config)
{
    m_elapsed.start();
    m_lastSummary.start();
}

bool MatchRunner::start()
{
    robot::Generation generation;
    world::BallModel ballModel;
    if (!loadConfiguration("robots/" + m_config.robotGeneration, &generation, true)
            || !loadConfiguration("field-properties/" + m_config.ballModel, &ballModel, false)) {
        return false;
    }

    // configure everything before loading the strategy, as changing the team causes a reload
    Command setup(new amun::Command);
    setup->mutable_simulator()->set_enable(false);
    setup->mutable_referee()->set_active(false);
    setup->mutable_amun()->set_vision_port(m_config.visionPort);
    setup->mutable_amun()->set_referee_port(m_config.refereePort);
    setup->mutable_tracking()->mutable_ball_model()->CopyFrom(ballModel);
    setup->mutable_tracking()->set_radio_command_delay(m_config.radioDelayMs * 1000LL * 1000LL);

    auto *transceiver = setup->mutable_transceiver();
    transceiver->set_enable(true);
    transceiver->set_charge(true); // kick commands are dropped without this
    transceiver->set_use_network(true);
    transceiver->mutable_network_configuration()->set_host(m_config.simulatorHost.toStdString());
    transceiver->mutable_network_configuration()->set_port(m_config.simulatorControlPort);
    auto *networking = transceiver->mutable_simulator_configuration();
    // the simulator is shared with the opponent, thus never reconfigure it
    networking->set_control_simulator(false);
    networking->set_control_blue(true);
    networking->set_control_yellow(false);
    networking->set_port_blue(m_config.simulatorBluePort);
    networking->set_port_yellow(m_config.simulatorYellowPort);

    for (int id = 0; id <= MAX_ROBOT_ID; ++id) {
        auto *robot = setup->mutable_set_team_blue()->add_robot();
        robot->CopyFrom(generation.default_());
        robot->set_id(id);
    }
    emit sendCommand(setup);

    Command load(new amun::Command);
    auto *strategy = load->mutable_strategy_blue();
    strategy->set_enable_debug(false);
    strategy->set_performance_mode(true);
    strategy->set_auto_reload(true);
    strategy->mutable_load()->set_filename(m_config.initScript.toStdString());
    strategy->mutable_load()->set_entry_point(m_config.entryPoint.toStdString());
    emit sendCommand(load);
    return true;
}

void MatchRunner::handleStatus(const Status &status)
{
    for (const auto &debug : status->debug()) {
        if (debug.source() == amun::StrategyBlue || debug.source() == amun::NetworkTransceiver) {
            int ignoredExitCode = 0;
            TestTools::dumpLog(debug, ignoredExitCode);
        }
    }

    if (status->has_amun_state() && status->amun_state().has_port_bind_error()) {
        const auto port = status->amun_state().port_bind_error().port();
        // the default port is used until the configured one is applied
        if (port == m_config.visionPort) {
            abortMatch(QString("Could not bind vision port %1").arg(port));
            return;
        }
    }

    if (status->has_transceiver() && status->transceiver().active() != m_transceiverActive) {
        m_transceiverActive = status->transceiver().active();
        std::cout << "[amun-match] Sending commands to the simulator "
                  << (m_transceiverActive ? "works again" : "failed") << std::endl;
    }

    if (status->has_status_strategy()
            && status->status_strategy().type() == amun::StatusStrategyWrapper::BLUE) {
        handleStrategyState(status->status_strategy().status());
    }

    if (status->has_world_state() && status->has_game_state()
            && m_lastSummary.elapsed() >= SUMMARY_INTERVAL_MS) {
        m_lastSummary.restart();
        printSummary(*status);
    }
}

void MatchRunner::handleStrategyState(const amun::StatusStrategy &strategy)
{
    if (strategy.state() == amun::StatusStrategy::RUNNING) {
        const QString entryPoint = QString::fromStdString(strategy.current_entry_point());
        if (entryPoint != m_config.entryPoint) {
            TestTools::dumpEntrypoints(strategy);
            abortMatch(QString("Invalid entrypoint '%1'").arg(m_config.entryPoint));
            return;
        }
        m_wasRunning = true;
    } else if (strategy.state() == amun::StatusStrategy::FAILED) {
        if (!m_wasRunning) {
            abortMatch("Could not load the strategy");
            return;
        }
        handleCrash();
    }
}

void MatchRunner::handleCrash()
{
    const qint64 now = m_elapsed.elapsed();
    m_crashCount++;
    m_recentCrashes.append(now);
    while (now - m_recentCrashes.first() > CRASH_WINDOW_MS) {
        m_recentCrashes.removeFirst();
    }
    std::cout << "[amun-match] Strategy crashed (" << m_crashCount << " in total), reloading" << std::endl;
    if (m_recentCrashes.size() >= MAX_CRASHES_IN_WINDOW) {
        abortMatch("The strategy keeps crashing");
    }
}

void MatchRunner::printSummary(const amun::Status &status)
{
    const auto &world = status.world_state();
    const auto &game = status.game_state();
    std::cout << "[amun-match] blue: '" << game.blue().name() << "' " << world.blue_size()
              << " robots, yellow: '" << game.yellow().name() << "' " << world.yellow_size()
              << " robots, ball: " << (world.has_ball() ? "visible" : "missing")
              << ", state: " << amun::GameState::State_Name(game.state())
              << ", crashes: " << m_crashCount << std::endl;
}

void MatchRunner::abortMatch(const QString &reason)
{
    std::cerr << "[amun-match] " << reason.toStdString() << std::endl;
    QCoreApplication::exit(1);
}
