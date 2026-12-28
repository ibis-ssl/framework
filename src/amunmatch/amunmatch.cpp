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

#include "amun/amunclient.h"
#include "config/config.h"
#include "core/sslprotocols.h"
#include "matchrunner.h"

#include <QCommandLineParser>
#include <QCoreApplication>
#include <QFileInfo>
#include <clocale>
#include <iostream>

static int parseNumber(const QCommandLineParser &parser, const QCommandLineOption &option, int min, int max)
{
    bool ok = false;
    const int value = parser.value(option).toInt(&ok);
    if (!ok || value < min || value > max) {
        std::cerr << "Invalid value for --" << option.names().first().toStdString() << ": "
                  << parser.value(option).toStdString() << std::endl;
        exit(1);
    }
    return value;
}

int main(int argc, char *argv[])
{
    QCoreApplication app(argc, argv);
    app.setApplicationName("Amun-Match");
    app.setOrganizationName("ER-Force");

    std::setlocale(LC_NUMERIC, "C");

    QCommandLineParser parser;
    parser.setApplicationDescription("Plays the blue team against an external simulator and game controller, without a GUI");
    parser.addHelpOption();
    parser.addPositionalArgument("strategy_file", "Strategy init script, defaults to GLaDOS", "[strategy_file]");

    const QCommandLineOption entryPoint("entrypoint", "Entrypoint of the strategy", "name", " main");
    const QCommandLineOption visionPort("vision-port", "SSL vision port", "port", QString::number(SSL_SIMULATED_VISION_PORT));
    const QCommandLineOption refereePort("referee-port", "Game controller port", "port", QString::number(SSL_GAME_CONTROLLER_PORT));
    const QCommandLineOption simulatorHost("simulator-host", "Numeric address of the simulator", "address", "127.0.0.1");
    const QCommandLineOption bluePort("simulator-blue-port", "Simulator port for commands to the blue team", "port",
                                      QString::number(SSL_SIMULATION_CONTROL_BLUE_PORT));
    const QCommandLineOption robotGeneration("robot-generation", "Robot specs, loaded from the config directory", "file", "generation_2020");
    const QCommandLineOption ballModel("ball-model", "Ball model, loaded from the config directory", "file", "simulator");
    // same default as Ra
    const QCommandLineOption radioDelay("radio-delay", "Delay until a robot acts on a command, in ms", "ms", "34");
    parser.addOptions({entryPoint, visionPort, refereePort, simulatorHost, bluePort, robotGeneration, ballModel, radioDelay});
    parser.process(app);

    const QStringList args = parser.positionalArguments();
    if (args.size() > 1) {
        parser.showHelp(1);
    }
    const QString script = args.isEmpty() ? QString(ERFORCE_STRATEGYDIR) + "typescript/glados/init.ts" : args.first();

    MatchConfig config;
    config.initScript = QFileInfo(script).absoluteFilePath();
    config.entryPoint = parser.value(entryPoint);
    config.robotGeneration = parser.value(robotGeneration);
    config.ballModel = parser.value(ballModel);
    config.simulatorHost = parser.value(simulatorHost);
    config.visionPort = parseNumber(parser, visionPort, 1, 65535);
    config.refereePort = parseNumber(parser, refereePort, 1, 65535);
    config.simulatorControlPort = SSL_SIMULATION_CONTROL_PORT;
    config.simulatorBluePort = parseNumber(parser, bluePort, 1, 65535);
    config.simulatorYellowPort = SSL_SIMULATION_CONTROL_YELLOW_PORT;
    config.radioDelayMs = parseNumber(parser, radioDelay, 0, 1000);

    AmunClient amun;
    amun.start(false);

    MatchRunner runner(config);
    QObject::connect(&runner, &MatchRunner::sendCommand, &amun, &AmunClient::sendCommand);
    QObject::connect(&amun, &AmunClient::gotStatus, &runner, &MatchRunner::handleStatus);
    if (!runner.start()) {
        return 1;
    }

    return app.exec();
}
