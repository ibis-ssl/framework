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

#ifndef MATCHRUNNER_H
#define MATCHRUNNER_H

#include "protobuf/command.h"
#include "protobuf/status.h"

#include <QElapsedTimer>
#include <QList>
#include <QObject>
#include <QString>

struct MatchConfig
{
    QString initScript;
    QString entryPoint;
    QString robotGeneration;
    QString ballModel;
    QString simulatorHost;
    quint16 visionPort;
    quint16 refereePort;
    quint16 simulatorControlPort;
    quint16 simulatorBluePort;
    quint16 simulatorYellowPort;
    int radioDelayMs;
};

// Plays the blue team against an external simulator and game controller.
class MatchRunner : public QObject
{
    Q_OBJECT

public:
    explicit MatchRunner(const MatchConfig &config, QObject *parent = nullptr);

    // returns false if a configuration file could not be read
    bool start();

public slots:
    void handleStatus(const Status &status);

signals:
    void sendCommand(const Command &command);

private:
    void handleStrategyState(const amun::StatusStrategy &strategy);
    void handleCrash();
    void printSummary(const amun::Status &status);
    void abortMatch(const QString &reason);

    const MatchConfig m_config;
    bool m_wasRunning = false;
    bool m_transceiverActive = true;
    int m_crashCount = 0;
    QList<qint64> m_recentCrashes; // ms since start
    QElapsedTimer m_elapsed;
    QElapsedTimer m_lastSummary;
};

#endif // MATCHRUNNER_H
