/****************************************************************************
 *   Copyright 2026 ibis-ssl                                                *
 *   Robotics Erlangen e.V.                                                 *
 *   http://www.robotics-erlangen.de/                                       *
 *   info@robotics-erlangen.de                                              *
 *                                                                          *
 *   This program is free software: you can redistribute it and/or modify   *
 *   it under the terms of the GNU General Public License as published by   *
 *   the Free Software Foundation, either version 3 of the License, or      *
 *   any later version.                                                     *
 *                                                                          *
 *   This program is distributed in the hope that it will be useful,        *
 *   but WITHOUT ANY WARRANTY; without even the implied warranty of         *
 *   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the          *
 *   GNU General Public License for more details.                           *
 *                                                                          *
 *   You should have received a copy of the GNU General Public License      *
 *   along with this program.  If not, see <http://www.gnu.org/licenses/>.  *
 ***************************************************************************/

#include "../../simulator/ibis_protocol.h"

#include <array>
#include <gtest/gtest.h>

namespace {

using Packet = std::array<uint8_t, 128>;
constexpr float YawRad = static_cast<float>(M_PI / 2.0);

// Fixed byte fixtures for 90 degrees, ball present, (1.5, -2.25) m,
// (0.5, -1.25) m/s, check 0x31 and TX cycle 0xa6. The common fixture's
// CRC was calculated separately over the literal bytes at offsets 3..127.
constexpr Packet LegacyPacket = {
    0xab, 0xea, 0x0a, 0x31, 0x00, 0x00, 0xb4, 0x42, 0x00, 0x00, 0xc0, 0x41, 0x01, 0x01, 0xa6, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x19, 0x19, 0x19,
    0x19, 0x19, 0x19, 0x19, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x48, 0x43, 0x00, 0x00, 0xc0, 0x3f,
    0x00, 0x00, 0x10, 0xc0, 0x00, 0x00, 0x00, 0x3f, 0x00, 0x00, 0xa0, 0xbf, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
};
constexpr Packet CommonPacket = {
    0xab, 0xea, 0x7a, 0x31, 0xa6, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xb4,
    0x42, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xc0, 0x41, 0x00, 0x19, 0x19, 0x19,
    0x00, 0x00, 0x48, 0x43, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x19, 0x19, 0x19, 0x19,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x7f, 0xff, 0x7f, 0xff, 0x7f, 0xff, 0x7f, 0xff, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0xc0, 0x3f, 0x00, 0x00, 0x10, 0xc0, 0x00, 0x00, 0x00, 0x3f, 0x00, 0x00, 0xa0, 0xbf,
};

Packet buildPacket(IbisFeedbackFormat format, IbisFeedbackCounters& counters, bool ball = true)
{
    Packet packet;
    packet.fill(0xff);
    ibisBuildFeedbackPacket(packet.data(), format, counters, YawRad, ball,
                            1.5f, -2.25f, 0.5f, -1.25f);
    return packet;
}

} // namespace

TEST(IbisFeedback, SelectsCommonByDefaultAndRejectsUnknownNames)
{
    EXPECT_EQ(ibisParseFeedbackFormat(IBIS_DEFAULT_FEEDBACK_FORMAT_NAME), IbisFeedbackFormat::Common);
    EXPECT_EQ(ibisParseFeedbackFormat("common"), IbisFeedbackFormat::Common);
    EXPECT_EQ(ibisParseFeedbackFormat("legacy"), IbisFeedbackFormat::Legacy);
    EXPECT_FALSE(ibisParseFeedbackFormat(""));
    EXPECT_FALSE(ibisParseFeedbackFormat("commmon"));
}

TEST(IbisFeedback, EncodesBothLayoutsForTheSameInput)
{
    IbisFeedbackCounters before{0x31, 0xa6};
    EXPECT_EQ(buildPacket(IbisFeedbackFormat::Legacy, before), LegacyPacket);

    IbisFeedbackCounters candidate{0x31, 0xa6};
    const auto format = ibisParseFeedbackFormat(IBIS_DEFAULT_FEEDBACK_FORMAT_NAME);
    ASSERT_TRUE(format);
    EXPECT_EQ(buildPacket(*format, candidate), CommonPacket);

    IbisFeedbackCounters restored{0x31, 0xa6};
    EXPECT_EQ(buildPacket(IbisFeedbackFormat::Legacy, restored), LegacyPacket);
}

TEST(IbisFeedback, CrcCoversTheWholeCommonPayload)
{
    constexpr uint8_t check[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    EXPECT_EQ(ibisFeedbackCrc8Atm(check, sizeof(check)), 0xf4);

    for (const auto index : {3, 127}) {
        auto corrupt = CommonPacket;
        corrupt[index] ^= 0x01;
        EXPECT_NE(ibisFeedbackCrc8Atm(corrupt.data() + 3, 125), CommonPacket[2]);
    }
}

TEST(IbisFeedback, CountersAdvanceAndWrapPerRobot)
{
    for (const auto format : {IbisFeedbackFormat::Common, IbisFeedbackFormat::Legacy}) {
        const int txCycleOffset = format == IbisFeedbackFormat::Common ? 4 : 14;
        const int ballOffset = format == IbisFeedbackFormat::Common ? 17 : 12;
        IbisFeedbackCounters first{0xff, 0xfe};
        IbisFeedbackCounters second{};
        const auto before = buildPacket(format, first);
        const auto otherRobot = buildPacket(format, second, false);
        const auto wrappedCheck = buildPacket(format, first);
        const auto wrappedBoth = buildPacket(format, first);

        EXPECT_EQ(before[3], 0xff);
        EXPECT_EQ(before[txCycleOffset], 0xfe);
        EXPECT_EQ(otherRobot[3], 0x00);
        EXPECT_EQ(otherRobot[txCycleOffset], 0x00);
        EXPECT_EQ(otherRobot[ballOffset], 0x00);
        EXPECT_EQ(otherRobot[ballOffset + 1], 0x00);
        EXPECT_EQ(wrappedCheck[3], 0x00);
        EXPECT_EQ(wrappedCheck[txCycleOffset], 0xff);
        EXPECT_EQ(wrappedBoth[3], 0x01);
        EXPECT_EQ(wrappedBoth[txCycleOffset], 0x00);
    }
}
