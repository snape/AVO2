/*
 * EdgeCaseTest.cc
 * AVO2 Library
 *
 * SPDX-FileCopyrightText: 2010 University of North Carolina at Chapel Hill
 * SPDX-License-Identifier: Apache-2.0
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     https://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
 * Please send all bug reports to <geom@cs.unc.edu>.
 *
 * The authors may be contacted via:
 *
 * Jur van den Berg, Jamie Snape, Stephen J. Guy, and Dinesh Manocha
 * Dept. of Computer Science
 * 201 S. Columbia St.
 * Frederick P. Brooks, Jr. Computer Science Bldg.
 * Chapel Hill, N.C. 27599-3175
 * United States of America
 *
 * <https://gamma.cs.unc.edu/AVO/>
 */

#include <gtest/gtest.h>

#include <cmath>

#include "AVO.h"

TEST(EdgeCaseTest, ZeroPrefVelocity) {
  AVO::Simulator simulator;
  simulator.setTimeStep(0.25F);
  simulator.setAgentDefaults(15.0F, 10U, 10.0F, 1.5F, 4.0F, 2.0F, 2.0F);
  const std::size_t agent = simulator.addAgent(AVO::Vector2(3.0F, 4.0F));
  simulator.setAgentPrefVelocity(agent, AVO::Vector2(0.0F, 0.0F));

  for (int step = 0; step < 10; ++step) {
    simulator.doStep();
  }

  EXPECT_FLOAT_EQ(simulator.getAgentPosition(agent).getX(), 3.0F);
  EXPECT_FLOAT_EQ(simulator.getAgentPosition(agent).getY(), 4.0F);
  EXPECT_FLOAT_EQ(simulator.getAgentVelocity(agent).getX(), 0.0F);
  EXPECT_FLOAT_EQ(simulator.getAgentVelocity(agent).getY(), 0.0F);
}

TEST(EdgeCaseTest, CoincidentStartPositions) {
  AVO::Simulator simulator;
  simulator.setTimeStep(0.25F);
  simulator.setAgentDefaults(15.0F, 10U, 10.0F, 1.5F, 4.0F, 2.0F, 2.0F);
  const std::size_t agent0 = simulator.addAgent(AVO::Vector2(0.0F, 0.0F));
  const std::size_t agent1 = simulator.addAgent(AVO::Vector2(0.0F, 0.0F));
  simulator.setAgentPrefVelocity(agent0, AVO::Vector2(1.0F, 0.0F));
  simulator.setAgentPrefVelocity(agent1, AVO::Vector2(-1.0F, 0.0F));

  for (int step = 0; step < 20; ++step) {
    simulator.doStep();
    EXPECT_TRUE(std::isfinite(simulator.getAgentPosition(agent0).getX()));
    EXPECT_TRUE(std::isfinite(simulator.getAgentPosition(agent0).getY()));
    EXPECT_TRUE(std::isfinite(simulator.getAgentPosition(agent1).getX()));
    EXPECT_TRUE(std::isfinite(simulator.getAgentPosition(agent1).getY()));
  }

  EXPECT_GT(AVO::abs(simulator.getAgentPosition(agent0) -
                     simulator.getAgentPosition(agent1)),
            0.0F);
}

TEST(EdgeCaseTest, ZeroNeighborsOrDistance) {
  AVO::Simulator simulator;
  simulator.setTimeStep(0.25F);
  simulator.setAgentDefaults(0.0F, 0U, 10.0F, 1.5F, 4.0F, 2.0F, 2.0F);
  const std::size_t agent0 = simulator.addAgent(AVO::Vector2(-1.0F, 0.0F));
  const std::size_t agent1 = simulator.addAgent(AVO::Vector2(1.0F, 0.0F));
  simulator.setAgentPrefVelocity(agent0, AVO::Vector2(1.0F, 0.0F));
  simulator.setAgentPrefVelocity(agent1, AVO::Vector2(-1.0F, 0.0F));

  simulator.doStep();
  EXPECT_EQ(simulator.getAgentNumNeighbors(agent0), 0U);
  EXPECT_EQ(simulator.getAgentNumNeighbors(agent1), 0U);
  EXPECT_TRUE(std::isfinite(simulator.getAgentPosition(agent0).getX()));
  EXPECT_TRUE(std::isfinite(simulator.getAgentPosition(agent1).getX()));
}

TEST(EdgeCaseTest, ZeroNeighborDistOnly) {
  AVO::Simulator simulator;
  simulator.setTimeStep(0.25F);
  simulator.setAgentDefaults(0.0F, 10U, 10.0F, 1.5F, 4.0F, 2.0F, 2.0F);
  const std::size_t agent0 = simulator.addAgent(AVO::Vector2(-1.0F, 0.0F));
  simulator.addAgent(AVO::Vector2(1.0F, 0.0F));

  simulator.doStep();
  EXPECT_EQ(simulator.getAgentNumNeighbors(agent0), 0U);
}

TEST(EdgeCaseTest, ZeroMaxNeighborsOnly) {
  AVO::Simulator simulator;
  simulator.setTimeStep(0.25F);
  simulator.setAgentDefaults(15.0F, 0U, 10.0F, 1.5F, 4.0F, 2.0F, 2.0F);
  const std::size_t agent0 = simulator.addAgent(AVO::Vector2(-1.0F, 0.0F));
  simulator.addAgent(AVO::Vector2(1.0F, 0.0F));

  simulator.doStep();
  EXPECT_EQ(simulator.getAgentNumNeighbors(agent0), 0U);
}
