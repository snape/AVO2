/*
 * AvoidanceTest.cc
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
#include <vector>

#include "AVO.h"

namespace {
const float AVO_EPSILON = 1e-2F;
const float AVO_TWO_PI = 6.28318530717958647692F;

void setupSim(AVO::Simulator *simulator) {
  simulator->setTimeStep(0.25F);
  simulator->setAgentDefaults(15.0F, 10U, 10.0F, 1.5F, 4.0F, 2.0F, 2.0F);
}

void setPreferredVelocities(AVO::Simulator *simulator,
                            const std::vector<AVO::Vector2> &goals,
                            float maxSpeed) {
  for (std::size_t i = 0U; i < simulator->getNumAgents(); ++i) {
    AVO::Vector2 toGoal = goals[i] - simulator->getAgentPosition(i);
    const float distSq = AVO::absSq(toGoal);
    if (distSq > maxSpeed * maxSpeed) {
      toGoal = AVO::normalize(toGoal) * maxSpeed;
    }
    simulator->setAgentPrefVelocity(i, toGoal);
  }
}

void assertNoCollisions(const AVO::Simulator &simulator) {
  for (std::size_t i = 0U; i < simulator.getNumAgents(); ++i) {
    const AVO::Vector2 &positionI = simulator.getAgentPosition(i);
    ASSERT_TRUE(std::isfinite(positionI.getX()) &&
                std::isfinite(positionI.getY()));
    for (std::size_t j = i + 1U; j < simulator.getNumAgents(); ++j) {
      const float minDist =
          simulator.getAgentRadius(i) + simulator.getAgentRadius(j);
      EXPECT_GE(AVO::abs(positionI - simulator.getAgentPosition(j)),
                minDist - AVO_EPSILON);
    }
  }
}

bool haveReachedGoals(const AVO::Simulator &simulator,
                      const std::vector<AVO::Vector2> &goals) {
  for (std::size_t i = 0U; i < simulator.getNumAgents(); ++i) {
    const float r = simulator.getAgentRadius(i);
    if (AVO::absSq(simulator.getAgentPosition(i) - goals[i]) > r * r) {
      return false;
    }
  }
  return true;
}
}  // namespace

TEST(AvoidanceTest, TwoAgentsHeadOnSwapExactSymmetryNoCollision) {
  AVO::Simulator simulator;
  setupSim(&simulator);
  std::vector<AVO::Vector2> goals;
  simulator.addAgent(AVO::Vector2(-15.0F, 0.0F));
  goals.push_back(AVO::Vector2(15.0F, 0.0F));
  simulator.addAgent(AVO::Vector2(15.0F, 0.0F));
  goals.push_back(AVO::Vector2(-15.0F, 0.0F));

  for (int step = 0; step < 200; ++step) {
    setPreferredVelocities(&simulator, goals, 1.5F);
    simulator.doStep();
    assertNoCollisions(simulator);
  }
}

TEST(AvoidanceTest, TwoAgentsHeadOnSwapReachesTargets) {
  AVO::Simulator simulator;
  setupSim(&simulator);
  std::vector<AVO::Vector2> goals;
  simulator.addAgent(AVO::Vector2(-15.0F, 0.1F));
  goals.push_back(AVO::Vector2(15.0F, 0.0F));
  simulator.addAgent(AVO::Vector2(15.0F, -0.1F));
  goals.push_back(AVO::Vector2(-15.0F, 0.0F));

  bool done = false;
  for (int step = 0; step < 320; ++step) {
    setPreferredVelocities(&simulator, goals, 1.5F);
    simulator.doStep();
    assertNoCollisions(simulator);
    if (haveReachedGoals(simulator, goals)) {
      done = true;
      break;
    }
  }
  EXPECT_TRUE(done);
}

TEST(AvoidanceTest, TwoAgentsCrossingPerpendicular) {
  AVO::Simulator simulator;
  setupSim(&simulator);
  std::vector<AVO::Vector2> goals;
  simulator.addAgent(AVO::Vector2(-15.0F, 0.0F));
  goals.push_back(AVO::Vector2(15.0F, 0.0F));
  simulator.addAgent(AVO::Vector2(0.0F, -15.0F));
  goals.push_back(AVO::Vector2(0.0F, 15.0F));

  bool done = false;
  for (int step = 0; step < 320; ++step) {
    setPreferredVelocities(&simulator, goals, 1.5F);
    simulator.doStep();
    assertNoCollisions(simulator);
    if (haveReachedGoals(simulator, goals)) {
      done = true;
      break;
    }
  }
  EXPECT_TRUE(done);
}

TEST(AvoidanceTest, AgentAvoidsStationaryAgent) {
  AVO::Simulator simulator;
  setupSim(&simulator);
  std::vector<AVO::Vector2> goals;
  simulator.addAgent(AVO::Vector2(-15.0F, 1.5F));
  goals.push_back(AVO::Vector2(15.0F, 0.0F));
  simulator.addAgent(AVO::Vector2(0.0F, 0.0F));
  simulator.setAgentMaxAccel(1U, 0.0F);
  simulator.setAgentMaxSpeed(1U, 0.0F);
  goals.push_back(AVO::Vector2(0.0F, 0.0F));

  bool done = false;
  for (int step = 0; step < 400; ++step) {
    setPreferredVelocities(&simulator, goals, 1.5F);
    simulator.setAgentPrefVelocity(1U, AVO::Vector2(0.0F, 0.0F));
    simulator.doStep();
    assertNoCollisions(simulator);
    const float r = simulator.getAgentRadius(0U);
    if (AVO::absSq(simulator.getAgentPosition(0U) - goals[0U]) <= r * r) {
      done = true;
      break;
    }
  }
  EXPECT_TRUE(done);
}

TEST(AvoidanceTest, ThreeAgentsTriangleSwap) {
  AVO::Simulator simulator;
  setupSim(&simulator);
  std::vector<AVO::Vector2> goals;
  for (std::size_t i = 0U; i < 3U; ++i) {
    const float angle = static_cast<float>(i) * (AVO_TWO_PI / 3.0F);
    const AVO::Vector2 pos(15.0F * std::cos(angle), 15.0F * std::sin(angle));
    simulator.addAgent(pos);
    goals.push_back(-pos);
  }

  bool done = false;
  for (int step = 0; step < 400; ++step) {
    setPreferredVelocities(&simulator, goals, 1.5F);
    simulator.doStep();
    assertNoCollisions(simulator);
    if (haveReachedGoals(simulator, goals)) {
      done = true;
      break;
    }
  }
  EXPECT_TRUE(done);
}

TEST(AvoidanceTest, FourAgentsSymmetricCross) {
  AVO::Simulator simulator;
  setupSim(&simulator);
  std::vector<AVO::Vector2> goals;
  const AVO::Vector2 starts[4] = {
      AVO::Vector2(20.0F, 1.5F),
      AVO::Vector2(-20.0F, -1.5F),
      AVO::Vector2(-1.5F, 20.0F),
      AVO::Vector2(1.5F, -20.0F),
  };
  for (int i = 0; i < 4; ++i) {
    simulator.addAgent(starts[i]);
    goals.push_back(-starts[i]);
  }

  bool done = false;
  for (int step = 0; step < 450; ++step) {
    setPreferredVelocities(&simulator, goals, 1.5F);
    simulator.doStep();
    assertNoCollisions(simulator);
    if (haveReachedGoals(simulator, goals)) {
      done = true;
      break;
    }
  }
  EXPECT_TRUE(done);
}

TEST(AvoidanceTest, NoSustainedOscillation) {
  AVO::Simulator simulator;
  setupSim(&simulator);
  std::vector<AVO::Vector2> goals;
  simulator.addAgent(AVO::Vector2(-15.0F, 0.2F));
  goals.push_back(AVO::Vector2(15.0F, 0.2F));
  simulator.addAgent(AVO::Vector2(15.0F, -0.2F));
  goals.push_back(AVO::Vector2(-15.0F, -0.2F));

  int signFlips = 0;
  float prevNonZeroVx0 = 0.0F;
  for (int step = 0; step < 320; ++step) {
    setPreferredVelocities(&simulator, goals, 1.5F);
    simulator.doStep();
    assertNoCollisions(simulator);

    const float vx0 = simulator.getAgentVelocity(0U).getX();
    if (std::fabs(vx0) > 0.05F) {
      if (prevNonZeroVx0 * vx0 < 0.0F) {
        ++signFlips;
      }
      prevNonZeroVx0 = vx0;
    }

    if (haveReachedGoals(simulator, goals)) {
      break;
    }
  }

  EXPECT_TRUE(haveReachedGoals(simulator, goals));
  EXPECT_LE(signFlips, 2);
}

TEST(AvoidanceTest, TwelveAgentsCircleSwap) {
  AVO::Simulator simulator;
  setupSim(&simulator);
  std::vector<AVO::Vector2> goals;
  std::vector<float> startDistSq;
  for (std::size_t i = 0U; i < 12U; ++i) {
    const float angle = static_cast<float>(i) * (AVO_TWO_PI / 12.0F);
    const AVO::Vector2 pos(20.0F * std::cos(angle), 20.0F * std::sin(angle));
    const AVO::Vector2 offset(-0.3F * std::sin(angle), 0.3F * std::cos(angle));
    simulator.addAgent(pos + offset);
    goals.push_back(-pos);
    startDistSq.push_back(AVO::absSq(simulator.getAgentPosition(i) - goals[i]));
  }

  for (int step = 0; step < 80; ++step) {
    setPreferredVelocities(&simulator, goals, 1.5F);
    simulator.doStep();
    assertNoCollisions(simulator);
  }
  for (std::size_t i = 0U; i < 12U; ++i) {
    EXPECT_LT(AVO::absSq(simulator.getAgentPosition(i) - goals[i]),
              startDistSq[i]);
  }
}

TEST(AvoidanceTest, TightCrowdNoNaN) {
  AVO::Simulator simulator;
  setupSim(&simulator);
  std::vector<AVO::Vector2> goals;
  for (std::size_t i = 0U; i < 12U; ++i) {
    const float angle = static_cast<float>(i) * (AVO_TWO_PI / 12.0F);
    const AVO::Vector2 pos(3.0F * std::cos(angle), 3.0F * std::sin(angle));
    simulator.addAgent(pos);
    goals.push_back(-pos);
  }

  for (int step = 0; step < 40; ++step) {
    setPreferredVelocities(&simulator, goals, 1.5F);
    simulator.doStep();
    for (std::size_t i = 0U; i < simulator.getNumAgents(); ++i) {
      const AVO::Vector2 &pos = simulator.getAgentPosition(i);
      const AVO::Vector2 &vel = simulator.getAgentVelocity(i);
      ASSERT_TRUE(std::isfinite(pos.getX()) && std::isfinite(pos.getY()));
      ASSERT_TRUE(std::isfinite(vel.getX()) && std::isfinite(vel.getY()));
    }
  }
}
