/*********************************************************************
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2019, University of Oxford
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Ntesther the name of the University of Toronto nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *********************************************************************/

// Authors: Sicheng Wang

#ifndef OMPL_GEOMETRIC_PLANNERS_INFORMEDTREES_MSTSTAR_GUILD_
#define OMPL_GEOMETRIC_PLANNERS_INFORMEDTREES_MSTSTAR_GUILD_

#include <memory>
#include <vector>

#include "ompl/base/OptimizationObjective.h"
#include <ompl/util/RandomNumbers.h>

namespace ompl
{
    namespace geometric
    {
        namespace mststar
        {
            class State;

            template <typename T>
            T max(T a, T b)
            {
                return (a > b) ? a : b;
            };

            template <typename T>
            T min(T a, T b)
            {
                return (a < b) ? a : b;
            };

            class GuILD
            {
                enum SELECT
                {
                    RATIO,
                    UNIFORM,
                    MOST_WHITELISTED,
                    MOST_TWISTED,
                    GREEDY,
                };

            public:
                GuILD(const std::shared_ptr<ompl::base::StateSpace> &space,
                      const double unitNBallMeasure,  //
                      const std::vector<std::shared_ptr<State>> &startStates,
                      const std::vector<std::shared_ptr<State>> &goalStates,
                      const std::vector<std::shared_ptr<State>> &whitelistedStates);

                ~GuILD() = default;

                /** \brief Returns true if state is within the GuILD subset. */
                void setup(const std::shared_ptr<ompl::base::ProblemDefinition> &problem,
                           const std::shared_ptr<ompl::base::OptimizationObjective> &objective);

                /** \brief Returns true if state is within the GuILD subset. */
                bool isValid(const std::shared_ptr<State> &state) const;

                /** \brief Modify GuILD conditionally. */
                void update(ompl::base::Cost currentCost);

                /** \brief Set beacon to the given state. */
                void setBeaconState(const std::shared_ptr<State> &state);

                /** \brief Get infomation of GuILD for visualization. */
                void getInfo(ompl::base::Cost &forwardTreeGuILDSolutionCost,  //
                             ompl::base::Cost &reverseTreeGuILDSolutionCost,  //
                             std::shared_ptr<State> &state);                  //

                /** \brief Returns new batchsize based on GuILD local subset. */
                unsigned int getAdjustedBatchSize();

            private:
                /** \brief Returns true if the given state is one of the starts. */
                bool _isStart(const std::shared_ptr<State> &state) const;

                /** \brief Returns true if the given state is one of the goals. */
                bool _isGoal(const std::shared_ptr<State> &state) const;

                /** \brief Returns the heuristic cost from the preferred start of a state. */
                ompl::base::Cost _lowerBoundCostToCome(const std::shared_ptr<State> &state) const;

                /** \brief Returns the heuristic cost to the preferred goal of a state. */
                ompl::base::Cost _lowerBoundCostToGo(const std::shared_ptr<State> &state) const;

                /** \brief Returns measure of the given PHS. */
                double _caculatePhsMeasure(const std::shared_ptr<State> &fociA,  //
                                           const std::shared_ptr<State> &fociB,  //
                                           double dTransverse);

                /** \brief Returns cosine between in and out edge of center state. */
                double _caculateCosine(const std::shared_ptr<State> &center, const std::shared_ptr<State> &lhs,
                                       const std::shared_ptr<State> &rhs);

                /** \brief Returns true if the state qualifies for a beacon. */
                bool _isValidBeacon(const std::shared_ptr<State> &state) const;

                /** \brief Returns a random state within whitelisted states. */
                std::shared_ptr<State> _getRandomWhitelistedState();

                /** \brief Returns the state that is pivot. */
                std::shared_ptr<State> _getMostWhitelistedState();

                /** \brief Returns the state that is the sharpest on the path. */
                std::shared_ptr<State> _getMostTwistedState();

                /** \brief Returns the state that divide the path into fixed proportions. */
                std::shared_ptr<State> _getRatioPathState();

                /** \brief Returns the state that has the highest lower bound cost. */
                std::shared_ptr<State> _getFarthestState();

                /** \brief Returns new beacon. */
                std::shared_ptr<State> _selectNewBeaconState();

                /** \brief Const reference to the underlying state space. */
                const std::shared_ptr<ompl::base::StateSpace> &space_;

                /** \brief Const reference to the problem this GuILD set is supposed to help solve. */
                std::shared_ptr<ompl::base::ProblemDefinition> problem_;

                /** \brief Const reference to the optimization objective this GuILD is supposed to help optimize. */
                std::shared_ptr<ompl::base::OptimizationObjective> objective_;

                /** \brief Const reference to the measure of a unit ball in n dimensions. */
                const double unitNBallMeasure_;

                /** \brief Const reference to the start states of the problem. */
                const std::vector<std::shared_ptr<State>> &startStates_;

                /** \brief Const reference to the goal states of the problem. */
                const std::vector<std::shared_ptr<State>> &goalStates_;

                /** \brief The list of whitelisted states. */
                const std::vector<std::shared_ptr<State>> &whitelistedStates_;

                /** \brief The pointer of beacon. */
                std::shared_ptr<State> beaconState_{nullptr};

                /** \brief The cost of the current solution. */
                ompl::base::Cost solutionCost_;

                /** \brief The first half part of cost of the current solution. */
                ompl::base::Cost forwardTreeGuILDSolutionCost_;

                /** \brief The second half part of cost of the current solution. */
                ompl::base::Cost reverseTreeGuILDSolutionCost_;

                unsigned int maxSamplesNum_ = 199u;

                unsigned int minSamplesNum_ = 1u;

                double pathRatio_ = 0.618;

                double expandFactor_ = 1.2;

                double expandFactorMin_ = 1.0;

                double expandFactorMax_ = 2.0;

                double leastPhsMeasure_ = 0.001;

                /** \brief An instance of a random number generator */
                mutable RNG rng_;
            };

        }  // namespace mststar

    }  // namespace geometric

}  // namespace ompl

#endif  // OMPL_GEOMETRIC_PLANNERS_INFORMEDTREES_MSTSTAR_GuILD_
