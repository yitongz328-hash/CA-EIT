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

// Authors: Marlin Strub

#include "ompl/geometric/planners/informedtrees/mststar/GuILD.h"
#include "ompl/geometric/planners/informedtrees/mststar/State.h"

namespace ompl
{
    namespace geometric
    {
        namespace mststar
        {
            GuILD::GuILD(const std::shared_ptr<ompl::base::StateSpace> &space,
                         const double unitNBallMeasure,  //
                         const std::vector<std::shared_ptr<State>> &startStates,
                         const std::vector<std::shared_ptr<State>> &goalStates,
                         const std::vector<std::shared_ptr<State>> &whitelistedStates)
              : space_(space)
              , unitNBallMeasure_(unitNBallMeasure)
              , startStates_(startStates)
              , goalStates_(goalStates)
              , whitelistedStates_(whitelistedStates)
            {
            }

            void GuILD::setup(const std::shared_ptr<ompl::base::ProblemDefinition> &problem,
                              const std::shared_ptr<ompl::base::OptimizationObjective> &objective)
            {
                problem_ = problem;
                objective_ = objective;

                solutionCost_ = objective_->infiniteCost();
                forwardTreeGuILDSolutionCost_ = objective_->infiniteCost();
                reverseTreeGuILDSolutionCost_ = objective_->infiniteCost();
            }
            bool GuILD::isValid(const std::shared_ptr<State> &state)const 
            {
                if (beaconState_ == nullptr)
                {
                    return true;
                }
                auto costToCome = _lowerBoundCostToCome(state);
                auto costToBeacon = objective_->motionCostHeuristic(state->raw(), beaconState_->raw());
                auto costToGo = _lowerBoundCostToGo(state);

				bool useInformedSet = rng_.uniformInt(1,10)>2?false:true;

				if(!problem_->hasExactSolution()||!useInformedSet){
				
                return objective_->isCostBetterThan(objective_->combineCosts(costToCome, costToBeacon),
                                                    forwardTreeGuILDSolutionCost_) ||
                       objective_->isCostBetterThan(objective_->combineCosts(costToBeacon, costToGo),
                                                    reverseTreeGuILDSolutionCost_);
				}else{
					return objective_->isCostBetterThan(objective_->combineCosts(costToCome, costToGo),solutionCost_);	
				}
            }

            void GuILD::update(ompl::base::Cost currentCost)
            {
                if (problem_->hasExactSolution())
                {
                    // solutionCost_ = goalStates_[0]->getCurrentCostToCome();
                    solutionCost_ = currentCost;
                    auto tmp = _selectNewBeaconState();
                    if (tmp != nullptr)
                    {
                        beaconState_ = tmp;
                        std::cout << "New GuILD informed set chose." << std::endl;
                    }
                    if (beaconState_ == nullptr)
                    {
                        return;
                    }
                    forwardTreeGuILDSolutionCost_ = beaconState_->getCurrentCostToCome();
                    reverseTreeGuILDSolutionCost_ =
                        ompl::base::Cost{solutionCost_.value() - beaconState_->getCurrentCostToCome().value()};
                }
                else
                {
                    if (beaconState_ == nullptr)
                    {
                        return;
                    }

                    forwardTreeGuILDSolutionCost_ = beaconState_->getCurrentCostToCome();
                    if (objective_->isFinite(beaconState_->asReverseVertex()->getState()->getEstimatedCostToGo()))
                    {
                        reverseTreeGuILDSolutionCost_ = ompl::base::Cost{
                            beaconState_->asReverseVertex()->getState()->getEstimatedCostToGo().value() * expandFactor_};
                        std::cout << "New estimated GuILD informed set chose." << std::endl;

                        // expandFactor_ = min(max(expandFactorMin_, reverseTreeGuILDSolutionCost_.value() /
                        //                                               forwardTreeGuILDSolutionCost_.value()),
                        //                     expandFactorMax_);
                        
                    }
                    else
                    {
                        std::cout << "Expand existed estimated GuILD informed set with factor: " << expandFactor_
                                  << std::endl;
                        reverseTreeGuILDSolutionCost_ =
                            ompl::base::Cost{reverseTreeGuILDSolutionCost_.value() * expandFactor_};
                    }
                }
            }

            void GuILD::setBeaconState(const std::shared_ptr<State> &state)
            {
                beaconState_ = state;
            }

            void GuILD::getInfo(ompl::base::Cost &forwardTreeGuILDSolutionCost,  //
                                ompl::base::Cost &reverseTreeGuILDSolutionCost,  //
                                std::shared_ptr<State> &state)                   //
            {
                forwardTreeGuILDSolutionCost = forwardTreeGuILDSolutionCost_;
                reverseTreeGuILDSolutionCost = reverseTreeGuILDSolutionCost_;
                state = beaconState_;
            }

            unsigned int GuILD::getAdjustedBatchSize()
            {
                if (beaconState_ == nullptr)
                {
                    return maxSamplesNum_;
                }
                double ratio = 0.0;
                if (!problem_->hasExactSolution())
                {
                    ratio = (_caculatePhsMeasure(startStates_[0], beaconState_, forwardTreeGuILDSolutionCost_.value()) +
                             _caculatePhsMeasure(goalStates_[0], beaconState_, reverseTreeGuILDSolutionCost_.value())) /
                            space_->getMeasure();
                }
                else
                {
                    ratio = (_caculatePhsMeasure(startStates_[0], beaconState_, forwardTreeGuILDSolutionCost_.value()) +
                             _caculatePhsMeasure(goalStates_[0], beaconState_, reverseTreeGuILDSolutionCost_.value())) /
                            _caculatePhsMeasure(startStates_[0], goalStates_[0], solutionCost_.value());
                }
                // Logarithmic decay
                double lambda = static_cast<double>((minSamplesNum_ + maxSamplesNum_)) /
                               space_->getDimension();  // Adjust this value to make the decay faster or slower
                // Sigmoid function to smooth ratio
                double smoothedValue = 1 / (1 + exp(-10 * (ratio - 0.5)));

                double decay_factor = min(max(0.0, log(1 + lambda * smoothedValue) / log(1 + lambda)), 1.0);

                // assert(decay_factor > 0 && decay_factor < 1.0);

                unsigned int batchSize =
                   static_cast<unsigned int>(minSamplesNum_ + (maxSamplesNum_ - minSamplesNum_) * decay_factor);

				// // double cf = std::tanh(std::log(space_->getDimension()+1)/(2*(1+std::exp(5-10*ratio))));
                // unsigned int batchSize =
                //     static_cast<unsigned int>(minSamplesNum_ + (maxSamplesNum_ - minSamplesNum_) * cf);
				
                return batchSize;
            }

            bool GuILD::_isStart(const std::shared_ptr<State> &state) const
            {
                return std::any_of(startStates_.begin(), startStates_.end(),
                                   [&state](const auto &start) { return state->getId() == start->getId(); });
            }

            bool GuILD::_isGoal(const std::shared_ptr<State> &state) const
            {
                return std::any_of(goalStates_.begin(), goalStates_.end(),
                                   [&state](const auto &goal) { return state->getId() == goal->getId(); });
            }

            ompl::base::Cost GuILD::_lowerBoundCostToCome(const std::shared_ptr<State> &state) const
            {
                // Get the preferred start for this state.
                auto bestCost = objective_->infiniteCost();
                for (const auto &start : startStates_)
                {
                    bestCost =
                        objective_->betterCost(objective_->motionCostHeuristic(start->raw(), state->raw()), bestCost);
                }

                return bestCost;
            }

            ompl::base::Cost GuILD::_lowerBoundCostToGo(const std::shared_ptr<State> &state) const
            {
                // Get the preferred goal for this state.
                auto bestCost = objective_->infiniteCost();
                for (const auto &goal : goalStates_)
                {
                    bestCost =
                        objective_->betterCost(objective_->motionCostHeuristic(state->raw(), goal->raw()), bestCost);
                }

                return bestCost;
            }

            double GuILD::_caculatePhsMeasure(const std::shared_ptr<State> &fociA,  //
                                              const std::shared_ptr<State> &fociB,  //
                                              double dTransverse)
            {
                double dFoci = objective_->motionCost(fociA->raw(), fociB->raw()).value();
                const unsigned int N = space_->getDimension();

                // Sanity check input
                if (dTransverse <= dFoci)
                {
                    // throw Exception("Transverse diameter cannot be less than the minimum transverse
                    // diameter.");
                    return leastPhsMeasure_;
                }

                // The conjugate diameter:
                double conjugateDiameter;
                // The Lebesgue measure return value
                double lmeas;

                // Calculate the conjugate diameter:
                conjugateDiameter = std::sqrt(dTransverse * dTransverse - dFoci * dFoci);

                // Calculate the volume
                // First multiply together the radii, noting that the first radius is the transverse
                // diameter/2.0, and the other N-1 are the conjugate diameter/2.0
                lmeas = dTransverse / 2.0;
                for (unsigned int i = 1u; i < N; ++i)
                {
                    lmeas = lmeas * conjugateDiameter / 2.0;
                }

                // Then multiply by the volume of the unit n-ball.
                lmeas = lmeas * unitNBallMeasure_;

                // Finally return:
                return lmeas;
            }

            double GuILD::_caculateCosine(const std::shared_ptr<State> &center, const std::shared_ptr<State> &lhs,
                                          const std::shared_ptr<State> &rhs)
            {
                std::vector<double> lhsPoint(space_->getDimension());
                std::vector<double> centerPoint(space_->getDimension());
                std::vector<double> rhsPoint(space_->getDimension());

                space_->copyToReals(lhsPoint, lhs->raw());
                space_->copyToReals(centerPoint, center->raw());
                space_->copyToReals(rhsPoint, rhs->raw());

                Eigen::VectorXd lhsPointEigen = Eigen::Map<Eigen::VectorXd>(lhsPoint.data(), lhsPoint.size());
                Eigen::VectorXd centerPointEigen = Eigen::Map<Eigen::VectorXd>(centerPoint.data(), centerPoint.size());
                Eigen::VectorXd rhsPointEigen = Eigen::Map<Eigen::VectorXd>(rhsPoint.data(), rhsPoint.size());

                auto lhsVec = lhsPointEigen - centerPointEigen;
                auto rhsVec = rhsPointEigen - centerPointEigen;

                assert(rhsVec.norm() != 0 && lhsVec.norm() != 0);

                return lhsVec.dot(rhsVec) / (lhsVec.norm() * rhsVec.norm());
            }

            bool GuILD::_isValidBeacon(const std::shared_ptr<State> &state) const
            {
                const auto costToCome = _lowerBoundCostToCome(state);
                const auto costToGo = _lowerBoundCostToGo(state);
                return !(
                    _isGoal(state) ||                                                                              //
                    _isStart(state) ||                                                                             //
                    startStates_[0]->isWhitelisted(state) ||                                                       //
                    goalStates_[0]->isWhitelisted(state) ||                                                        //
                    objective_->isCostBetterThan(solutionCost_, objective_->combineCosts(costToCome, costToGo)));  //
            }

            std::shared_ptr<State> GuILD::_getRandomWhitelistedState()
            {
                assert(whitelistedStates_.size() > 0);

                bool foundState = false;
                const unsigned int numTryMax = 10;
                unsigned int numTry = 0;
                auto state = goalStates_[0];

                while (!foundState && (numTry < numTryMax))
                {
                    state = whitelistedStates_[rng_.uniformInt(0, whitelistedStates_.size() - 1)];

                    foundState = _isValidBeacon(state);

                    ++numTry;
                }

                if (foundState)
                {
                    return state;
                }
                else
                {
                    return nullptr;
                }
            }

            std::shared_ptr<State> GuILD::_getMostWhitelistedState()
            {
                assert(whitelistedStates_.size() > 0);

                auto state = goalStates_[0];
                bool foundState = false;
                unsigned int maxNumWhitelistedNeighbors = 0;

                for (auto const &it : whitelistedStates_)
                {
                    if (it->getWhitelistSize() > maxNumWhitelistedNeighbors && _isValidBeacon(it))
                    {
                        state = it;
                        maxNumWhitelistedNeighbors = it->getWhitelistSize();
                        foundState = true;
                    }
                }

                if (foundState)
                {
                    return state;
                }
                else
                {
                    return nullptr;
                }
            }

            std::shared_ptr<State> GuILD::_getMostTwistedState()
            {
                auto twisted = goalStates_[0];
                bool foundState = false;
                double maxCosine = -1.0;
                double currentCosine = -1.0;

                for (auto const &it : goalStates_)
                {
                    auto current = it;
                    auto currentChild = it;
                    auto currentParent = it;

                    do
                    {
                        assert(current->asForwardVertex()->getParent().lock());

                        currentChild = current;
                        current = current->asForwardVertex()->getParent().lock()->getState();
                        if (_isStart(current))
                        {
                            break;
                        }
                        currentParent = current->asForwardVertex()->getParent().lock()->getState();

                        currentCosine = _caculateCosine(current, currentChild, currentParent);

                        if (currentCosine > maxCosine && _isValidBeacon(current))
                        {
                            twisted = current;
                            maxCosine = currentCosine;
                            foundState = true;
                        }
                    } while (true);
                }

                if (foundState)
                {
                    return twisted;
                }
                else
                {
                    return nullptr;
                }
            }

            std::shared_ptr<State> GuILD::_getRatioPathState()
            {
                bool foundState = false;
                auto current = goalStates_[0];

                for (auto const &it : goalStates_)
                {
                    current = it;
                    while (!_isStart(current))
                    {
                        assert(current->asForwardVertex()->getParent().lock());

                        current = current->asForwardVertex()->getParent().lock()->getState();

                        if (objective_->isCostBetterThan(current->getCurrentCostToCome(),
                                                         ompl::base::Cost{pathRatio_ * solutionCost_.value()}),
                            _isValidBeacon(current))
                        {
                            foundState = true;
                            break;
                        }
                    }
                }
                if (foundState)
                {
                    return current;
                }
                else
                {
                    return nullptr;
                }
            }

            std::shared_ptr<State> GuILD::_getFarthestState()
            {
                bool foundState = false;
                auto current = goalStates_[0];
                auto farthest = goalStates_[0];
                ompl::base::Cost highestEstimationCost{0};

                for (auto const &it : goalStates_)
                {
                    auto current = it;
                    while (!_isStart(current))
                    {
                        assert(current->asForwardVertex()->getParent().lock());

                        current = current->asForwardVertex()->getParent().lock()->getState();

                        if (objective_->isCostBetterThan(
                                highestEstimationCost, objective_->combineCosts(current->getLowerBoundCostToGo(),
                                                                                current->getLowerBoundCostToCome())) &&
                            _isValidBeacon(current))
                        {
                            foundState = true;
                            farthest = current;
                            highestEstimationCost = objective_->combineCosts(current->getLowerBoundCostToGo(),
                                                                             current->getLowerBoundCostToCome());
                        }
                    }
                }
                if (foundState)
                {
                    return farthest;
                }
                else
                {
                    return nullptr;
                }
            }

            std::shared_ptr<State> GuILD::_selectNewBeaconState()
            {
                // auto selectorType = SELECT::UNIFORM;
                auto selectorType = rng_.uniformInt(0, 4);

                auto beacon = goalStates_[0];

                switch (selectorType)
                {
                    case MOST_WHITELISTED:
                        beacon = _getMostWhitelistedState();
                        if (beacon != nullptr)
                        {
                            std::cout << "Selected beacon is the pivot.\n";
                        }
                        break;
                    case UNIFORM:
                        beacon = _getRandomWhitelistedState();
                        if (beacon != nullptr)
                        {
                            std::cout << "Selected beacon is random.\n";
                        }
                        break;
                    case RATIO:
                        beacon = _getRatioPathState();
                        if (beacon != nullptr)
                        {
                            std::cout << "Selected beacon is ratio.\n";
                        }
                        break;
                    case MOST_TWISTED:
                        beacon = _getMostTwistedState();
                        if (beacon != nullptr)
                        {
                            std::cout << "Selected beacon is the most twisted.\n";
                        }
                        break;
                    case GREEDY:
                        beacon = _getFarthestState();
                        if (beacon != nullptr)
                        {
                            std::cout << "Selected beacon is the farthest.\n";
                        }
                    default:
                        break;
                }
                return beacon;
            }

        }  // namespace mststar

    }  // namespace geometric

}  // namespace ompl