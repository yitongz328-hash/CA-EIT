#include "ompl/geometric/planners/informedtrees/ditstar/DirectionFilter.h"

#include <algorithm>
#include <limits>

#include "ompl/geometric/planners/informedtrees/ditstar/State.h"
#include <ompl/base/spaces/RealVectorStateSpace.h>

namespace ompl
{
    namespace geometric
    {
        namespace ditstar
        {

            DirectionFilter::DirectionFilter(const std::shared_ptr<State> &state,
                                             std::vector<std::shared_ptr<State>> &states, const std::size_t &dim)
              : state_(state), states_(states), dimension_(dim), DirectionCost_(0.0)
            {
            }

            DirectionFilter::~DirectionFilter()
            {
            }

            typedef std::vector<double> Vector;

            void DirectionFilter::setState(const std::shared_ptr<State> &state)
            {
                if (!state)
                {
                    throw std::invalid_argument("Provided state is null");
                }

                std::lock_guard<std::mutex> lock(state_mutex_);
                state_ = state;

                return;
            }

            std::shared_ptr<State> DirectionFilter::getState() const
            {
                return state_;
            }

            std::vector<std::shared_ptr<State>> DirectionFilter::getStates() const
            {
                return states_;
            }

            Vector DirectionFilter::getVector(const std::shared_ptr<State> state1,
                                              const std::shared_ptr<State> state2) const
            {
                if (!state1)
                {
                    throw std::invalid_argument("Provided state1 is null");
                }

                if (!state2)
                {
                    throw std::invalid_argument("Provided state2 is null");
                }

                auto rstate1 = state1->raw()->as<ompl::base::RealVectorStateSpace::StateType>();
                auto rstate2 = state2->raw()->as<ompl::base::RealVectorStateSpace::StateType>();

                if (!rstate1 || !rstate2)
                {
                    throw std::runtime_error("rstate pointer is null");
                }

                std::vector<double> vector(dimension_);

                for (size_t i = 0; i < dimension_; ++i)
                {
                    vector[i] = rstate2->values[i] - rstate1->values[i];
                }

                return vector;
            }

            double DirectionFilter::getNorm(const Vector &vector) const
            {
                // Safety check in case of Segmentation Fault
                if (vector.empty())
                {
                    throw std::invalid_argument("Privided vector is null");
                }

                double sum = 0.0;

                for (auto v : vector)
                {
                    sum += v * v;
                }

                return std::sqrt(sum);
            }

            double DirectionFilter::dotProduct(const Vector &v1, const Vector &v2) const
            {
                // Safety check in case of Segmentation Fault
                if (v1.empty())
                {
                    throw std::invalid_argument("Provided vector1 is null");
                }

                // Safety check in case of Segmentation Fault
                if (v2.empty())
                {
                    throw std::invalid_argument("Provided vector2 is null");
                }

                double dot_product = 0.0;

                for (size_t i = 0; i < dimension_; ++i)
                {
                    dot_product += v1[i] * v2[i];
                }

                return dot_product;
            }

            Vector DirectionFilter::normalize(const Vector &v) const
            {
                double norm = getNorm(v);

                if (std::fabs(norm) < epsilon_)
                {
                    throw std::runtime_error("Cannot normalize a zero vector");
                }

                return v / norm;
            }

            bool DirectionFilter::isVectorBetween(const Vector &targetVector, const Vector &goalVector,
                                                  const std::shared_ptr<State> &sourceState,
                                                  const std::shared_ptr<State> &neighborState) const
            {
                // Safety checks
                if (targetVector.empty())
                {
                    throw std::invalid_argument("Provided target vector is null");
                }
                if (!sourceState)
                {
                    throw std::invalid_argument("Provided sourceState is null");
                }
                if (!neighborState)
                {
                    throw std::invalid_argument("Provided neighborState is null");
                }

                Vector vectorTocheck = getVector(sourceState, neighborState);

                if (std::fabs(getNorm(targetVector)) < epsilon_ || std::fabs(getNorm(goalVector)) < epsilon_ ||
                    std::fabs(getNorm(vectorTocheck)) < epsilon_)
                {
                    return false;
                }

                // Normalize the vectors to focus on direction, not magnitude
                Vector normalizedTarget = normalize(targetVector);
                Vector normalizedGoal = normalize(goalVector);
                Vector normalizedToCheck = normalize(vectorTocheck);

                // Compute the dot products
                double dotProductWithTarget = dotProduct(normalizedToCheck, normalizedTarget);
                double dotProductWithGoal = dotProduct(normalizedToCheck, normalizedGoal);

                // If the dot products with both vectors are positive,
                // then the direction of vectorToCheck is between targetVector and goalVector.
                return (dotProductWithTarget >= 0.0 && dotProductWithGoal >= 0.0);
            }

            bool DirectionFilter::isInRange(const Edge &edge, const std::shared_ptr<State> &forwardParentState, const std::shared_ptr<State> &goalState) const
            {
                auto &lastState = forwardParentState;
                auto &sourceState = edge.source;  
                auto &targetState = edge.target;
                // std::cout << "4" << std::endl;

                Vector targetVector = getVector(lastState, sourceState);
                Vector goalVector = getVector(sourceState, goalState);
                Vector vectorTocheck = getVector(sourceState, targetState);
                // std::cout << "5" << std::endl;
                // Safety checks
                if (targetVector.empty())
                {
                    throw std::invalid_argument("Provided target vector is null");
                }

                if (!sourceState)
                {
                    throw std::invalid_argument("Provided sourceState is null");
                }

                if (!targetState)
                {
                    throw std::invalid_argument("Provided targetState is null");
                }

                if (std::fabs(getNorm(targetVector)) < epsilon_ || std::fabs(getNorm(goalVector)) < epsilon_ ||
                    std::fabs(getNorm(vectorTocheck)) < epsilon_)
                {
                    return false;
                }

                // Normalize the vectors to focus on direction, not magnitude
                Vector normalizedTarget = normalize(targetVector);
                Vector normalizedGoal = normalize(goalVector);
                Vector normalizedToCheck = normalize(vectorTocheck);
                // std::cout << "6" << std::endl;

                // Compute the dot products
                double dotProductWithTarget = dotProduct(normalizedToCheck, normalizedTarget);
                double dotProductWithGoal = dotProduct(normalizedToCheck, normalizedGoal);
                // std::cout << "7" << std::endl;


                // If the dot products with both vectors are positive,
                // then the direction of vectorToCheck is between targetVector and goalVector.
                return (dotProductWithTarget >= 0.0 && dotProductWithGoal >= 0.0);
            }

            void DirectionFilter::filterNeighbors(const std::shared_ptr<State> &lastState,
                                                  const std::shared_ptr<State> &sourceState,
                                                  std::vector<std::shared_ptr<State>> &neighborStates,
                                                  const std::shared_ptr<State> &goalState)
            {
                // std::cout << "in this fun 1" << std::endl;
                // Safety check in case of Segmentation Fault
                if (!lastState)
                {
                    throw std::invalid_argument("lastState is null");
                }
                // std::cout << "in this fun 2" << std::endl;
                // Safety check in case of Segmentation Fault
                if (!sourceState)
                {
                    throw std::invalid_argument("sourceState is null");
                }
                // std::cout << "in this fun 3" << std::endl;

                if (!goalState)
                {
                    throw std::invalid_argument("goal is null");
                }
                // Safety check in case of Segmentation Fault
                if (neighborStates.empty())
                {
                    throw std::invalid_argument("Provided states is null");
                }
                // std::cout << "in this fun 4" << std::endl;

                Vector targetVector = getVector(lastState, sourceState);
                // std::cout << "direction (x, y): " << "(" << targetVector[0] << "," << targetVector[1] << ")" <<
                // std::endl;
                Vector goalVector = getVector(sourceState, goalState);

                // for (auto p : targetVector)
                //     std::cout << p << " " << std::endl;
                // std::cout << "neighborstates before filter : " << neighborStates.size() << std::endl;

                for (auto it = neighborStates.rbegin(); it != neighborStates.rend();)
                {
                    if (!isVectorBetween(targetVector, goalVector, sourceState, *it))
                    {
                        it = std::vector<std::shared_ptr<State>>::reverse_iterator(
                            neighborStates.erase((it + 1).base()));
                    }
                    else
                    {
                        calculateDirectionCost(lastState, sourceState, *it, goalState);
                        ++it;
                    }
                }
                // std::cout << "neighborstates after filter : " << neighborStates.size() << std::endl;

                return;
            }

            void DirectionFilter::calculateDirectionCost(const std::shared_ptr<State> &lastState,
                                                         const std::shared_ptr<State> &sourceState,
                                                         std::shared_ptr<State> &targetState,
                                                         const std::shared_ptr<State> &goalState)
            {
                Vector lastVector = getVector(lastState, sourceState);
                Vector targetVector = getVector(sourceState, targetState);
                Vector goalVector = getVector(sourceState, goalState);

                if (std::fabs(getNorm(lastVector)) < epsilon_ || std::fabs(getNorm(goalVector)) < epsilon_ ||
                    std::fabs(getNorm(targetVector)) < epsilon_)
                {
                    ompl::base::Cost cost(0.0);

                    targetState->setDirectionCost(cost);

                    DirectionCost_ = cost;
                }

                double lastDirectionCost =
                    dotProduct(lastVector, targetVector) / (getNorm(lastVector) * getNorm(targetVector));
                double goalDirectionCost =
                    dotProduct(targetVector, goalVector) / (getNorm(targetVector) * getNorm(goalVector));

                // Cost weight to enlarge the influence of direction guidence
                double weight1 = 1.0;
                double weight2 = 1.0;

                double CostValue = weight1 * (lastDirectionCost - 1) * (lastDirectionCost - 1) +
                                   weight2 * (goalDirectionCost - 1) * (goalDirectionCost - 1);

                ompl::base::Cost cost(CostValue);

                targetState->setDirectionCost(cost);

                DirectionCost_ = cost;

                return;
            }

            ompl::base::Cost DirectionFilter::getDirectionCost() const
            {
                return DirectionCost_;
            }

            void DirectionFilter::clearNeighbors()
            {
                states_.clear();

                return;
            }

        }  // namespace ditstar

    }  // namespace geometric

}  // namespace ompl