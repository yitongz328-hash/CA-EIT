#ifndef OMPL_GEOMETRIC_PLANNERS_INFORMEDTREES_DITSTAR_DIRECTIONFILTER_
#define OMPL_GEOMETRIC_PLANNERS_INFORMEDTREES_DITSTAR_DIRECTIONFILTER_

#include <memory>
#include <vector>
#include <mutex>

#include "ompl/base/Cost.h"
#include "ompl/base/OptimizationObjective.h"
#include "ompl/datastructures/BinaryHeap.h"

#include "ompl/geometric/planners/informedtrees/ditstar/Direction.h"
#include "ompl/geometric/planners/informedtrees/ditstar/Edge.h"
#include "ompl/geometric/planners/informedtrees/ditstar/Vertex.h"

namespace ompl
{
    namespace geometric
    {
        namespace ditstar
        {
            // Forward declare the DIT* state class.
            class State;

            /** \brief The vertex class for both the forward and reverse search. */
            class DirectionFilter
            {
            public:
                /** \brief Constructs the vertex, which must be associated with a state. */
                DirectionFilter(const std::shared_ptr<State> &state, std::vector<std::shared_ptr<State>> &states,
                                const std::size_t &dim);

                /** \brief Destructs this vertex. */
                ~DirectionFilter();

                typedef std::vector<double> Vector;

                /** \brief Set the state */
                void setState(const std::shared_ptr<State> &state);

                /** \brief Return the state */
                std::shared_ptr<State> getState() const;

                /** \brief Return the states */
                std::vector<std::shared_ptr<State>> getStates() const;

                /** \brief Return the Vector by two states */
                Vector getVector(const std::shared_ptr<State> state1, const std::shared_ptr<State> state2) const;

                /** \brief Return the norm of two states */
                double getNorm(const Vector &v) const;

                /** \brief Return the dot product of two Vectors */
                double dotProduct(const Vector &v1, const Vector &v2) const;

                /** \brief normalize the vector */
                Vector normalize(const Vector &v) const;

                /** \brief Check whether the Vector within two guided direction. */
                bool isVectorBetween(const Vector &targetVector, const Vector &goalVector,
                                     const std::shared_ptr<State> &sourceState,
                                     const std::shared_ptr<State> &neighborState) const;

                /** \brief Check whether the Vector meet the required angle. */
                bool isInRange(const Edge &edge, const std::shared_ptr<State> &forwardParentState,
                               const std::shared_ptr<State> &goalState) const;

                /** \brief filter the neighbors vector using direction info*/
                void filterNeighbors(const std::shared_ptr<State> &lastState, const std::shared_ptr<State> &state,
                                     std::vector<std::shared_ptr<State>> &states,
                                     const std::shared_ptr<State> &goalState);

                /** \brief calculate direction Cost of current direction*/
                void calculateDirectionCost(const std::shared_ptr<State> &lastState,
                                            const std::shared_ptr<State> &sourceState,
                                            std::shared_ptr<State> &targetState,
                                            const std::shared_ptr<State> &goalState);

                /** \brief get direction Cost of current direction*/
                ompl::base::Cost getDirectionCost() const;

                /** \brief Clear the neighbors vector of current target */
                void clearNeighbors();

            private:
                /** \brief target state */
                std::shared_ptr<State> state_;

                /** \brief The neighbor states of target state */
                std::vector<std::shared_ptr<State>> states_;

                /** \brief The dimension of the state */
                std::size_t dimension_;

                /** \brief small parameter */
                const double epsilon_ = 1e-9;

                ompl::base::Cost DirectionCost_;

                /** \brief state lock */
                std::mutex state_mutex_;
            };

            inline DirectionFilter::Vector operator-(const DirectionFilter::Vector &lhs,
                                                     const DirectionFilter::Vector &rhs)
            {
                assert(lhs.size() == rhs.size() && "Vectors must be of the same size for subtraction!");

                DirectionFilter::Vector result(lhs.size());
                for (size_t i = 0; i < lhs.size(); ++i)
                {
                    result[i] = lhs[i] - rhs[i];
                }
                return result;
            }

            inline DirectionFilter::Vector operator+(const DirectionFilter::Vector &lhs,
                                                     const DirectionFilter::Vector &rhs)
            {
                assert(lhs.size() == rhs.size() && "Vectors must be of the same size for addition!");

                DirectionFilter::Vector result(lhs.size());
                for (size_t i = 0; i < lhs.size(); ++i)
                {
                    result[i] = lhs[i] + rhs[i];
                }
                return result;
            }

            inline DirectionFilter::Vector operator*(const DirectionFilter::Vector &lhs, double scalar)
            {
                DirectionFilter::Vector result(lhs.size());
                for (size_t i = 0; i < lhs.size(); ++i)
                {
                    result[i] = lhs[i] * scalar;
                }
                return result;
            }

            inline DirectionFilter::Vector operator/(const DirectionFilter::Vector &lhs, double scalar)
            {
                assert(scalar != 0 && "Cannot divide by zero!");

                DirectionFilter::Vector result(lhs.size());
                for (size_t i = 0; i < lhs.size(); ++i)
                {
                    result[i] = lhs[i] / scalar;
                }
                return result;
            }

        }  // namespace ditstar

    }  // namespace geometric

}  // namespace ompl

#endif  // OMPL_GEOMETRIC_PLANNERS_INFORMEDTREES_DITSTAR_QUEUE_