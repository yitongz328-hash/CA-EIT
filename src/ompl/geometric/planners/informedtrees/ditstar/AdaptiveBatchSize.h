#ifndef OMPL_GEOMETRIC_PLANNERS_INFORMEDTREES_DITSTAR_ADAPTIVEBATCHSIZE_
#define OMPL_GEOMETRIC_PLANNERS_INFORMEDTREES_DITSTAR_ADAPTIVEBATCHSIZE_

#include "ompl/geometric/planners/informedtrees/ditstar/RandomGeometricGraph.h"
#include "ompl/geometric/planners/informedtrees/DITstar.h"

namespace ompl
{
    namespace geometric
    {
        namespace ditstar
        {
            enum DecayMethod
            {
                ITERATION_TIMES,
                LINEAR,
                RPARABOLA,
                LOG,
                BRACHISTOCHRONE,
                HEURISTIC,
            };

            class AdaptiveBatchSize
            {
            public:
                AdaptiveBatchSize(const DecayMethod &decay_method, ompl::base::Cost &solutionCost,
                                  const double &minPossibleCost, unsigned int &batchSize, double &S_max_initial,
                                  double &S_min_initial, const unsigned int &maxSamples, const unsigned int &minSamples,
                                  const double ratio, const unsigned int &dim);
                ~AdaptiveBatchSize() = default;

                unsigned int adjustBatchSize(DecayMethod decay_method);

            private:
                /** \brief Type of Decay method */
                unsigned int adjustBatchSizeIterationTimes();

                /** \brief Type of Decay method */
                unsigned int adjustBatchSizeLinear();

                /** \brief Type of Decay method */
                unsigned int adjustBatchSizeParabola();

                /** \brief Type of Decay method */
                unsigned int adjustBatchSizeLog();

                /** \brief Type of Decay method */
                unsigned int adjustBatchSizeBrachistochrone();

                /** \brief Type of Decay method */
                unsigned int adjustBatchSizeHeuristic();

                /** \brief Type of Decay method */
                DecayMethod decay_method_;

                /** \brief Returns the start states. */
                // ompl::base::Cost _solutionCost_;
                ompl::base::Cost _solutionCost_{std::numeric_limits<double>::infinity()};

                /** \brief Returns the start states. */
                const double minPossibleCost_;

                /** \brief Returns the batch Size. */
                unsigned int _batchSize_;

                /** \brief Returns the start states. */
                double _S_max_initial_;

                /** \brief Returns the start states. */
                double _S_min_initial_;

                /** \brief Returns the start states. */
                unsigned int _maxSamples_;

                /** \brief Returns the start states. */
                unsigned int _minSamples_;

                /** \brief Return the ratio of Direction Filter*/
                double _ratio_;

                /** \brief dimension of the state space*/
                double _dim_;
            };

        }  // namespace ditstar

    }  // namespace geometric

}  // namespace ompl

#endif  // OMPL_GEOMETRIC_PLANNERS_INFORMEDTREES_DITSTAR_ADAPTIVEBATCHSIZE_