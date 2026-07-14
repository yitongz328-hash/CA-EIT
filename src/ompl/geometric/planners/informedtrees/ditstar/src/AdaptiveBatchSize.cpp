#include "ompl/geometric/planners/informedtrees/ditstar/AdaptiveBatchSize.h"

namespace ompl
{
    namespace geometric
    {
        namespace ditstar
        {
            AdaptiveBatchSize::AdaptiveBatchSize(const DecayMethod &decay_method, ompl::base::Cost &solutionCost,
                                                 const double &minPossibleCost, unsigned int &batchSize,
                                                 double &S_max_initial, double &S_min_initial,
                                                 const unsigned int &maxSamples, const unsigned int &minSamples,
                                                 const double ratio, const unsigned int &dim)
              : decay_method_(decay_method)
              , _solutionCost_(solutionCost)
              , minPossibleCost_(minPossibleCost)
              , _batchSize_(batchSize)
              , _S_max_initial_(S_max_initial)
              , _S_min_initial_(S_min_initial)
              , _maxSamples_(maxSamples)
              , _minSamples_(minSamples)
              , _ratio_(ratio)
              , _dim_(dim)
            {
            }
            unsigned int AdaptiveBatchSize::adjustBatchSize(DecayMethod decay_method)
            {
                switch (decay_method)
                {
                    case ITERATION_TIMES:
                        return AdaptiveBatchSize::adjustBatchSizeIterationTimes();
                    case LINEAR:
                        return AdaptiveBatchSize::adjustBatchSizeLinear();
                    case RPARABOLA:
                        return AdaptiveBatchSize::adjustBatchSizeParabola();
                    case LOG:
                        return AdaptiveBatchSize::adjustBatchSizeLog();
                    case BRACHISTOCHRONE:
                        return AdaptiveBatchSize::adjustBatchSizeBrachistochrone();
                    case HEURISTIC:
                        return AdaptiveBatchSize::adjustBatchSizeHeuristic();
                    default:
                        return _batchSize_;
                }
            }

            unsigned int AdaptiveBatchSize::adjustBatchSizeIterationTimes()
            {
                // Implementation for ITERATION_TIMES method
                return _batchSize_;
            }

            unsigned int AdaptiveBatchSize::adjustBatchSizeLinear()
            {
                // Implementation for LINEAR method
                if (std::isinf(_solutionCost_.value()))
                {
                    return _batchSize_;
                }
                double a = _solutionCost_.value() / 2;
                double c = minPossibleCost_ / 2;
                double b = std::sqrt(a * a - c * c);
                double S = M_PI * a * b;
                static bool pragma = false;
                if (!pragma)
                {
                    _S_max_initial_ = S;
                    pragma = true;
                }
                // if (!_setSmaxInitial_)
                // {
                //     _S_max_initial_ = S;
                //     _setSmaxInitial_ = true;
                // }
                double ratio = S / _S_max_initial_;
                // Brachistochrone curve decay
                // double theta = M_PI / 2 * ratio;
                // double brachistochrone_factor = std::sqrt( sin(theta));
                _batchSize_ = _minSamples_ + (_maxSamples_ - _minSamples_) * ratio;
                std::cout << "---------------batchsize of current ratio is : " << ratio << std::endl;
                // Clamp batchSize_ to be within [minSamples_, maxSamples_]
                // batchSize_ = std::max(minSamples_, std::min(maxSamples_, batchSize_));
                // areaList_[ratio]++;
                std::cout << "---------------batchsize of current batch is : " << _batchSize_ << std::endl;
                return _batchSize_;
            }

            unsigned int AdaptiveBatchSize::adjustBatchSizeParabola()
            {
                // Implementation for LINEAR method
                return _batchSize_;
            }

            unsigned int AdaptiveBatchSize::adjustBatchSizeLog()
            {
                if (std::isinf(_solutionCost_.value()))
                {
                    return _batchSize_;
                }
                double a = _solutionCost_.value() / 2;
                double c = minPossibleCost_ / 2;
                double b = std::sqrt(a * a - c * c);
                double S = M_PI * a * b;

                static bool pragma = false;
                if (!pragma)
                {
                    _S_max_initial_ = S;
                    pragma = true;
                }

                double ratio = S / _S_max_initial_;
                // Logarithmic decay
                unsigned int lambda =
                    (_minSamples_ + _maxSamples_) / _dim_;  // Adjust this value to make the decay faster or slower
                // Sigmoid function to smooth ratio
                double smoothedValue = 1 / (1 + exp(-10 * (ratio - 0.5)));
                double decay_factor = log(1 + lambda * smoothedValue) / log(1 + lambda);
                _batchSize_ = _minSamples_ + (_maxSamples_ - _minSamples_) * decay_factor;
                // Clamp batchSize_ to be within [minSamples_, maxSamples_]
                _batchSize_ = std::max(_minSamples_, std::min(_maxSamples_, _batchSize_));
                // areaList_[ratio]++;

                return _batchSize_;
            }

            unsigned int AdaptiveBatchSize::adjustBatchSizeBrachistochrone()
            {
                if (std::isinf(_solutionCost_.value()))
                {
                    return _batchSize_;
                }
                double a = _solutionCost_.value() / 2;
                double c = minPossibleCost_ / 2;
                double b = std::sqrt(a * a - c * c);
                double S = M_PI * a * b;
                static bool pragma = false;
                if (!pragma)
                {
                    _S_max_initial_ = S;
                    pragma = true;
                }
                // if (!_setSmaxInitial_)
                // {
                //     _S_max_initial_ = S;
                //     _setSmaxInitial_ = true;
                // }
                double ratio = S / _S_max_initial_;
                // Sigmoid function to smooth ratio
                double smoothedValue = 1 / (1 + exp(-10 * (ratio - 0.5)));
                // Brachistochrone curve decay
                double theta = M_PI / 2 * smoothedValue;
                double brachistochrone_factor = std::sqrt(sin(theta));
                std::cout << "---------------batchsize of current brachistochrone_factor is : "
                          << brachistochrone_factor << std::endl;
                _batchSize_ = _minSamples_ + (_maxSamples_ - _minSamples_) * brachistochrone_factor;
                // Clamp batchSize_ to be within [minSamples_, maxSamples_]
                // batchSize_ = std::max(minSamples_, std::min(maxSamples_, batchSize_));
                // areaList_[ratio]++;
                std::cout << "---------------batchsize of current batch is : " << _batchSize_ << std::endl;
                return _batchSize_;
            }

            unsigned int AdaptiveBatchSize::adjustBatchSizeHeuristic()
            {
                _batchSize_ = std::ceil(_ratio_ * 100);
                return _batchSize_;
            }

        }  // namespace ditstar

    }  // namespace geometric

}  // namespace ompl
