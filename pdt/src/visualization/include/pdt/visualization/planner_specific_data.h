/*********************************************************************
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2014--2022
 *  Estimation, Search, and Planning (ESP) Research Group
 *  All rights reserved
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
 *   * Neither the names of the organizations nor the names of its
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

#pragma once

#include <ompl/base/SpaceInformation.h>
#include <ompl/geometric/planners/informedtrees/AITstar.h>
#include <ompl/geometric/planners/informedtrees/BITstar.h>
#include <ompl/geometric/planners/informedtrees/aitstar/Edge.h>

#include <ompl/geometric/planners/informedtrees/FITstar.h>
#include <ompl/geometric/planners/informedtrees/fitstar/Edge.h>

#include <ompl/geometric/planners/informedtrees/SlideFITstar.h>
#include <ompl/geometric/planners/informedtrees/slideFitstar/Edge.h>

#include <ompl/geometric/planners/informedtrees/DITstar.h>
#include <ompl/geometric/planners/informedtrees/ditstar/Edge.h>

#include <ompl/geometric/planners/informedtrees/FDITstar.h>
#include <ompl/geometric/planners/informedtrees/fditstar/Edge.h>
#include "ompl/geometric/planners/informedtrees/fditstar/TotalForce.h"

#include <ompl/geometric/planners/informedtrees/MITstar.h>
#include <ompl/geometric/planners/informedtrees/mitstar/Edge.h>

#include <ompl/geometric/planners/informedtrees/GITstar.h>
#include <ompl/geometric/planners/informedtrees/gitstar/Edge.h>
#include <ompl/geometric/planners/informedtrees/MSTstar.h>
#include <ompl/geometric/planners/informedtrees/mststar/Edge.h>
#ifdef PDT_EXTRA_EITSTAR_PR
#include <ompl/geometric/planners/informedtrees/CAEITstar.h>
#include <ompl/geometric/planners/informedtrees/caeitstar/Edge.h>
#include <ompl/geometric/planners/informedtrees/EITstar.h>
#include <ompl/geometric/planners/informedtrees/eitstar/Edge.h>
#endif  // #ifdef PDT_EXTRA_EITSTAR_PR

#include "pdt/common/planner_type.h"

namespace pdt {

namespace visualization {

class PlannerSpecificData {
 public:
  explicit PlannerSpecificData(const ompl::base::SpaceInformationPtr& spaceInfo) :
      spaceInfo_(spaceInfo) {}
  virtual ~PlannerSpecificData() = default;

 protected:
  ompl::base::SpaceInformationPtr spaceInfo_{};
};

class LazyPRMstarData : public PlannerSpecificData {
 public:
  LazyPRMstarData(const ompl::base::SpaceInformationPtr& spaceInfo) :
      PlannerSpecificData(spaceInfo) {}

  using Edge = std::pair<ompl::base::PlannerDataVertex, ompl::base::PlannerDataVertex>;

  // getter
  std::vector<Edge> getValidEdges() const;
  std::vector<std::size_t> getNewEdgeIndices() const;

  // setter
  void setValidEdges(const std::vector<Edge>& edges);
  void setNewEdgeIndices(const std::vector<std::size_t>& newEdges);

 private:
  std::vector<Edge> validEdges_{};
  std::vector<std::size_t> newEdgeIndices_{};
};

class BITstarData : public PlannerSpecificData {
 public:
  using BITstarEdge = std::pair<std::shared_ptr<const ompl::geometric::BITstar::Vertex>,
                                std::shared_ptr<const ompl::geometric::BITstar::Vertex>>;
  BITstarData(const ompl::base::SpaceInformationPtr& spaceInfo) :
      PlannerSpecificData(spaceInfo),
      parentStateNextEdge_(spaceInfo->allocState()),
      childStateNextEdge_(spaceInfo->allocState()) {}
  ~BITstarData() {
    spaceInfo_->freeState(parentStateNextEdge_);
    spaceInfo_->freeState(childStateNextEdge_);
  }

  // Getters.
  std::vector<BITstarEdge> getEdgeQueue() const;
  std::pair<const ompl::base::State*, const ompl::base::State*> getNextEdge() const;
  ompl::base::Cost getNextEdgeValueInQueue() const;

  // Setters.
  void setEdgeQueue(const std::vector<BITstarEdge>& edges);
  void setNextEdge(const std::pair<const ompl::base::State*, const ompl::base::State*>& edge);
  void setNextEdgeValueInQueue(const ompl::base::Cost& cost);

 private:
  std::vector<BITstarEdge> edgeQueue_{};
  ompl::base::State* parentStateNextEdge_{};
  ompl::base::State* childStateNextEdge_{};
  ompl::base::Cost nextEdgeValueInQueue_{std::numeric_limits<double>::signaling_NaN()};
};

class AITstarData : public PlannerSpecificData {
 public:
  AITstarData(const ompl::base::SpaceInformationPtr& spaceInfo) :
      PlannerSpecificData(spaceInfo),
      parentStateNextEdge_(spaceInfo->allocState()),
      childStateNextEdge_(spaceInfo->allocState()) {}
  ~AITstarData() {
    spaceInfo_->freeState(parentStateNextEdge_);
    spaceInfo_->freeState(childStateNextEdge_);
  }

  // Getters.
  std::vector<ompl::geometric::aitstar::Edge> getForwardQueue() const;
  std::pair<const ompl::base::State*, const ompl::base::State*> getNextEdge() const;
  std::vector<std::shared_ptr<ompl::geometric::aitstar::Vertex>> getBackwardQueue() const;
  std::shared_ptr<ompl::geometric::aitstar::Vertex> getNextVertex() const;
  std::vector<std::shared_ptr<ompl::geometric::aitstar::Vertex>> getVerticesInBackwardSearchTree()
      const;

  // Setters.
  void setForwardQueue(const std::vector<ompl::geometric::aitstar::Edge>& edges);
  void setNextEdge(const std::pair<const ompl::base::State*, const ompl::base::State*>& edge);
  void setBackwardQueue(
      const std::vector<std::shared_ptr<ompl::geometric::aitstar::Vertex>>& vertices);
  void setNextVertex(const std::shared_ptr<ompl::geometric::aitstar::Vertex>& vertex);
  void setVerticesInBackwardSearchTree(
      const std::vector<std::shared_ptr<ompl::geometric::aitstar::Vertex>>& vertices);

 private:
  std::vector<ompl::geometric::aitstar::Edge> forwardQueue_{};
  std::vector<std::shared_ptr<ompl::geometric::aitstar::Vertex>> backwardQueue_{};
  std::vector<std::shared_ptr<ompl::geometric::aitstar::Vertex>> verticesInBackwardSearchTree_{};
  ompl::base::State* parentStateNextEdge_{};
  ompl::base::State* childStateNextEdge_{};
  std::shared_ptr<ompl::geometric::aitstar::Vertex> nextVertex_{};
};

class FITstarData : public PlannerSpecificData {
 public:
  FITstarData(const ompl::base::SpaceInformationPtr& spaceInfo) : PlannerSpecificData(spaceInfo) {}
  // Getters
  std::vector<ompl::geometric::fitstar::Edge> getReverseTree() const;
  std::vector<ompl::geometric::fitstar::Edge> getForwardQueue() const;
  std::vector<ompl::geometric::fitstar::Edge> getReverseQueue() const;
  ompl::geometric::fitstar::Edge getNextForwardEdge() const;
  ompl::geometric::fitstar::Edge getNextReverseEdge() const;

  // Setters
  void setReverseTree(const std::vector<ompl::geometric::fitstar::Edge>& tree);
  void setForwardQueue(const std::vector<ompl::geometric::fitstar::Edge>& queue);
  void setReverseQueue(const std::vector<ompl::geometric::fitstar::Edge>& queue);
  void setNextForwardEdge(const ompl::geometric::fitstar::Edge& edge);
  void setNextReverseEdge(const ompl::geometric::fitstar::Edge& edge);

 private:
  std::vector<ompl::geometric::fitstar::Edge> reverseTree_{};
  std::vector<ompl::geometric::fitstar::Edge> forwardQueue_{};
  std::vector<ompl::geometric::fitstar::Edge> reverseQueue_{};
  ompl::geometric::fitstar::Edge nextForwardEdge_{};
  ompl::geometric::fitstar::Edge nextReverseEdge_{};
};

class SFITstarData : public PlannerSpecificData {
 public:
  SFITstarData(const ompl::base::SpaceInformationPtr& spaceInfo) : PlannerSpecificData(spaceInfo) {}
  // Getters
  std::vector<ompl::geometric::sfitstar::Edge> getReverseTree() const;
  std::vector<ompl::geometric::sfitstar::Edge> getForwardQueue() const;
  std::vector<ompl::geometric::sfitstar::Edge> getReverseQueue() const;
  ompl::geometric::sfitstar::Edge getNextForwardEdge() const;
  ompl::geometric::sfitstar::Edge getNextReverseEdge() const;

  // Setters
  void setReverseTree(const std::vector<ompl::geometric::sfitstar::Edge>& tree);
  void setForwardQueue(const std::vector<ompl::geometric::sfitstar::Edge>& queue);
  void setReverseQueue(const std::vector<ompl::geometric::sfitstar::Edge>& queue);
  void setNextForwardEdge(const ompl::geometric::sfitstar::Edge& edge);
  void setNextReverseEdge(const ompl::geometric::sfitstar::Edge& edge);

 private:
  std::vector<ompl::geometric::sfitstar::Edge> reverseTree_{};
  std::vector<ompl::geometric::sfitstar::Edge> forwardQueue_{};
  std::vector<ompl::geometric::sfitstar::Edge> reverseQueue_{};
  ompl::geometric::sfitstar::Edge nextForwardEdge_{};
  ompl::geometric::sfitstar::Edge nextReverseEdge_{};
};

class DITstarData : public PlannerSpecificData {
 public:
  DITstarData(const ompl::base::SpaceInformationPtr& spaceInfo) : PlannerSpecificData(spaceInfo) {}
  // Getters
  std::vector<ompl::geometric::ditstar::Edge> getReverseTree() const;
  std::vector<ompl::geometric::ditstar::Edge> getForwardQueue() const;
  std::vector<ompl::geometric::ditstar::Edge> getReverseQueue() const;
  ompl::geometric::ditstar::Edge getNextForwardEdge() const;
  ompl::geometric::ditstar::Edge getNextReverseEdge() const;

  // Setters
  void setReverseTree(const std::vector<ompl::geometric::ditstar::Edge>& tree);
  void setForwardQueue(const std::vector<ompl::geometric::ditstar::Edge>& queue);
  void setReverseQueue(const std::vector<ompl::geometric::ditstar::Edge>& queue);
  void setNextForwardEdge(const ompl::geometric::ditstar::Edge& edge);
  void setNextReverseEdge(const ompl::geometric::ditstar::Edge& edge);

 private:
  std::vector<ompl::geometric::ditstar::Edge> reverseTree_{};
  std::vector<ompl::geometric::ditstar::Edge> forwardQueue_{};
  std::vector<ompl::geometric::ditstar::Edge> reverseQueue_{};
  ompl::geometric::ditstar::Edge nextForwardEdge_{};
  ompl::geometric::ditstar::Edge nextReverseEdge_{};
};
class FDITstarData : public PlannerSpecificData {
 public:
  FDITstarData(const ompl::base::SpaceInformationPtr& spaceInfo) : PlannerSpecificData(spaceInfo) {}
  // Getters
  std::vector<ompl::geometric::fditstar::Edge> getReverseTree() const;
  std::vector<ompl::geometric::fditstar::Edge> getForwardQueue() const;
  std::vector<ompl::geometric::fditstar::Edge> getReverseQueue() const;
  std::vector<ompl::geometric::fditstar::TotalForce> getForceDirection() const;

  ompl::geometric::fditstar::Edge getNextForwardEdge() const;
  ompl::geometric::fditstar::Edge getNextReverseEdge() const;

  // Setters
  void setReverseTree(const std::vector<ompl::geometric::fditstar::Edge>& tree);
  void setForwardQueue(const std::vector<ompl::geometric::fditstar::Edge>& queue);
  void setReverseQueue(const std::vector<ompl::geometric::fditstar::Edge>& queue);
  void setForceDirection(const std::vector<ompl::geometric::fditstar::TotalForce>& queue);

  void setNextForwardEdge(const ompl::geometric::fditstar::Edge& edge);
  void setNextReverseEdge(const ompl::geometric::fditstar::Edge& edge);

 private:
  std::vector<ompl::geometric::fditstar::Edge> reverseTree_{};
  std::vector<ompl::geometric::fditstar::Edge> forwardQueue_{};
  std::vector<ompl::geometric::fditstar::Edge> reverseQueue_{};
  std::vector<ompl::geometric::fditstar::TotalForce> totalForceVec_{};

  ompl::geometric::fditstar::Edge nextForwardEdge_{};
  ompl::geometric::fditstar::Edge nextReverseEdge_{};
};

class MITstarData : public PlannerSpecificData {
 public:
  MITstarData(const ompl::base::SpaceInformationPtr& spaceInfo) : PlannerSpecificData(spaceInfo) {}
  // Getters
  std::vector<ompl::geometric::mitstar::Edge> getReverseTree() const;
  std::vector<ompl::geometric::mitstar::Edge> getForwardQueue() const;
  std::vector<ompl::geometric::mitstar::Edge> getReverseQueue() const;
  ompl::geometric::mitstar::Edge getNextForwardEdge() const;
  ompl::geometric::mitstar::Edge getNextReverseEdge() const;

  // Setters
  void setReverseTree(const std::vector<ompl::geometric::mitstar::Edge>& tree);
  void setForwardQueue(const std::vector<ompl::geometric::mitstar::Edge>& queue);
  void setReverseQueue(const std::vector<ompl::geometric::mitstar::Edge>& queue);
  void setNextForwardEdge(const ompl::geometric::mitstar::Edge& edge);
  void setNextReverseEdge(const ompl::geometric::mitstar::Edge& edge);

 private:
  std::vector<ompl::geometric::mitstar::Edge> reverseTree_{};
  std::vector<ompl::geometric::mitstar::Edge> forwardQueue_{};
  std::vector<ompl::geometric::mitstar::Edge> reverseQueue_{};
  ompl::geometric::mitstar::Edge nextForwardEdge_{};
  ompl::geometric::mitstar::Edge nextReverseEdge_{};
};
class GITstarData : public PlannerSpecificData {

 public:
  GITstarData(const ompl::base::SpaceInformationPtr& spaceInfo) : PlannerSpecificData(spaceInfo) {}
  // Getters
  std::vector<ompl::geometric::gitstar::Edge> getReverseTree() const;
  std::vector<ompl::geometric::gitstar::Edge> getForwardQueue() const;
  std::vector<ompl::geometric::gitstar::Edge> getReverseQueue() const;
  ompl::geometric::gitstar::Edge getNextForwardEdge() const;
  ompl::geometric::gitstar::Edge getNextReverseEdge() const;

  // Setters
  void setReverseTree(const std::vector<ompl::geometric::gitstar::Edge>& tree);
  void setForwardQueue(const std::vector<ompl::geometric::gitstar::Edge>& queue);
  void setReverseQueue(const std::vector<ompl::geometric::gitstar::Edge>& queue);
  void setNextForwardEdge(const ompl::geometric::gitstar::Edge& edge);
  void setNextReverseEdge(const ompl::geometric::gitstar::Edge& edge);

 private:
  std::vector<ompl::geometric::gitstar::Edge> reverseTree_{};
  std::vector<ompl::geometric::gitstar::Edge> forwardQueue_{};
  std::vector<ompl::geometric::gitstar::Edge> reverseQueue_{};
  ompl::geometric::gitstar::Edge nextForwardEdge_{};
  ompl::geometric::gitstar::Edge nextReverseEdge_{};
};

class MSTstarData : public PlannerSpecificData {
 public:
  MSTstarData(const ompl::base::SpaceInformationPtr& spaceInfo) : PlannerSpecificData(spaceInfo) {}
  // Getters
  std::vector<ompl::geometric::mststar::Edge> getReverseTree() const;
  std::vector<ompl::geometric::mststar::Edge> getForwardQueue() const;
  std::vector<ompl::geometric::mststar::Edge> getReverseQueue() const;
  ompl::geometric::mststar::Edge getNextForwardEdge() const;
  ompl::geometric::mststar::Edge getNextReverseEdge() const;

  // Setters
  void setReverseTree(const std::vector<ompl::geometric::mststar::Edge>& tree);
  void setForwardQueue(const std::vector<ompl::geometric::mststar::Edge>& queue);
  void setReverseQueue(const std::vector<ompl::geometric::mststar::Edge>& queue);
  void setNextForwardEdge(const ompl::geometric::mststar::Edge& edge);
  void setNextReverseEdge(const ompl::geometric::mststar::Edge& edge);

 private:
  std::vector<ompl::geometric::mststar::Edge> reverseTree_{};
  std::vector<ompl::geometric::mststar::Edge> forwardQueue_{};
  std::vector<ompl::geometric::mststar::Edge> reverseQueue_{};
  ompl::geometric::mststar::Edge nextForwardEdge_{};
  ompl::geometric::mststar::Edge nextReverseEdge_{};
};

#ifdef PDT_EXTRA_EITSTAR_PR
class CAEITstarData : public PlannerSpecificData {
 public:
  explicit CAEITstarData(const ompl::base::SpaceInformationPtr& spaceInfo) :
      PlannerSpecificData(spaceInfo) {}

  std::vector<ompl::geometric::caeitstar::Edge> getReverseTree() const;
  std::vector<ompl::geometric::caeitstar::Edge> getForwardQueue() const;
  std::vector<ompl::geometric::caeitstar::Edge> getReverseQueue() const;
  ompl::geometric::caeitstar::Edge getNextForwardEdge() const;
  ompl::geometric::caeitstar::Edge getNextReverseEdge() const;
  std::vector<std::vector<double>> getCurvatureSubdomainCenters() const;
  std::vector<std::vector<double>> getRejectedCurvatureSubdomainCenters() const;
  double getCurvatureSubdomainRadius() const;

  void setReverseTree(const std::vector<ompl::geometric::caeitstar::Edge>& tree);
  void setForwardQueue(const std::vector<ompl::geometric::caeitstar::Edge>& queue);
  void setReverseQueue(const std::vector<ompl::geometric::caeitstar::Edge>& queue);
  void setNextForwardEdge(const ompl::geometric::caeitstar::Edge& edge);
  void setNextReverseEdge(const ompl::geometric::caeitstar::Edge& edge);
  void setCurvatureSubdomains(const std::vector<const ompl::base::State*>& centers,
                              const std::vector<const ompl::base::State*>& rejectedCenters,
                              double radius);

 private:
  std::vector<ompl::geometric::caeitstar::Edge> reverseTree_{};
  std::vector<ompl::geometric::caeitstar::Edge> forwardQueue_{};
  std::vector<ompl::geometric::caeitstar::Edge> reverseQueue_{};
  ompl::geometric::caeitstar::Edge nextForwardEdge_{};
  ompl::geometric::caeitstar::Edge nextReverseEdge_{};
  std::vector<std::vector<double>> curvatureSubdomainCenters_{};
  std::vector<std::vector<double>> rejectedCurvatureSubdomainCenters_{};
  double curvatureSubdomainRadius_{0.0};
};

class EITstarData : public PlannerSpecificData {
 public:
  EITstarData(const ompl::base::SpaceInformationPtr& spaceInfo) : PlannerSpecificData(spaceInfo) {}
  // Getters
  std::vector<ompl::geometric::eitstar::Edge> getReverseTree() const;
  std::vector<ompl::geometric::eitstar::Edge> getForwardQueue() const;
  std::vector<ompl::geometric::eitstar::Edge> getReverseQueue() const;
  ompl::geometric::eitstar::Edge getNextForwardEdge() const;
  ompl::geometric::eitstar::Edge getNextReverseEdge() const;

  // Setters
  void setReverseTree(const std::vector<ompl::geometric::eitstar::Edge>& tree);
  void setForwardQueue(const std::vector<ompl::geometric::eitstar::Edge>& queue);
  void setReverseQueue(const std::vector<ompl::geometric::eitstar::Edge>& queue);
  void setNextForwardEdge(const ompl::geometric::eitstar::Edge& edge);
  void setNextReverseEdge(const ompl::geometric::eitstar::Edge& edge);

 private:
  std::vector<ompl::geometric::eitstar::Edge> reverseTree_{};
  std::vector<ompl::geometric::eitstar::Edge> forwardQueue_{};
  std::vector<ompl::geometric::eitstar::Edge> reverseQueue_{};
  ompl::geometric::eitstar::Edge nextForwardEdge_{};
  ompl::geometric::eitstar::Edge nextReverseEdge_{};
};

#endif  // #ifdef PDT_EXTRA_EITSTAR_PR

}  // namespace visualization

}  // namespace pdt
