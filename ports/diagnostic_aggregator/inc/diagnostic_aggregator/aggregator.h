/*********************************************************************
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2009, Willow Garage, Inc.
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
 *   * Neither the name of the Willow Garage nor the names of its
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

/*!
 *\author Kevin Watts
 */

#ifndef DIAGNOSTIC_AGGREGATOR_H
#define DIAGNOSTIC_AGGREGATOR_H

#include <hypha/hypha.h>
#include <string>
#include <map>
#include <vector>
#include <set>
#include <boost/shared_ptr.hpp>
#include <diagnostic_msgs/DiagnosticArray.h>
#include <diagnostic_msgs/DiagnosticStatus.h>
#include <diagnostic_msgs/KeyValue.h>
#include "diagnostic_aggregator/analyzer.h"
#include "diagnostic_aggregator/analyzer_group.h"
#include "diagnostic_aggregator/status_item.h"
#include "diagnostic_aggregator/other_analyzer.h"


namespace diagnostic_aggregator {

/*!
 *\brief Aggregator processes /diagnostics, republishes on /diagnostics_agg
 *
 * Aggregator is a node that subscribes to /diagnostics, processes it
 * and republishes aggregated data on /diagnostics_agg. The aggregator
 * creates a series of analyzers according to the specifications of its
 * parameter file. The aggregated diagnostics data is organized
 * in a tree structure. For example:
\verbatim
Input (status names):
  tilt_hokuyo_node: Frequency
  tilt_hokuyo_node: Connection
Output:
  /Robot
  /Robot/Sensors
  /Robot/Sensors/Tilt Hokuyo/Frequency
  /Robot/Sensors/Tilt Hokuyo/Connection
\endverbatim
 * The analyzer should always output a DiagnosticStatus with the name of the 
 * prefix. Any other data output is up to the analyzer developer.
 * 
 * Analyzer's are loaded by specifying the tables of the parameter file. The
 * analyzer_names list gives the analyzers, and each one has its table.
\verbatim
base_path = "My Robot"
other_as_errors = false
analyzer_names = ["sensors", "motors", "joints"]

[cycle]
rate_hz = 1.0

[analyzers.sensors]
type = "GenericAnalyzer"
path = "Tilt Hokuyo"
find_and_remove_prefix = ["tilt_hokuyo_node"]

[analyzers.motors]
type = "PR2MotorsAnalyzer"

[analyzers.joints]
type = "PR2JointsAnalyzer"
\endverbatim
 * Each analyzer is created according to the "type" key of its table.
 * Any other keys in the table can by used to specify the analyzer. If
 * any analyzer is not properly specified, or returns false on initialization,
 * the aggregator will report the error and publish it in the aggregated output.
 */
class Aggregator : public hypha::CycleNode
{ 
public:
  /*!
   *\brief Constructor initializes with main prefix (ex: '/Robot')
   */
  Aggregator();

  /*!
   *\brief Processes the diagnostics that arrived, then publishes the aggregate.
   *
   * Runs at the rate of [cycle] rate_hz.
   */
  hypha::State step(const hypha::CycleTime& time) override;

public:
  /*!
   *\brief Input: DiagnosticArray, /diagnostics. Each sample is one call of diagCallback.
   */
  hypha::Arrivals<diagnostic_msgs::DiagnosticArray> diagnostics{*this, "diagnostics", perStep(32)};

  /*!
   *\brief Output: DiagnosticArray, /diagnostics_agg
   */
  hypha::Output<diagnostic_msgs::DiagnosticArray> diagnostics_agg{*this, "diagnostics_agg"};

  /*!
   *\brief Output: DiagnosticStatus, /diagnostics_toplevel_state
   */
  hypha::Output<diagnostic_msgs::DiagnosticStatus> diagnostics_toplevel_state{*this, "diagnostics_toplevel_state"};

private:
  // The add_diagnostics service (/diagnostics_agg/add_diagnostics, AddDiagnostics) is not
  // ported: Hypha has no request and reply yet (issue #132). Its bonds go with it.

  /*!
   *\brief Callback for incoming "/diagnostics"
   */
  void diagCallback(const diagnostic_msgs::DiagnosticArray& diag_msg);

  AnalyzerGroup analyzer_group_;

  OtherAnalyzer other_analyzer_;

  std::string base_path_; /**< \brief Prepended to all status names of aggregator. */

  std::set<std::string> ros_warnings_;  /**< \brief Records all ROS warnings. No warnings are repeated. */

  /*
   *!\brief Checks timestamp of message, and warns if timestamp is 0 (not set)
   */
  void checkTimestamp(const diagnostic_msgs::DiagnosticArray& diag_msg);

};

}

#endif // DIAGNOSTIC_AGGREGATOR_H
