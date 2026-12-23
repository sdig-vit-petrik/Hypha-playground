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

/**! \author Kevin Watts */

#include <diagnostic_aggregator/analyzer_group.h>
#include "diagnostic_aggregator/generic_analyzer.h"
#include "diagnostic_aggregator/discard_analyzer.h"
#include "diagnostic_aggregator/downgrade_analyzer.h"
#include "diagnostic_aggregator/ignore_analyzer.h"
#include <hypha_log/hypha_log.h>

using namespace std;
using namespace diagnostic_aggregator;

namespace {
/*!
 *\brief Creates the analyzers of the "analyzers" tables: one class for each type name
 *
 * Loads Analyzer plugins in "analyzers" namespace. The classes are compiled in: the type
 * string of the parameter file chooses one. An unknown type gives an empty pointer.
 */
boost::shared_ptr<Analyzer> createAnalyzer(const string &type)
{
  if (type == "AnalyzerGroup")
    return boost::shared_ptr<Analyzer>(new AnalyzerGroup());
  if (type == "GenericAnalyzer")
    return boost::shared_ptr<Analyzer>(new GenericAnalyzer());
  if (type == "DiscardAnalyzer")
    return boost::shared_ptr<Analyzer>(new DiscardAnalyzer());
  if (type == "DowngradeAnalyzer")
    return boost::shared_ptr<Analyzer>(new DowngradeAnalyzer());
  if (type == "IgnoreAnalyzer")
    return boost::shared_ptr<Analyzer>(new IgnoreAnalyzer());
  return boost::shared_ptr<Analyzer>();
}
}  // namespace

AnalyzerGroup::AnalyzerGroup() :
  path_(""),
  nice_name_("")
{ }

bool AnalyzerGroup::init(const string base_path, const hypha::ConfigView &settings)
{
  nice_name_ = settings.optional<string>("path", string(""));
  
  if (base_path.size() > 0 && base_path != "/")
    if (nice_name_.size() > 0)
      path_ = base_path + "/" + nice_name_;
    else
      path_ = base_path;
  else
    path_ = nice_name_;


  if (path_.find("/") != 0)
    path_ = "/" + path_;

  const string analyzers_name = settings.name("analyzers");
  const vector<string> analyzer_names = settings.optional<std::vector<string>>("analyzer_names").value_or(vector<string>());

  bool init_ok = true;

  for (unsigned int i = 0; i < analyzer_names.size(); ++i)
  {
    const string ns = analyzer_names[i];
    HYPHA_LOG_DEBUG("Got analyzer name: {}", ns);
    const hypha::ConfigView analyzer_settings = hypha::config(analyzers_name + "." + ns);

    const std::optional<string> an_type_value = analyzer_settings.optional<string>("type");
    if (!an_type_value.has_value())
    {
      HYPHA_LOG_ERROR("Namespace {} has no member 'type', unable to initialize analyzer for this namespace.", analyzers_name);
      boost::shared_ptr<StatusItem> item(new StatusItem(ns, "No Analyzer type given"));
      aux_items_.push_back(item);
      init_ok = false;
      continue;
    }

    const string an_type = *an_type_value;

    boost::shared_ptr<Analyzer> analyzer = createAnalyzer(an_type);
    if (!analyzer)
    {
      HYPHA_LOG_ERROR("Unable to find Analyzer class {}. Check the type of the analyzer.", an_type);
      continue;
    }
    
    if (!analyzer->init(path_, analyzer_settings))
    {
      HYPHA_LOG_ERROR("Unable to initialize analyzer NS: {}, type: {}", analyzers_name, an_type);
      boost::shared_ptr<StatusItem> item(new StatusItem(ns, "Analyzer init failed"));
      aux_items_.push_back(item);
      init_ok = false;
      continue;
    }
    
    analyzers_.push_back(analyzer);
  }

  if (analyzers_.size() == 0)
  {
    init_ok = false;
    HYPHA_LOG_ERROR("No analyzers initialized in AnalyzerGroup {}", analyzers_name);
  }

  return init_ok;
}

AnalyzerGroup::~AnalyzerGroup()
{
  analyzers_.clear();
}

bool AnalyzerGroup::match(const string name)
{
  if (analyzers_.size() == 0)
    return false;

  bool match_name = false;
  if (matched_.count(name))
  {
    vector<bool> &mtch_vec = matched_[name];
    for (unsigned int i = 0; i < mtch_vec.size(); ++i)
    {
      if (mtch_vec[i])
        return true;
    }
    return false;
  }
  
  matched_[name].resize(analyzers_.size());
  for (unsigned int i = 0; i < analyzers_.size(); ++i)
  {
    bool mtch = analyzers_[i]->match(name);
    match_name = mtch || match_name;
    matched_[name].at(i) = mtch;
  }

  return match_name;
}

bool AnalyzerGroup::analyze(const boost::shared_ptr<StatusItem> item)
{
  if (!matched_.count(item->getName()))
    throw std::logic_error("AnalyzerGroup was asked to analyze an item it hadn't matched.");

  bool analyzed = false;
  vector<bool> &mtch_vec = matched_[item->getName()];
  for (unsigned int i = 0; i < mtch_vec.size(); ++i)
  {
    if (mtch_vec[i])
      analyzed = analyzers_[i]->analyze(item) || analyzed;
  }
  
  return analyzed;
}

vector<boost::shared_ptr<diagnostic_msgs::DiagnosticStatus> > AnalyzerGroup::report()
{
  vector<boost::shared_ptr<diagnostic_msgs::DiagnosticStatus> > output;

  boost::shared_ptr<diagnostic_msgs::DiagnosticStatus> header_status(new diagnostic_msgs::DiagnosticStatus);
  header_status->name = path_;
  header_status->level = 0;
  header_status->message = "OK";

  if (analyzers_.size() == 0)
  {
    header_status->level = DiagnosticLevel::Level_Error;
    header_status->message = "No analyzers";
    output.push_back(header_status);
    
    if (header_status->name == "" || header_status->name == "/")
      header_status->name = "/AnalyzerGroup";

    return output;
  }

  bool all_stale = true;

  for (unsigned int j = 0; j < analyzers_.size(); ++j)
  {
    string path = analyzers_[j]->getPath();
    string nice_name = analyzers_[j]->getName();

    vector<boost::shared_ptr<diagnostic_msgs::DiagnosticStatus> > processed = analyzers_[j]->report();

    // Do not report anything in the header values for analyzers that don't report
    if (processed.size() == 0)
      continue;

    // Look through processed data for header, append it to header_status
    // Ex: Look for /Robot/Power and append (Power, OK) to header
    for (unsigned int i = 0; i < processed.size(); ++i)
    {
      output.push_back(processed[i]);

      // Add to header status
      if (processed[i]->name == path)
      {
        diagnostic_msgs::KeyValue kv;
        kv.key = nice_name;
        kv.value = processed[i]->message;
        
        all_stale = all_stale && (processed[i]->level == int(DiagnosticLevel::Level_Stale));
        header_status->level = max(header_status->level, processed[i]->level);
        header_status->values.push_back(kv);
      }
    }
  }

  // Report stale as errors unless all stale
  if (header_status->level == int(DiagnosticLevel::Level_Stale) && !all_stale)
    header_status->level = DiagnosticLevel::Level_Error;

  header_status->message = valToMsg(header_status->level);

  if (path_ != "" && path_ != "/") // No header if we don't have a base path
  {
    output.push_back(header_status);
  }

  for (unsigned int i = 0; i < aux_items_.size(); ++i)
  {
    output.push_back(aux_items_[i]->toStatusMsg(path_, true));
  }

  return output;
}
