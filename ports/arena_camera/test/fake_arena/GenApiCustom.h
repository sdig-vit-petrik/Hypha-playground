#pragma once

// A test double: the node-map helpers of the Arena SDK as arena_camera_ros calls them.

#include <GenApi/GenApi.h>

namespace Arena {

template <typename T>
T GetNodeValue(GenApi::INodeMap* nodeMap, const GenICam::gcstring& name);

template <typename T>
void SetNodeValue(GenApi::INodeMap* nodeMap, const GenICam::gcstring& name, const T& value);

template <> bool              GetNodeValue<bool>(GenApi::INodeMap*, const GenICam::gcstring&);
template <> double            GetNodeValue<double>(GenApi::INodeMap*, const GenICam::gcstring&);
template <> int64_t           GetNodeValue<int64_t>(GenApi::INodeMap*, const GenICam::gcstring&);
template <> GenICam::gcstring GetNodeValue<GenICam::gcstring>(GenApi::INodeMap*, const GenICam::gcstring&);

template <> void SetNodeValue<bool>(GenApi::INodeMap*, const GenICam::gcstring&, const bool&);
template <> void SetNodeValue<double>(GenApi::INodeMap*, const GenICam::gcstring&, const double&);
template <> void SetNodeValue<int64_t>(GenApi::INodeMap*, const GenICam::gcstring&, const int64_t&);
template <> void SetNodeValue<GenICam::gcstring>(
    GenApi::INodeMap*, const GenICam::gcstring&, const GenICam::gcstring&);

void ExecuteNode(GenApi::INodeMap* nodeMap, const GenICam::gcstring& name);

}  // namespace Arena
