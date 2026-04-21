/**
* @file yaml_reader.h 
* @author xinyu.liu
* @brief 
* @version 0.1
* @date 2025-05-26
* 
* @copyright Copyright (c) 2025
* 
 **/
#pragma once

#include <iostream>
#include "yaml-cpp/yaml.h"

bool LoadFile(const std::string& path, YAML::Node& node);

template <typename T>
inline bool YamlRead(const YAML::Node& yaml, const std::string& key, T& out_val,
                     const T default_val = T(), const bool silence = true) {
  try {
    if (!yaml[key] || yaml[key].Type() == YAML::NodeType::Null) {
      if (!silence) {
        std::cerr << "[YamlRead] Key '" << key << "' not found or is Null" << std::endl;
      }
      out_val = default_val;
      return false;
    } else {
      out_val = yaml[key].as<T>();
    }
  } catch (const YAML::Exception& e) {
    if (!silence) {
      std::cerr << "[YamlRead] YAML Exception: " << e.what() << std::endl;
    }
    out_val = default_val;
    return false;
  }
  return true;
}

inline bool YamlSubNode(const YAML::Node& yaml, const std::string& node, YAML::Node& ret,
                        const bool silence = true) {
  try {
    YAML::Node tmp_ret = yaml[node.c_str()];
    if (!tmp_ret || tmp_ret.Type() == YAML::NodeType::Null) {
      if (!silence) {
        std::cerr << "[YamlSubNode] SubNode '" << node << "' not found" << std::endl;
      }
      return false;
    }
    ret = tmp_ret;
    return true;
  } catch (const YAML::Exception& e) {
    if (!silence) {
      std::cerr << "[YamlSubNode] YAML Exception: " << e.what() << std::endl;
    }
    return false;
  }
}
