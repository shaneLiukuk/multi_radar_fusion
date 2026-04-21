/**
* @file yaml_reader.cc
* @author xinyu.liu
* @brief YAML file loading utility
* @version 0.1
* @date 2025-05-26
*
* @copyright Copyright (c) 2025
*
**/
#include "yaml_reader.h"
#include <unistd.h>
#include <fstream>

/**
 * @brief 加载YAML文件
 * @param path 文件路径
 * @param node 输出参数，承载解析后的YAML节点
 * @return true 加载成功
 * @return false 加载失败（文件不存在或解析异常）
 */
bool LoadFile(const std::string& path, YAML::Node& node) {
  // 检查文件是否存在
  if (access(path.c_str(), F_OK) != 0) {
    return false;
  }
  // 直接使用YAML-CPP加载文件，避免冗余的fstream操作
  try {
    node = YAML::LoadFile(path);
  } catch (const YAML::Exception& e) {
    return false;
  }
  return true;
}