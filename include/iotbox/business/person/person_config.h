// person_config.h — 人员业务的 JSON 配置装载（probe / person_lab / 以后的服务共用）
//
// 只认一个形状：capture_width/capture_height + models[]，模型字段见 PersonModelSpec。
// 各入口再各自读自己的附加字段（图片目录、NVR、上报地址），互不耦合。
#ifndef IOTBOX_PERSON_CONFIG_H
#define IOTBOX_PERSON_CONFIG_H

#include "iotbox/core/json.h"
#include "iotbox/business/person/person_inspector.h"

#include <string>

namespace iotbox {

bool loadJsonFromFile(const std::string& path, JsonPtr& root, std::string& err);

// 解析 capture_width/capture_height/models[]；models 缺字段时用 PersonModelSpec 默认值。
bool parsePersonInspectorConfig(Json& root, PersonInspectorConfig& out, std::string& err);

} // namespace iotbox

#endif // IOTBOX_PERSON_CONFIG_H

