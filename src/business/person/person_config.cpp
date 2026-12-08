#include "iotbox/business/person/person_config.h"

#include <cstdio>
#include <fstream>
#include <iterator>

namespace iotbox {

bool loadJsonFromFile(const std::string& path, JsonPtr& root, std::string& err) {
    std::ifstream f(path, std::ios::binary);
    if (!f) { err = "open failed: " + path; return false; }
    std::string text((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    root = Json::parse(text);
    if (!root || !root->isObject()) { err = "invalid json: " + path; return false; }
    return true;
}

bool parsePersonInspectorConfig(Json& root, PersonInspectorConfig& out, std::string& err) {
    out.captureWidth  = static_cast<int>(root.at("capture_width").asInt(960));
    out.captureHeight = static_cast<int>(root.at("capture_height").asInt(540));

    // Json 的 operator[] 没有 const 版本；这里用 const_cast 只读访问数组。
    Json& models = root["models"];
    if (!models.isArray() || models.size() == 0) {
        err = "models[] 为空";
        return false;
    }
    out.models.clear();
    for (std::size_t i = 0; i < models.size(); ++i) {
        Json& m = models[i];
        PersonModelSpec s;
        s.name = m.at("name").asString("model");
        s.path = m.at("path").asString("");
        s.input = static_cast<int>(m.at("input").asInt(0));
        s.objThreshold = static_cast<float>(m.at("obj_threshold").asNumber(0.6));
        s.nmsThreshold = static_cast<float>(m.at("nms_threshold").asNumber(0.45));
        s.scoreThreshold = static_cast<float>(m.at("score_threshold").asNumber(0.0));
        Json& keep = m["keep_classes"];
        for (std::size_t k = 0; k < keep.size(); ++k)
            s.keepClasses.push_back(static_cast<int>(keep[k].asInt(-1)));
        Json& labels = m["labels"];
        for (std::size_t k = 0; k < labels.size(); ++k)
            s.labels.push_back(labels[k].asString(""));
        if (s.path.empty()) {
            err = "model " + s.name + " 缺 path";
            return false;
        }
        out.models.push_back(std::move(s));
    }
    return true;
}

} // namespace iotbox

