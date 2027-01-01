#pragma once
#include <string>

namespace SkinGuard {
    // 返回 true = 拒绝本次写入（内部已弹 toast）
    bool RejectIllegalWrite(const std::string& varName, const std::string& value);
}