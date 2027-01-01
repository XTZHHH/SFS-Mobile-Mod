// StringUtil.cpp

// ==============================================================================
// StringUtil.cpp —— IL2CPP 托管字符串（UTF-16）转 std::string（UTF-8）
// ------------------------------------------------------------------------------
// 为什么不能直接当 char* 用：System.String 在 il2cpp 里是“对象头 + int32 长度 +
// UTF-16LE 字符区”，不是以 0 结尾的 C 字符串。直接 reinterpret_cast 会在
// 第一个 0 字节处截断（中文/emoji 的高字节里经常有 0x00），必须按长度解码。
//
// 布局（仅 64 位，本模组不支持 32 位）：
//   +0x00 klass*      +0x08 monitor
//   +0x10 int32 长度   +0x14 UTF-16LE 字符数组
// 优先使用官方导出 il2cpp_string_chars；未导出时按偏移兜底。
// 长度做 65536 上限保护：指针损坏时长度可能是任意值，直接按它循环会越界崩溃。
// ==============================================================================

#include "Common.h"
#include "Log.h"
#include "ObfuscatedNames.h"
#include <string>
#include <cstring>
#include <cstdint>

// IL2CPP 字符串内部布局（64 位）：
//   +0x00 klass*
//   +0x08 monitor
//   +0x10 int32 length
//   +0x14 UTF-16LE chars[]
// 32 位下是 +0x08 / +0x0C，这里按你的要求只支持 64 位。

static inline const uint16_t* GetIl2CppStringChars(Il2CppString* s) {
    if (!s) return nullptr;
    if (il2cpp_string_chars) {
        // il2cpp_string_chars 的真实返回类型是 il2cpp_char_t*（uint16_t*）
        return reinterpret_cast<const uint16_t*>(il2cpp_string_chars(s));
    }
    // 回退：直接按偏移取，避免某些 IL2CPP 版本没导出该符号
    return reinterpret_cast<const uint16_t*>(reinterpret_cast<uintptr_t>(s) + Layout::kStringChars);
}

// UTF-16 -> UTF-8。必须正确处理代理对：游戏里的中文/emoji 以及部分
// 生僻字用两个 uint16 表示一个码点，逐 16 位编码会输出两个非法 UTF-8
// 字符（ImGui 显示为豆腐块），所以这里先合并代理对再编码。
std::string Il2CppStringToUtf8(Il2CppString* s) {
    if (!s) return "";

    // 长度字段：64 位下位于 +0x10
    int32_t len = *reinterpret_cast<int32_t*>(reinterpret_cast<uintptr_t>(s) + Layout::kStringLength);
    if (len <= 0 || len > 4096) return "";  // 异常长度直接丢弃（悬空指针常见值很大）

    const uint16_t* u16 = GetIl2CppStringChars(s);
    if (!u16) return "";

    // UTF-16LE -> UTF-8
    std::string out;
    out.reserve(static_cast<size_t>(len));  // ASCII 占多数时 1:1，够了会自动扩容

    for (int32_t i = 0; i < len; ++i) {
        uint32_t cp = u16[i];

        // 代理对处理（emoji、部分 CJK 扩展区）
        if (cp >= 0xD800 && cp <= 0xDBFF) {
            if (i + 1 < len) {
                uint32_t lo = u16[i + 1];
                if (lo >= 0xDC00 && lo <= 0xDFFF) {
                    cp = 0x10000u + ((cp - 0xD800u) << 10) + (lo - 0xDC00u);
                    ++i;
                } else {
                    cp = 0xFFFD;  // 孤立 high surrogate
                }
            } else {
                cp = 0xFFFD;
            }
        } else if (cp >= 0xDC00 && cp <= 0xDFFF) {
            cp = 0xFFFD;  // 孤立 low surrogate
        }

        // 编码为 UTF-8
        if (cp < 0x80) {
            out.push_back(static_cast<char>(cp));
        } else if (cp < 0x800) {
            out.push_back(static_cast<char>(0xC0 | (cp >> 6)));
            out.push_back(static_cast<char>(0x80 | (cp & 0x3F)));
        } else if (cp < 0x10000) {
            out.push_back(static_cast<char>(0xE0 | (cp >> 12)));
            out.push_back(static_cast<char>(0x80 | ((cp >> 6) & 0x3F)));
            out.push_back(static_cast<char>(0x80 | (cp & 0x3F)));
        } else {
            out.push_back(static_cast<char>(0xF0 | (cp >> 18)));
            out.push_back(static_cast<char>(0x80 | ((cp >> 12) & 0x3F)));
            out.push_back(static_cast<char>(0x80 | ((cp >> 6) & 0x3F)));
            out.push_back(static_cast<char>(0x80 | (cp & 0x3F)));
        }
    }

    return out;
}