#include "SkinGuard.h"
#include "Common.h"
#include "Log.h"
#include "ObfuscatedNames.h"
#include "TextureScan.h"
#include <algorithm>
#include <set>

extern bool IsUnityObjAlive(Il2CppObject* obj);
extern void ShowToast(const char* text, double seconds);
extern void* GetCurrentPartSafe();

extern std::vector<std::string> g_shapeTextureNames;
extern std::vector<std::string> g_colorTextureNames;

bool SkinGuard::RejectIllegalWrite(const std::string& varName, const std::string& value) {
    if (value.empty()) {
        ShowToast("贴图名不能为空", 1.5);
        return true;
    }
    return false;
}