// Variables.h —— RuntimeVariable<T> 的读写接口。
// SafeRead*/SafeWrite* 操作 VariableList<T>.Variable（手机版混淆名 CEOJNLIMBLL）上的运行时对象。
// 写入优先走 Value 的 setter；setter 名不可用时退化为"直写 value 字段 + 按游戏顺序补发三个委托"。
// 注意：VariableSave.data 只是 BinaryFormatter 的序列化副本，运行时不读它，不要去改。
#pragma once
#include "Common.h"

bool SafeReadDouble(void* runtimeVar, double* out);
bool WriteFieldOnly(void* runtimeVar, double val);
void TriggerCallbacks(void* runtimeVar, double val);
// 直写字段后需要手动补发游戏回调；必须带上旧值，否则 onValueChangeOldNew 的订阅者会拿到错误参数。
void TriggerCallbacksOldNew(void* runtimeVar, double oldValue, double newValue);
bool SafeWriteDouble(void* runtimeVar, double val);

bool SafeReadBool(void* runtimeVar, bool* out);
bool WriteBoolFieldOnly(void* runtimeVar, bool val);
void TriggerBoolCallbacks(void* runtimeVar, bool val);
void TriggerBoolCallbacksOldNew(void* runtimeVar, bool oldValue, bool newValue);
bool SafeWriteBool(void* runtimeVar, bool val);

bool SafeReadString(void* runtimeVar, std::string& out);
bool SafeWriteString(void* runtimeVar, void* saveObjPtr, const char* newValue);

void QueueStringWrite(const std::string& varName, const std::string& value);
void ProcessPendingStringWrites();

// 首选写入入口：调用游戏自己的 VariableList<T>.SetValue，内部会走 Value setter
// 并按正确顺序触发三个委托。part 传当前零件；变量不存在或调用失败返回 false。
bool SetPartDoubleVar(void* part, const char* name, double val);
bool SetPartBoolVar(void* part, const char* name, bool val);
bool SetPartStringVar(void* part, const char* name, const char* newValue);

void ReadVariableList(void* part, Il2CppClass* pc);
void* FindVarPtr(const std::string& name);
double FindVarValue(const std::string& name);