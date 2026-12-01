#pragma once

void OTA_begin();
IPAddress OTA_get_ip();

// 退出 OTA 模式：停止 OTA 的 WebServer、释放 SoftAP 并恢复 WiFi/Web/TCP/mDNS。
// 上传成功或失败后自动调用；也可由 Console 的 `ota` 二次命令手动触发。
void OTA_release(void);

// OTA 是否处于激活状态（用于让 `ota` 命令二次触发时退出）
bool OTA_is_running(void);
