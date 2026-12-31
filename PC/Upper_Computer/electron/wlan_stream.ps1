# 让无线网卡进流媒体模式, 保持到 RM-Link 断开或退出。electron/wlan.js 起它, 为什么要开写在那边。不用管理员。
# 要存成带 BOM 的 UTF-8: Windows 自带的 PowerShell 5.1 把没有 BOM 的当 GBK 读, 中文注释会把后面的换行吃掉。
param(
    [string]$Local,  # 连树莓派走的本机地址, 用来认网卡
    [int]$Parent     # RM-Link 主进程的 pid
)
$ErrorActionPreference = 'Stop'

$card = [Net.NetworkInformation.NetworkInterface]::GetAllNetworkInterfaces() |
    Where-Object { $_.GetIPProperties().UnicastAddresses.Address.IPAddressToString -contains $Local }
if ($card.NetworkInterfaceType -ne 'Wireless80211') { exit 3 }  # 网线、回环: 不会扫描, 不用管
$nic = [guid]$card.Id

Add-Type -Namespace Rm -Name Wlan -MemberDefinition @'
[DllImport("wlanapi.dll")] public static extern int WlanOpenHandle(int client, IntPtr r, out int negotiated, out IntPtr h);
[DllImport("wlanapi.dll")] public static extern int WlanSetInterface(IntPtr h, ref Guid nic, int op, int size, ref int value, IntPtr r);
[DllImport("wlanapi.dll")] public static extern int WlanQueryInterface(IntPtr h, ref Guid nic, int op, IntPtr r, out int size, out IntPtr value, IntPtr type);
[DllImport("wlanapi.dll")] public static extern void WlanFreeMemory(IntPtr p);
'@
$BACKGROUND_SCAN = 2; $MEDIA_STREAMING = 3  # WLAN_INTF_OPCODE
$nil = [IntPtr]::Zero
$h = $nil; $negotiated = 0
# 设置跟着这个句柄走, 进程没了系统就恢复, 所以不用关
if ([Rm.Wlan]::WlanOpenHandle(2, $nil, [ref]$negotiated, [ref]$h) -ne 0) { exit 1 }

function Test-Streaming {
    $size = 0; $p = $nil
    if ([Rm.Wlan]::WlanQueryInterface($h, [ref]$nic, $MEDIA_STREAMING, $nil, [ref]$size, [ref]$p, $nil) -ne 0) { return $false }
    [Runtime.InteropServices.Marshal]::ReadInt32($p) -ne 0
    [Rm.Wlan]::WlanFreeMemory($p)
}

$no = 0; $yes = 1; $last = ''
$rmlink = [Diagnostics.Process]::GetProcessById($Parent)
do {
    # Wi-Fi 一断开系统就把它关掉, 连回来要重新设
    if (-not (Test-Streaming)) {
        [void][Rm.Wlan]::WlanSetInterface($h, [ref]$nic, $BACKGROUND_SCAN, 4, [ref]$no, $nil)
        [void][Rm.Wlan]::WlanSetInterface($h, [ref]$nic, $MEDIA_STREAMING, 4, [ref]$yes, $nil)
    }
    $now = if (Test-Streaming) { 'on' } else { 'off' }
    if ($now -ne $last) { $now; $last = $now }
} until ($rmlink.WaitForExit(2000))
