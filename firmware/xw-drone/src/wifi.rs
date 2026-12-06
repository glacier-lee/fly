//! WiFi（AP/STA）与 UDP 收发，对应 wifi.ino。

use std::net::UdpSocket;

use esp_idf_svc::eventloop::EspSystemEventLoop;
use esp_idf_svc::nvs::{EspNvsPartition, NvsDefault};
use esp_idf_svc::wifi::{
    AccessPointConfiguration, AuthMethod, BlockingWifi, ClientConfiguration, Configuration,
    WifiDriver,
};
use esp_idf_sys::EspError;

use crate::parameters::Nvs;
use crate::App;

/// WiFi 模式常量，对应 W_DISABLED / W_AP / W_STA。
pub const W_DISABLED: i32 = 0;
pub const W_AP: i32 = 1;
pub const W_STA: i32 = 2;

/// WiFi 句柄（保留以支持运行期查询，如 printWiFiInfo）。
pub struct WifiHandle {
    pub wifi: BlockingWifi<WifiDriver<'static>>,
}

/// 对应 setupWiFi()：按 wifiMode 配置 AP 或 STA，并启动。
///
/// `partition` 由调用方通过 `EspNvsPartition::take()` 取得后传入，
/// 与参数系统共用同一个 NVS 分区（避免在多个模块里重复 take 导致冲突）。
pub fn setup_wifi(
    app: &App,
    nvs: &Nvs,
    partition: EspNvsPartition<NvsDefault>,
    modem: esp_idf_hal::modem::Modem<'static>,
    sys_loop: EspSystemEventLoop,
) -> Result<WifiHandle, EspError> {
    crate::print!("Setup Wi-Fi\n");

    let driver = WifiDriver::new(modem, sys_loop.clone(), Some(partition))?;
    let mut wifi = BlockingWifi::wrap(driver, sys_loop)?;

    if app.wifi_mode == W_AP {
        let ssid = crate::parameters::nvs_get_str(nvs, "WIFI_AP_SSID")
            .unwrap_or_else(|| "XW_Drone_WiFi".to_string());
        let pass = crate::parameters::nvs_get_str(nvs, "WIFI_AP_PASS")
            .unwrap_or_else(|| "12345678".to_string());
        let conf = Configuration::AccessPoint(AccessPointConfiguration {
            ssid: ssid.as_str().try_into().unwrap_or_default(),
            ssid_hidden: false,
            channel: 1,
            auth_method: AuthMethod::WPA2Personal,
            password: pass.as_str().try_into().unwrap_or_default(),
            max_connections: 4,
            ..Default::default()
        });
        wifi.set_configuration(&conf)?;
    } else if app.wifi_mode == W_STA {
        let ssid = crate::parameters::nvs_get_str(nvs, "WIFI_STA_SSID").unwrap_or_default();
        let pass = crate::parameters::nvs_get_str(nvs, "WIFI_STA_PASS").unwrap_or_default();
        let conf = Configuration::Client(ClientConfiguration {
            ssid: ssid.as_str().try_into().unwrap_or_default(),
            password: pass.as_str().try_into().unwrap_or_default(),
            ..Default::default()
        });
        wifi.set_configuration(&conf)?;
    } else {
        // 禁用模式：不启动
        return Ok(WifiHandle { wifi });
    }

    wifi.start()?;
    if app.wifi_mode == W_STA {
        let _ = wifi.connect(); // 失败不致命
    }

    Ok(WifiHandle { wifi })
}

/// 创建并绑定 UDP 套接字，对应 udp.begin(udpLocalPort)。
pub fn setup_udp(local_port: u16) -> std::io::Result<UdpSocket> {
    let socket = UdpSocket::bind(("0.0.0.0", local_port))?;
    let _ = socket.set_broadcast(true);
    let _ = socket.set_nonblocking(true);
    Ok(socket)
}

/// 对应 sendWiFi()：向远端地址发送 UDP 数据报。
pub fn send_wifi(udp: &UdpSocket, remote_ip: &[u8; 4], remote_port: u16, buf: &[u8]) {
    let addr = std::net::SocketAddrV4::new(
        std::net::Ipv4Addr::new(remote_ip[0], remote_ip[1], remote_ip[2], remote_ip[3]),
        remote_port,
    );
    let _ = udp.send_to(buf, addr);
}

/// 对应 receiveWiFi()：接收一包并更新远端 IP。返回读取字节数。
pub fn receive_wifi(udp: &UdpSocket, remote_ip: &mut [u8; 4], buf: &mut [u8]) -> usize {
    match udp.recv_from(buf) {
        Ok((n, src)) => {
            if let std::net::SocketAddr::V4(v4) = src {
                let o = v4.ip().octets();
                remote_ip.copy_from_slice(&o);
            }
            n
        }
        Err(_) => 0,
    }
}

/// 对应 printWiFiInfo()。
pub fn print_wifi_info(app: &App, handle: &WifiHandle) {
    if app.wifi_mode == W_AP {
        crate::print!("Mode: Access Point (AP)\n");
        crate::print!("IP: 192.168.4.1\n");
    } else if app.wifi_mode == W_STA {
        crate::print!("Mode: Client (STA)\n");
        crate::print!("Connected: {}\n", handle.wifi.is_connected().unwrap_or(false));
    } else {
        crate::print!("Mode: Disabled\n");
        return;
    }
    crate::print!(
        "Remote IP: {}.{}.{}.{}\n",
        app.udp_remote_ip[0], app.udp_remote_ip[1], app.udp_remote_ip[2], app.udp_remote_ip[3]
    );
    crate::print!("MAVLink connected: {}\n", app.mavlink_connected);
}

/// 对应 configWiFi()：写入 SSID/密码到 NVS（重启后生效）。
pub fn config_wifi(app: &App, ap: bool, ssid: &str, password: &str, nvs: &mut Nvs) {
    if ap {
        let _ = crate::parameters::nvs_set_str(nvs, "WIFI_AP_SSID", ssid);
        let _ = crate::parameters::nvs_set_str(nvs, "WIFI_AP_PASS", password);
    } else {
        let _ = crate::parameters::nvs_set_str(nvs, "WIFI_STA_SSID", ssid);
        let _ = crate::parameters::nvs_set_str(nvs, "WIFI_STA_PASS", password);
    }
    crate::print!("✓ 重启后生效 Reboot to apply new settings\n");
    let _ = app;
}
