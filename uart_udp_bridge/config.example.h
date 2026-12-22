#ifndef CONFIG_EXAMPLE_H
#define CONFIG_EXAMPLE_H

// Copy this file to config.h and fill in your Wi-Fi credentials before flashing.
// config.h is gitignored so real credentials are never committed.
#define WIFI_SSID     "YOUR_HOTSPOT_SSID"
#define WIFI_PASSWORD "YOUR_HOTSPOT_PASSWORD"

#define AGENT_UDP_PORT 8888
#define UART_BAUD      460800
// Optional: override micro-ROS agent IP (e.g. for PC bench testing).
// Leave commented out to auto-target WiFi.gatewayIP() (phone hotspot mode).
// #define AGENT_IP       "192.168.43.100"

#endif // CONFIG_EXAMPLE_H
