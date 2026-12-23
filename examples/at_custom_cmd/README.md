### Description
This `at_custom_cmd` example works as a component, allowing you to add your own AT commands under `at_custom_cmd` directory without modifying the [esp-at repository](https://github.com/espressif/esp-at) source code. This allows you to just host `at_custom_cmd` component in your git repository in a light-weight way, and it also allows you to freely choose any commit from the ESP-AT repository snapshot starting from February 2024 as the main project.

### Usage
1. Add your codes into `at_custom_cmd/custom/**/*.c` and `at_custom_cmd/custom/**/*.h` files (you can also create new source files and header files).
2. You may need to add more component dependencies into `at_custom_cmd/CMakeLists.txt` file if other components are used in your code.
3. Add your `at_custom_cmd` component into the build system of esp-at project.

- Linux or macOS
```
export AT_CUSTOM_COMPONENTS=(path_of_at_custom_cmd)
```

- Windows
```
set AT_CUSTOM_COMPONENTS=(path_of_at_custom_cmd)
```

Notes:
- You need to replace (path_of_at_custom_cmd) with your real absolute path of your `at_custom_cmd` directory.
- You can specify multiple components. For example: `export AT_CUSTOM_COMPONENTS="~/prefix/my_path1 ~/prefix/my_path2"`.

4. Compile your firmware according to the [Compile ESP-AT Project](https://docs.espressif.com/projects/esp-at/en/latest/esp32/Compile_and_Develop/How_to_clone_project_and_compile_it.html#compile-esp-at-project-locally) guide.

### SPI Ethernet (W5500) and network interface commands

The W5500 SPI Ethernet driver is initialized automatically when the custom AT commands initialize. Configure the SPI host, SPI pins, CS, interrupt, and reset GPIOs in the **AT Custom SPI Ethernet (W5500)** menu in `menuconfig` (or in `sdkconfig`). The defaults are example values for the target chip; confirm them against your board schematic before connecting hardware.

- `AT+ETH=?` lists the enable values.
- `AT+ETH?` reports driver state and link state as `+ETH:<started>,<link>`.
- `AT+ETH=1` starts Ethernet; `AT+ETH=0` stops it.
- `AT+CIPETH?` reports IP address, gateway, and netmask in the ESP-AT format.
- `AT+CIPETH="<ip>"[,"<gateway>","<netmask>"]` configures a static Ethernet address and disables DHCP. If gateway and netmask are omitted, their current values are retained.
- `AT+CIPETHDOMAIN="<domain name>"[,<ip network>][,<timeout>]` resolves an IPv4 address using the Ethernet interface's DNS server and binds the DNS request to Ethernet, without changing the default network interface. Ethernet must have a link, an IPv4 address, and a DNS server configured (for example, through DHCP). `<ip network>` accepts `1` or `2`; both resolve IPv4 because this command does not support IPv6. `<timeout>` is in milliseconds and ranges from `0` to `60000`; the default or `0` uses a 5-second timeout. For example, `AT+CIPETHDOMAIN="www.espressif.com",1,3000`.
- `AT+CIPETHMAC` or `AT+CIPETHMAC?` reports the W5500 Ethernet MAC address, configured by default as the Wi-Fi station MAC plus one. `AT+CIPETHMAC="<mac>"` changes the Ethernet MAC at runtime.
- `AT+NETIF=?` lists the supported interfaces.
- `AT+NETIF?` reports the current default interface.
- `AT+NETIF="ETH"` or `AT+NETIF="WIFI"` selects the default interface. Wi-Fi has the higher automatic route priority when both interfaces have an IP address; either interface can be selected explicitly with `AT+NETIF`.
- Ethernet events are reported as unsolicited messages: `+ETH_STARTED`, `+ETH_STOPPED`, `+ETH_CONNECTED`, `+ETH_DISCONNECTED`, `+ETH_GOT_IP:<ip>`, and `+ETH_LOST_IP`.

The Wi-Fi interface remains connected when the default interface is changed. Changing the default route affects new network connections; established TCP sessions cannot be migrated to another interface because their local IP address and connection state are already fixed. Close and recreate those sessions to use the newly selected interface.
