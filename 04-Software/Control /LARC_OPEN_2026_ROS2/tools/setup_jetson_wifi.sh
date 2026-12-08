#!/usr/bin/env bash
# Two-way Wi-Fi for the Jetson (docs/DEPLOY.md#wi-fi-working-mode-and-competition-mode). Run on the Jetson;
# it calls sudo. Safe to run again: it replaces its own profiles and service.
#
#   Working mode: the laptop's hotspot (or any Wi-Fi you saved) is on when the robot boots. The Jetson
#                 joins it and gets internet through the laptop.
#   Competition:  no known Wi-Fi within --wait seconds of boot. The Jetson starts its own hotspot
#                 (default LARC-ROBOT, Jetson at 10.42.0.1) and the laptop joins that.
#   Either way the Jetson answers as <hostname>.local, and the Ethernet cable keeps working.
#
#   LARC_WIFI_CLIENT_PSK=... tools/setup_jetson_wifi.sh --client-ssid MyLaptopHotspot
#   LARC_WIFI_AP_PSK=...     tools/setup_jetson_wifi.sh --ap-ssid LARC-ROBOT          (default: random password, printed)
#   tools/setup_jetson_wifi.sh --no-client                                            only the robot hotspot
#
# Passwords come from the environment (or a prompt on a terminal), never from the command line.
# Switch modes later with: larc-wifi-mode ap | client | auto | status
set -Eeuo pipefail
CLIENT_SSID=""; CLIENT=1
AP_SSID="${LARC_WIFI_AP_SSID:-LARC-ROBOT}"; AP_ADDR="10.42.0.1/24"; AP_BAND="bg"; AP_CHANNEL="6"
WAIT=30; FIX_ETH=1; IFACE=""
while [[ $# -gt 0 ]]; do
  case "$1" in
    --client-ssid) CLIENT_SSID="$2"; shift 2 ;;
    --no-client) CLIENT=0; shift ;;
    --ap-ssid) AP_SSID="$2"; shift 2 ;;
    --ap-address) AP_ADDR="$2"; shift 2 ;;
    --ap-band) AP_BAND="$2"; shift 2 ;;             # bg = 2.4 GHz (works with every laptop), a = 5 GHz
    --ap-channel) AP_CHANNEL="$2"; shift 2 ;;
    --wait) WAIT="$2"; shift 2 ;;
    --ifname) IFACE="$2"; shift 2 ;;
    --no-ethernet-fix) FIX_ETH=0; shift ;;
    -h|--help) sed -n '2,18p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
    *) echo "unknown option $1" >&2; exit 2 ;;
  esac
done
say() { echo; echo "==> $*"; }
ask_secret() {  # ask_secret <var> <prompt>: keep the env value, else prompt on a terminal
  local v="${!1:-}"
  if [[ -z "$v" && -t 0 ]]; then read -r -s -p "$2: " v; echo; fi
  printf -v "$1" '%s' "$v"
}
command -v nmcli >/dev/null || { echo "NetworkManager (nmcli) is required" >&2; exit 1; }
[[ -n "$IFACE" ]] || IFACE="$(nmcli -t -f DEVICE,TYPE dev | awk -F: '$2=="wifi"{print $1; exit}')"
[[ -n "$IFACE" ]] || { echo "no Wi-Fi device found (nmcli dev)" >&2; exit 1; }
echo "Wi-Fi device: $IFACE, hostname: $(hostname)"

if [[ $CLIENT -eq 1 ]]; then
  [[ -n "$CLIENT_SSID" ]] || { echo "--client-ssid is required (or --no-client)" >&2; exit 2; }
  ask_secret LARC_WIFI_CLIENT_PSK "Password of '$CLIENT_SSID'"
  [[ ${#LARC_WIFI_CLIENT_PSK} -ge 8 ]] || { echo "LARC_WIFI_CLIENT_PSK must be 8+ characters" >&2; exit 2; }
fi
ask_secret LARC_WIFI_AP_PSK "Password for the robot hotspot '$AP_SSID' (empty = random)"
if [[ -z "${LARC_WIFI_AP_PSK:-}" ]]; then
  # no pipefail here: head closing the pipe kills tr with SIGPIPE, which is expected
  LARC_WIFI_AP_PSK="$(set +o pipefail; tr -dc 'a-km-np-z2-9' </dev/urandom | head -c 12)"; NEW_AP_PSK=1
fi
[[ ${#LARC_WIFI_AP_PSK} -ge 8 ]] || { echo "the hotspot password must be 8+ characters" >&2; exit 2; }

recreate() { sudo nmcli con delete "$1" >/dev/null 2>&1 || true; }

if [[ $CLIENT -eq 1 ]]; then
  say "client profile larc-client -> '$CLIENT_SSID' (autoconnect, priority 20)"
  recreate larc-client
  sudo nmcli con add type wifi ifname "$IFACE" con-name larc-client ssid "$CLIENT_SSID" \
    wifi-sec.key-mgmt wpa-psk wifi-sec.psk "$LARC_WIFI_CLIENT_PSK" \
    connection.autoconnect yes connection.autoconnect-priority 20 \
    802-11-wireless.powersave 2 >/dev/null
fi

say "robot hotspot larc-ap -> '$AP_SSID' at ${AP_ADDR%/*} (started by larc-wifi.service, not by autoconnect)"
recreate larc-ap
sudo nmcli con add type wifi ifname "$IFACE" con-name larc-ap ssid "$AP_SSID" \
  802-11-wireless.mode ap 802-11-wireless.band "$AP_BAND" 802-11-wireless.channel "$AP_CHANNEL" \
  802-11-wireless.powersave 2 \
  wifi-sec.key-mgmt wpa-psk wifi-sec.psk "$LARC_WIFI_AP_PSK" wifi-sec.proto rsn \
  wifi-sec.pairwise ccmp wifi-sec.group ccmp \
  ipv4.method shared ipv4.addresses "$AP_ADDR" ipv6.method ignore \
  connection.autoconnect no >/dev/null
# An AP profile counts as "always available", so with autoconnect it could win at boot before the scan
# has seen the laptop's hotspot. The service below decides instead.

say "larc-wifi-mode + larc-wifi.service (boot: wait ${WAIT}s for a known Wi-Fi, else start the hotspot)"
sudo tee /usr/local/sbin/larc-wifi-mode >/dev/null <<EOF
#!/usr/bin/env bash
# larc-wifi-mode auto|ap|client|status  (installed by tools/setup_jetson_wifi.sh)
IFACE="$IFACE"; WAIT="\${LARC_WIFI_WAIT:-$WAIT}"
connected_client() {  # the Wi-Fi device is connected to something other than the robot hotspot
  local c; c="\$(nmcli -t -f GENERAL.STATE,GENERAL.CONNECTION dev show "\$IFACE" 2>/dev/null)"
  grep -q '^GENERAL.STATE:100' <<<"\$c" && ! grep -q '^GENERAL.CONNECTION:larc-ap\$' <<<"\$c"
}
ap() { nmcli con up larc-ap ifname "\$IFACE" && echo "robot hotspot up: \$(nmcli -g 802-11-wireless.ssid con show larc-ap)"; }
case "\${1:-status}" in
  auto)
    nmcli radio wifi on
    for _ in \$(seq 1 "\$WAIT"); do connected_client && { echo "joined \$(nmcli -g GENERAL.CONNECTION dev show "\$IFACE")"; exit 0; }; sleep 1; done
    echo "no known Wi-Fi after \${WAIT}s"; ap ;;
  ap) ap ;;
  client)
    nmcli con down larc-ap >/dev/null 2>&1 || true
    nmcli dev wifi rescan ifname "\$IFACE" >/dev/null 2>&1 || true
    nmcli dev set "\$IFACE" autoconnect yes
    for _ in \$(seq 1 "\$WAIT"); do connected_client && { echo "joined \$(nmcli -g GENERAL.CONNECTION dev show "\$IFACE")"; exit 0; }; sleep 1; done
    echo "no known Wi-Fi found: back to the robot hotspot"; ap ;;
  status) nmcli -t -f DEVICE,STATE,CONNECTION dev | grep -E "^\$IFACE:|^eth|^en"; ip -br -4 addr show "\$IFACE" ;;
  *) echo "usage: larc-wifi-mode auto|ap|client|status"; exit 2 ;;
esac
EOF
sudo chmod 0755 /usr/local/sbin/larc-wifi-mode
sudo tee /etc/systemd/system/larc-wifi.service >/dev/null <<'EOF'
[Unit]
Description=LARC Wi-Fi: join a known network, else start the robot hotspot
After=NetworkManager.service
Wants=NetworkManager.service

[Service]
Type=oneshot
ExecStart=/usr/local/sbin/larc-wifi-mode auto
RemainAfterExit=yes

[Install]
WantedBy=multi-user.target
EOF
sudo systemctl daemon-reload
sudo systemctl enable larc-wifi.service >/dev/null 2>&1
echo "enabled"

if [[ $FIX_ETH -eq 1 ]]; then
  say "Ethernet: stay up without a DHCP server (direct cable to the laptop)"
  # dhcp-timeout 2147483647 = retry forever, so the profile never fails and drops the link-local address
  nmcli -t -f NAME,TYPE con show | awk -F: '$2=="802-3-ethernet"{print $1}' | while IFS= read -r c; do
    sudo nmcli con mod "$c" ipv4.method auto ipv4.may-fail yes ipv4.dhcp-timeout 2147483647 \
      ipv6.method link-local connection.autoconnect-retries 0
    echo "  $c: DHCP keeps retrying, IPv6 link-local always up"
  done
fi

say "mDNS"
if systemctl is-active --quiet avahi-daemon; then echo "avahi running: this Jetson is $(hostname).local"
else sudo apt-get install -y -qq avahi-daemon >/dev/null && sudo systemctl enable --now avahi-daemon && echo "avahi installed: $(hostname).local"; fi

say "now"
# Only touch the radio when it is idle: switching networks under an SSH session over Wi-Fi would cut it.
if nmcli -t -f DEVICE,STATE dev | grep -q "^$IFACE:connected"; then
  echo "Wi-Fi already connected ($(nmcli -g GENERAL.CONNECTION dev show "$IFACE")): left as is, the new setup applies at the next boot"
else
  sudo /usr/local/sbin/larc-wifi-mode client || true
fi

say "done"
echo "Robot hotspot: SSID '$AP_SSID', Jetson at ${AP_ADDR%/*}"
if [[ "${NEW_AP_PSK:-0}" == 1 ]]; then echo "Robot hotspot password (generated, write it down): $LARC_WIFI_AP_PSK"; fi
echo "Switch any time: larc-wifi-mode client | ap | status"
