#!/bin/bash
# NetworkManager selects among saved, visible profiles by priority.
export LC_ALL=C
while sleep 20; do
    state=$(nmcli -g GENERAL.STATE device show wlan0 2>/dev/null)
    case "$state" in
        30*) sudo -n nmcli device set wlan0 autoconnect yes ;;
    esac
done
