#!/usr/bin/env bash
# Limit the Isaac stream / service ports to one client IPv4 (the stream has no password). Rules are lost on reboot;
# run.sh stream sets them every time.     ./setup/stream_firewall.sh <ip> | off
[[ "${1:-}" =~ ^([0-9]{1,3}\.){3}[0-9]{1,3}$|^off$ ]] || { echo "usage: $0 <ipv4>|off" >&2; exit 2; }
set -euo pipefail
T=8011,8111,8211,47995:48012,49000:49200; U=47995:48012,49000:49200
for X in iptables ip6tables; do
  sudo $X -N ISAAC_STREAM 2>/dev/null || sudo $X -F ISAAC_STREAM
  for P in tcp:$T udp:$U; do
    R=(-p "${P%%:*}" -m multiport --dports "${P#*:}" -j ISAAC_STREAM)
    while sudo $X -D INPUT "${R[@]}" 2>/dev/null; do :; done
    [ "$1" = off ] || sudo $X -I INPUT "${R[@]}"
  done
  [ "$1" = off ] && { sudo $X -X ISAAC_STREAM; continue; }
  sudo $X -A ISAAC_STREAM -i lo -j ACCEPT
  [ $X = iptables ] && sudo $X -A ISAAC_STREAM -s "$1" -j ACCEPT
  sudo $X -A ISAAC_STREAM -j DROP
done
