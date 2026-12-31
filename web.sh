#!/usr/bin/env bash
# Sajikan web AMR Shop. Buka dari HP/laptop di WiFi yang sama: http://<IP-laptop>:8080
cd "$(dirname "$0")/../web"
echo "Web AMR Shop:"
ip -4 -o addr show scope global | awk '$2 !~ /docker/ {split($4,a,"/"); print "  http://" a[1] ":8080"}'
exec python3 -m http.server 8080
