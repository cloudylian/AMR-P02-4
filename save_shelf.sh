#!/usr/bin/env bash
# Simpan posisi robot sekarang sebagai lokasi rak. Contoh: ./scripts/save_shelf.sh C1
# (nav.sh harus sedang berjalan dan posisi robot di RViz sudah benar)
[ -z "$1" ] && { echo "Contoh: $0 C1   (kode rak A1..E2 atau DOCK)"; exit 1; }
CODE=$(echo "$1" | tr '[:lower:]' '[:upper:]' | tr -cd 'A-Z0-9')
exec "$(dirname "$0")/_ros.sh" "ros2 topic pub --once /amr/save_shelf std_msgs/msg/String \"{data: '$CODE'}\""
