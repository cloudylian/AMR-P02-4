#!/usr/bin/env bash
# Firmware ESP32-S3 via PlatformIO di Docker.
#   ./scripts/fw.sh build            compile
#   ./scripts/fw.sh upload [PORT]    compile + flash lewat kabel USB
#   ./scripts/fw.sh ota [IP]         compile + flash lewat WiFi (tanpa kabel)
#   ./scripts/fw.sh monitor [PORT]   lihat log: lewat USB bila tercolok, selain itu lewat WiFi
#   ./scripts/fw.sh monitor wifi [IP] lihat log lewat WiFi
set -e
cd "$(dirname "$0")/../firmware"
CMD="${1:-build}"
PORT="${2:-}"
SECRETS=include/wifi_secrets.h
if [ ! -f "$SECRETS" ]; then
  echo "File firmware/$SECRETS belum ada."
  echo "Salin dari wifi_secrets.h.example lalu isi nama & password WiFi Anda."
  exit 1
fi
if grep -qE "NAMA_WIFI_ANDA|PASSWORD_WIFI_ANDA|ISI_PASSWORD|BUAT_PASSWORD_OTA" "$SECRETS"; then
  echo "$SECRETS masih berisi contoh. Isi WIFI_SSID, WIFI_PASSWORD, dan OTA_PASSWORD dulu, lalu simpan."
  exit 1
fi
mkdir -p "$HOME/.cache/amr-platformio"
# micro_ros_platformio mencari <core_dir>/penv; arahkan ke venv di dalam image
ln -sfn /opt/venv "$HOME/.cache/amr-platformio/penv"
ARGS=(--rm -i -v "$PWD":/fw -v "$HOME/.cache/amr-platformio":/pio-core
      -e PLATFORMIO_CORE_DIR=/pio-core -e HOME=/tmp -u "$(id -u):$(id -g)")
[ -t 0 ] && ARGS+=(-t)

HOST=$(sed -n 's/.*OTA_HOSTNAME *"\([^"]*\)".*/\1/p' include/config.h)
LOGPORT=$(sed -n 's/^#define LOG_PORT *\([0-9]*\).*/\1/p' include/config.h)
find_esp_ip() {   # $1 = IP manual (opsional)
  local ip="$1"
  if [ -z "$ip" ]; then
    ip=$(getent hosts "$HOST.local" 2>/dev/null | awk '{print $1; exit}')
    [ -z "$ip" ] && command -v avahi-resolve >/dev/null && \
      ip=$(avahi-resolve -4 -n "$HOST.local" 2>/dev/null | awk '{print $2}')
  fi
  if [ -z "$ip" ]; then
    echo "ESP32 ($HOST.local) tidak ditemukan di jaringan." >&2
    echo "Pastikan ESP32 menyala & terhubung WiFi, atau beri IP-nya manual (lihat 'OTA siap: ...' di log)." >&2
    return 1
  fi
  echo "$ip"
}

if [ "$CMD" = monitor ] && [ "$PORT" != wifi ] && [ -z "$PORT" ]; then
  PORT=$(ls /dev/ttyACM* /dev/ttyUSB* 2>/dev/null | head -1 || true)
  [ -z "$PORT" ] && PORT=wifi
fi
if [ "$CMD" = monitor ] && [ "$PORT" = wifi ]; then
  IP=$(find_esp_ip "${3:-}") || exit 1
  echo "Log ESP32 lewat WiFi: $IP:$LOGPORT  (Ctrl+C untuk keluar)"
  echo "Status ringkas muncul tiap 10 detik."
  exec nc -d "$IP" "$LOGPORT"
fi

if [ "$CMD" = upload ] || [ "$CMD" = monitor ]; then
  if [ -z "$PORT" ]; then
    PORT=$(ls /dev/ttyACM* /dev/ttyUSB* 2>/dev/null | head -1 || true)
  fi
  [ -z "$PORT" ] && { echo "ESP32 tidak terdeteksi. Colok kabel USB-nya dulu."; exit 1; }
  echo "Pakai port: $PORT"
  ARGS+=(--device "$PORT" --group-add "$(stat -c %g "$PORT")")
fi

case "$CMD" in
  build)   docker run "${ARGS[@]}" amr-pio pio run ;;
  upload)  docker run "${ARGS[@]}" amr-pio pio run -t upload --upload-port "$PORT" ;;
  monitor) docker run "${ARGS[@]}" amr-pio pio device monitor -p "$PORT" -b 115200 ;;
  clean)   docker run "${ARGS[@]}" amr-pio pio run -t clean ;;
  ota)
    IP=$(find_esp_ip "${2:-}") || exit 1
    echo "Upload lewat WiFi ke $HOST ($IP)..."
    docker run "${ARGS[@]}" amr-pio pio run
    PASS=$(sed -n 's/.*OTA_PASSWORD *"\(.*\)".*/\1/p' "$SECRETS")
    docker run "${ARGS[@]}" --net=host amr-pio python \
      /pio-core/packages/framework-arduinoespressif32/tools/espota.py \
      -i "$IP" -p 3232 -P 3233 -a "$PASS" -r \
      -f /fw/.pio/build/esp32s3_n16r8/firmware.bin
    ;;
  *) echo "Perintah: build | upload | ota | monitor | clean"; exit 1 ;;
esac
