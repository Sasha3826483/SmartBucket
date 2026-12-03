#!/bin/sh
# Запуск программы после запуска системы инициализации

pathToLog="/mnt/sdcard/luckfox/autoStartYoloInf/log.txt"
pathToPrj="/mnt/sdcard/luckfox"
namePrj="yoloHandClassV2"
ram=0
MIN_RAM=15

log() {
    echo "$(date '+%F %T') $1" >>"$pathToLog"
}

log "script start"

killall rkipc 2>/dev/null

if [ $? -eq 0 ]; then
    log "rkipc killed"
else
    log "rkipc was not running"
fi

i=0

while :; do
    ram=$(awk '/MemAvailable/ {print int($2/1024)}' /proc/meminfo)

    if [ "$ram" -ge "$MIN_RAM" ]; then
        log "OK: RAM = ${ram} MB"
        break
    fi

    i=$((i + 1))
    if [ $i -ge 10 ]; then
        log "ERROR: memory allocation failed! RAM = ${ram} MB"
        exit 1
    fi

    log "ATT_$i: low RAM = ${ram} MB, waiting..."
    sleep 1
done

log "OK: YOLO inference started"
"$pathToPrj/$namePrj/HelloYolov8" "$pathToPrj/$namePrj/model/yolov8.rknn"
