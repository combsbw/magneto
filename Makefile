# Magneto - ESP32-S3, built with arduino-cli
#
#   make ports      list serial ports / boards
#   make deps       install the esp32 core 2.0.17 (ArduinoOTA, WebServer, Update, DNSServer, ... ship with it)
#   make build      compile
#   make flash      compile and upload over USB
#   make ota        upload over Wi-Fi with ArduinoOTA (join the "Magneto" network first)
#
# Extras: make test (host tests), make ui (rebuild webui.h from the page and icon), make monitor, make ota-http, make clean
#
# Override on the command line, e.g.  make flash PORT=/dev/cu.usbmodem1101

SKETCH     := magneto
CORE       := esp32:esp32
CORE_VER   := 2.0.17
# Generic ESP32-S3 module with "USB CDC On Boot" enabled. Add PSRAM=opi (or qspi) if your module
# has PSRAM - the firmware uses it for longer scope history when present, and falls back when not.
# PartitionScheme=min_spiffs: 1.9 MB per app slot instead of 1.25 MB, OTA kept, and it fits a 4 MB
# module as well as an 8 MB one. nvs stays at 0x9000 so saved settings survive the change; the
# filesystem partition moves and shrinks to 128 kB, so saved setups are lost once (presets are
# capped at 32 kB, so it stays ample). A partition change needs a USB flash - OTA cannot move it.
# Upload speed is its own knob because it is the first thing to turn down when a flash fails part
# way through. 921600 is the core's default and is fine over a native USB-serial-JTAG link; through
# an external CH340/CP210x bridge, a hub, or a charge-grade cable it is where "serial noise or
# corruption" comes from. "make flash-slow" is the same upload at 115200.
UPLOAD_SPEED ?= 921600
# PSRAM: a XIAO ESP32-S3 (and most S3 modules with an R8 suffix) carries 8 MB of octal PSRAM, and
# the firmware uses it when it is there - the probe's scope rings, FFT buffer and sensor ring
# buffers all move out of internal RAM, which on a board also running Wi-Fi, an AP, a web server
# and a continuous DMA ADC is the difference between a comfortable heap and a starved one. Set
# PSRAM= (empty) for a module without it; the firmware falls back either way, just with shorter
# history.
PSRAM      ?= opi
FQBN       ?= esp32:esp32:esp32s3:CDCOnBoot=cdc,PartitionScheme=min_spiffs$(if $(PSRAM),$(,)PSRAM=$(PSRAM)),UploadSpeed=$(UPLOAD_SPEED)
, := ,
ESP32_URL  := https://espressif.github.io/arduino-esp32/package_esp32_index.json

CLI        ?= arduino-cli
BUILD      := build
BIN        := $(BUILD)/$(SKETCH).ino.bin

# USB port: the first port arduino-cli identifies as an ESP32-S3, else the first USB serial port
# (macOS /dev/cu.usbmodem*, Linux /dev/ttyACM* or /dev/ttyUSB*) - an S3 often enumerates with no
# identifiable board name, and Bluetooth serial ports must never be picked up.
# If nothing shows up at all, hold BOOT while plugging the board in, then run make ports again.
PORT       ?= $(shell $(CLI) board list 2>/dev/null | awk 'tolower($$0) ~ /esp32s3|esp32-s3|s3 dev/ {found=1; print $$1; exit} $$1 ~ /usbmodem|ttyACM|ttyUSB/ {if (!usb) usb=$$1} END {if (!found && usb) print usb}')
# Evaluated once. As a recursive variable this re-ran board list on every reference, which breaks
# apart if the device re-enumerates between two lines of the same recipe - the port is found for
# the check and empty for the upload, and arduino-cli then mis-parses its own arguments.
PORT := $(PORT)

# Wi-Fi update: the soft AP is 192.168.4.1. On home Wi-Fi, pass the device address (OTA_HOST=magneto.local).
# ArduinoOTA listens on 3232 (no password).
OTA_HOST   ?= 192.168.4.1
OTA_PORT   ?= 3232
DATA_DIR   := $(shell $(CLI) config get directories.data 2>/dev/null)
ARDUINO15  := $(if $(DATA_DIR),$(DATA_DIR),$(HOME)/.arduino15)
ESPTOOL_BIN ?= $(firstword $(wildcard $(ARDUINO15)/packages/esp32/tools/esptool_py/*/esptool))
ESPOTA     ?= $(firstword $(wildcard $(ARDUINO15)/packages/esp32/hardware/esp32/$(CORE_VER)/tools/espota.py))

.DEFAULT_GOAL := help
.PHONY: help ports deps ui icons build flash flash-slow erase port-check ota ota-http monitor \
        test clean probe-ui probe-build probe-flash probe-flash-slow probe-monitor shared-check

help:
	@echo "make ports   list serial ports"
	@echo "make deps    install esp32 core $(CORE_VER)"
	@echo "make build   compile ($(FQBN))"
	@echo "make flash   build and upload over USB (PORT=$(PORT))"
	@echo "make ota     upload over Wi-Fi to $(OTA_HOST):$(OTA_PORT)  (Magneto, or the home network if the device joined it)"
	@echo "also: test, ui, icons, monitor, ota-http, clean"
	@echo ""
	@echo "if a flash dies part way through:"
	@echo "make flash-slow   same upload at 115200 (noise, a hub, or a weak cable)"
	@echo "make erase        full chip erase, then flash again"
	@echo "make port-check   say what already has the serial port open"
	@echo ""
	@echo "the measurement probe (a second ESP32-S3):"
	@echo "make probe-build / probe-flash / probe-monitor"

ports:
	$(CLI) board list

# NimBLE rather than the core's Bluedroid stack: the probe reaches a Bluetooth heart-rate strap
# while already running Wi-Fi, a soft AP, ESP-NOW and a continuous DMA ADC, and Bluedroid wants
# about 100 kB more RAM for the same job. Pinned, because NimBLE 2.x changed its API.
NIMBLE_VER := 1.4.3

deps:
	$(CLI) core update-index --additional-urls $(ESP32_URL)
	$(CLI) core install $(CORE)@$(CORE_VER) --additional-urls $(ESP32_URL)
	$(CLI) lib install "NimBLE-Arduino@$(NIMBLE_VER)"
	@echo "Core $(CORE_VER) installed. OTA libraries (ArduinoOTA, Update, WebServer, DNSServer, ESPmDNS, Preferences) are part of it."
	@echo "NimBLE-Arduino $(NIMBLE_VER) installed (the probe's Bluetooth strap support)."
	@command -v python3 >/dev/null || echo "Note: 'make ota' and 'make ui' need python3."

# The page, the icon and the manifest are compiled into the sketch; the board is the only host.
# webui.h depends on the icon's bytes, so changing the file rebuilds it - but there is deliberately
# no rule to redraw the icon. That needs Pillow, the art changes about never, and the PNG is
# committed; making it a build dependency only means a clean checkout cannot build without Pillow
# installed. Redraw it on purpose with "make icons" after editing tools/make_icons.py.
webui.h: ui/app.html icons/icon-192.png tools/embed_ui.py
	python3 tools/embed_ui.py

ui: webui.h

# Redraw the icon art (needs Pillow). Commit the PNG, then "make ui" to re-embed it.
icons:
	python3 tools/make_icons.py
	$(MAKE) webui.h

build: webui.h
	$(CLI) compile --fqbn $(FQBN) --output-dir $(BUILD) .

# Anything already holding the port will race esptool for the same bytes, and the errors that comes
# out as - "invalid head of packet", "serial data stream stopped", a MAC that reads differently each
# time - all look like a hardware or cable fault. They are not. The usual culprit is a serial
# monitor, an IDE, or a desktop tool that auto-connects to any Espressif device it sees.
port-check:
	@test -n "$(PORT)" || exit 0
	@if command -v lsof >/dev/null && lsof "$(PORT)" >/dev/null 2>&1; then \
	  echo ""; \
	  echo "  $(PORT) is already open by:"; \
	  lsof -F cn "$(PORT)" 2>/dev/null | awk '/^p/{p=substr($$0,2)} /^c/{c=substr($$0,2)} /^n/{printf "    pid %s  %s\n", p, c}' | sort -u; \
	  echo ""; \
	  echo "  Close it first - two readers on one serial port corrupt the upload and the"; \
	  echo "  failure looks like noise, a bad cable or a dead board."; \
	  echo ""; \
	  exit 1; \
	fi

flash: port-check build
	@test -n "$(PORT)" || { echo "No ESP32-S3 port found. Plug the board in (hold BOOT while plugging if needed), run 'make ports', then 'make flash PORT=<port>'."; exit 1; }
	$(CLI) upload --fqbn $(FQBN) --port $(PORT) --input-dir $(BUILD) .

# Same upload with the baud rate right down. Try this before anything else when a flash stops part
# way through with "serial noise or corruption" or "serial data stream stopped".
flash-slow:
	$(MAKE) flash UPLOAD_SPEED=115200

# A full chip erase, at a baud rate that survives a marginal link. Worth doing when a half-written
# flash leaves a bootloader that starts the application mid-upload, which then talks over esptool.
erase: port-check
	@test -n "$(PORT)" || { echo "No port found. Run 'make ports'."; exit 1; }
	@test -n "$(ESPTOOL_BIN)" || { echo "esptool not found under $(ARDUINO15). Run 'make deps' first."; exit 1; }
	$(ESPTOOL_BIN) --chip esp32s3 --port $(PORT) --baud 115200 erase_flash

ota: build
	@test -n "$(ESPOTA)" || { echo "espota.py not found under $(ARDUINO15). Run 'make deps' first (or pass ESPOTA=/path/to/espota.py)."; exit 1; }
	python3 $(ESPOTA) -i $(OTA_HOST) -p $(OTA_PORT) -f $(BIN) -r

# Same update through the web page's /update endpoint (no espota needed).
ota-http: build
	curl -fS --progress-bar -F "firmware=@$(BIN)" http://$(OTA_HOST)/update && echo && echo "Updated, the board is rebooting."

monitor:
	@test -n "$(PORT)" || { echo "No port found. Run 'make ports'."; exit 1; }
	$(CLI) monitor --port $(PORT) --config baudrate=115200

# Host tests: the treatment engine and the settings parser with the PC's compiler, then the page's
# own slider arithmetic (node) against the same limits - the ceiling and the no-DC guarantee.
test: shared-check
	g++ -std=c++11 -Wall -Wextra -O1 -I. test/host_test.cpp -o test/host_test
	test/host_test state
	@if command -v node >/dev/null; then node test/slider_test.js; else echo "node not found: skipped test/slider_test.js"; fi

# ---- the measurement probe -----------------------------------------------------------------
# A second sketch in probe/. It shares the wire format and the JSON walker with the controller as
# byte-identical copies rather than a library, because arduino-cli rewrites a sketch into its own
# build directory and relative includes do not survive that. shared-check keeps them honest.
PROBE_SHARED := link.h json.h

shared-check:
	@for f in $(PROBE_SHARED); do \
	  cmp -s $$f probe/$$f || { echo "probe/$$f has drifted from $$f - copy it across"; exit 1; }; \
	done
	@echo "shared files match: $(PROBE_SHARED)"

probe/probeui.h: probe/ui/app.html tools/embed_probe_ui.py
	python3 tools/embed_probe_ui.py

probe-ui: probe/probeui.h

probe-build: shared-check probe/probeui.h
	$(CLI) compile --fqbn $(FQBN) --output-dir probe/build probe

probe-flash-slow:
	$(MAKE) probe-flash UPLOAD_SPEED=115200

probe-flash: port-check probe-build
	@test -n "$(PORT)" || { echo "No ESP32-S3 port found. Run 'make ports', then 'make probe-flash PORT=<port>'."; exit 1; }
	$(CLI) upload --fqbn $(FQBN) --port $(PORT) --input-dir probe/build probe

probe-monitor:
	@test -n "$(PORT)" || { echo "No port found. Run 'make ports'."; exit 1; }
	$(CLI) monitor --port $(PORT) --config baudrate=115200

clean:
	rm -rf $(BUILD) probe/build test/host_test
