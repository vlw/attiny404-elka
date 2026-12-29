FQBN_SNIFFER = megaTinyCore:megaavr:atxy4:chip=404,clock=5internal,millis=timerb0
FQBN_ELKA    = megaTinyCore:megaavr:atxy4:chip=404,clock=10internal,millis=disabled,attach=manual,bodmode=enabled,bodvoltage=2v6
PROG         = serialupdi57k
PORT        ?= $(firstword $(wildcard /dev/ttyACM* /dev/ttyUSB*))
BAUD         = 57600

.PHONY: build flash fuses build-debug flash-debug build-sniffer flash-sniffer monitor ports test

ports:
	@ls -la /dev/ttyACM* /dev/ttyUSB* 2>/dev/null || echo "Порты не найдены (подключи CH347F)"

build:
	arduino-cli compile --fqbn $(FQBN_ELKA) elka

# Запись фьюзов (включая BOD 2.6 В для стабильной работы на 10 МГц)
fuses:
	@test -n "$(PORT)" || (echo "Укажи PORT=/dev/ttyACM0 (CH347F не найден)"; exit 1)
	arduino-cli burn-bootloader --fqbn $(FQBN_ELKA) -P $(PROG) -p $(PORT)

flash: build
	@test -n "$(PORT)" || (echo "Укажи PORT=/dev/ttyACM0 (CH347F не найден)"; exit 1)
	arduino-cli upload --fqbn $(FQBN_ELKA) -P $(PROG) -p $(PORT) elka

build-debug:
	arduino-cli compile --fqbn $(FQBN_ELKA) --build-property "build.extra_flags=-DDEBUG_UART=1" elka

flash-debug: build-debug
	@test -n "$(PORT)" || (echo "Укажи PORT=/dev/ttyACM0 (CH347F не найден)"; exit 1)
	arduino-cli upload --fqbn $(FQBN_ELKA) -P $(PROG) -p $(PORT) elka

build-sniffer:
	arduino-cli compile --fqbn $(FQBN_SNIFFER) ir_sniffer

flash-sniffer: build-sniffer
	@test -n "$(PORT)" || (echo "Укажи PORT=/dev/ttyACM0 (CH347F не найден)"; exit 1)
	arduino-cli upload --fqbn $(FQBN_SNIFFER) -P $(PROG) -p $(PORT) ir_sniffer

monitor:
	@test -n "$(PORT)" || (echo "Укажи PORT=/dev/ttyACM0 (CH347F не найден)"; exit 1)
	python3 -m serial.tools.miniterm $(PORT) $(BAUD)

# Самопроверка математики ШИМ/dead-time/синуса из elka/elka.ino + тестовая сборка
test: build
	@python3 test_math.py
